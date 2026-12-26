//! Streaming `40.0 MS/s` half-sine pulse-shaped O-QPSK DAC transmitter for IEEE 802.15.4.

use sdr_core::{Sample, TxChunk, TxStream};

use crate::mac::MAX_PSDU;
use crate::phy::tables::{CHIP_BITS, CHIP_TABLE, HALF_SINE_Q15, SFD_BYTE, TX_SAMPLES_PER_CHIP};

/// Zero-allocation streaming `40.0 MS/s` half-sine O-QPSK DAC generator for IEEE 802.15.4.
///
/// Emits `4` preamble bytes (`0x00`), `1` SFD byte (`0xA7`), `1` PHR length byte,
/// and the `psdu` bytes (LSB nibble first, 32-chip PN spreading + half-sine O-QPSK
/// with a 1-chip `0.5 us` Q-channel offset).
///
/// Precomputes the 8 possible 20-word `(even/odd, ±I, ±Q)` chip LUTs (`640 B`) once
/// at construction so `next_chunk` copies pre-packed DAC words directly into DMA banks.
pub struct ZigbeeTxStream {
    frame: [u8; 6 + MAX_PSDU],
    total_syms: usize,
    amp: i32,
    // Padded to 32 words (power-of-two stride) so chip LUT indexing is a shift, not `mull`.
    even_lut: [[u32; 32]; 4],
    odd_lut: [[u32; 32]; 4],
    chip_idx: usize,
    sub_idx: usize,
    cur_i_sign: i32,
    cur_q_sign: i32,
    lead_rem: usize,
    tail_rem: usize,
}

impl ZigbeeTxStream {
    /// Creates a streaming `40.0 MS/s` IEEE 802.15.4 O-QPSK DAC generator for `psdu`.
    #[must_use]
    pub fn new(psdu: &[u8], amp: i16) -> Self {
        let mut frame = [0u8; 6 + MAX_PSDU];
        let valid = !psdu.is_empty() && psdu.len() <= MAX_PSDU;
        let total_syms = if valid {
            frame[0..4].fill(0x00);
            frame[4] = SFD_BYTE;
            frame[5] = psdu.len() as u8;
            frame[6..6 + psdu.len()].copy_from_slice(psdu);
            (6 + psdu.len()) * 2
        } else {
            0
        };
        let amp_i32 = i32::from(amp.clamp(1, 240));
        let mut even_lut = [[0u32; 32]; 4];
        let mut odd_lut = [[0u32; 32]; 4];
        for (idx, (si, sq)) in [(-1i32, -1i32), (1, -1), (-1, 1), (1, 1)]
            .iter()
            .enumerate()
        {
            for n in 0..TX_SAMPLES_PER_CHIP {
                let rise = i32::from(HALF_SINE_Q15[n]);
                let fall = i32::from(HALF_SINE_Q15[TX_SAMPLES_PER_CHIP + n]);
                let e_re = ((si * rise * amp_i32 + 16_384) >> 15) as i16;
                let e_im = ((sq * fall * amp_i32 + 16_384) >> 15) as i16;
                even_lut[idx][n] = Sample::new(e_re, e_im).to_esp_dac_iq10();

                let o_re = ((si * fall * amp_i32 + 16_384) >> 15) as i16;
                let o_im = ((sq * rise * amp_i32 + 16_384) >> 15) as i16;
                odd_lut[idx][n] = Sample::new(o_re, o_im).to_esp_dac_iq10();
            }
        }
        Self {
            frame,
            total_syms,
            amp: amp_i32,
            even_lut,
            odd_lut,
            chip_idx: 0,
            sub_idx: 0,
            cur_i_sign: 0,
            cur_q_sign: 0,
            lead_rem: 80,
            tail_rem: 80,
        }
    }

    #[inline]
    fn chip_at(&self, global_chip: usize) -> i32 {
        let sym_idx = global_chip >> 5;
        if sym_idx >= self.total_syms {
            return 0;
        }
        let byte = self.frame[sym_idx >> 1];
        // IEEE 802.15.4 transmits the lower 4-bit nibble first, then the upper 4-bit nibble.
        let nib = if (sym_idx & 1) == 0 {
            byte & 0x0F
        } else {
            byte >> 4
        };
        i32::from(CHIP_TABLE[usize::from(nib)][global_chip & 31])
    }

    /// Streams whole interior chips directly from the precomputed 20-word DAC LUTs,
    /// keeping the current symbol's 32-bit `CHIP_BITS` mask in a register and copying
    /// each 20-word chip inline without per-chip `memcpy` calls so multi-bank `40 MS/s`
    /// DMA refills (`15,360` words / `384 us`) stay within budget across multi-bank frames.
    #[inline(never)]
    fn emit_full_chips(&mut self, out: &mut [u32], limit_chips: usize) -> usize {
        let mut cidx = self.chip_idx;
        let n_chips = limit_chips
            .saturating_sub(cidx)
            .min(out.len() / TX_SAMPLES_PER_CHIP);
        if n_chips == 0 {
            return 0;
        }

        let mut i_pos = usize::from(self.cur_i_sign > 0);
        let mut q_pos = usize::from(self.cur_q_sign > 0);
        let mut sym_cached = usize::MAX;
        let mut sym_bits = 0u32;

        for chunk in out[..n_chips * TX_SAMPLES_PER_CHIP].chunks_exact_mut(TX_SAMPLES_PER_CHIP) {
            let Ok(dst) = <&mut [u32; TX_SAMPLES_PER_CHIP]>::try_from(chunk) else {
                break;
            };
            let sym_idx = cidx >> 5;
            if sym_idx != sym_cached {
                let byte = self.frame[sym_idx >> 1];
                let nib = if (sym_idx & 1) == 0 {
                    byte & 0x0F
                } else {
                    byte >> 4
                };
                sym_bits = CHIP_BITS[usize::from(nib)];
                sym_cached = sym_idx;
            }
            let bit = ((sym_bits >> (cidx & 31)) & 1) as usize;
            let lut: &[u32; 32] = if (cidx & 1) == 0 {
                i_pos = bit;
                &self.even_lut[i_pos | (q_pos << 1)]
            } else {
                q_pos = bit;
                &self.odd_lut[i_pos | (q_pos << 1)]
            };
            // Straight-line fixed-size array stores: zero bounds checks, zero `memcpy` calls,
            // and all loop variables remain live in registers (~120 us per 15,360-word bank).
            dst[0] = lut[0];
            dst[2] = lut[2];
            dst[4] = lut[4];
            dst[6] = lut[6];
            dst[8] = lut[8];
            dst[10] = lut[10];
            dst[12] = lut[12];
            dst[14] = lut[14];
            dst[16] = lut[16];
            dst[18] = lut[18];
            dst[1] = lut[1];
            dst[3] = lut[3];
            dst[5] = lut[5];
            dst[7] = lut[7];
            dst[9] = lut[9];
            dst[11] = lut[11];
            dst[13] = lut[13];
            dst[15] = lut[15];
            dst[17] = lut[17];
            dst[19] = lut[19];
            cidx += 1;
        }

        self.chip_idx = cidx;
        self.cur_i_sign = if i_pos != 0 { 1 } else { -1 };
        self.cur_q_sign = if q_pos != 0 { 1 } else { -1 };
        n_chips * TX_SAMPLES_PER_CHIP
    }
}

impl TxStream for ZigbeeTxStream {
    fn sample_rate_hz(&self) -> u32 {
        40_000_000
    }

    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        if self.total_syms == 0 {
            return TxChunk {
                written: 0,
                done: true,
            };
        }
        let total_chips = self.total_syms * 32 + 1;
        let zero_dac = Sample::ZERO.to_esp_dac_iq10();
        let mut written = 0usize;

        while written < out.len() {
            if self.lead_rem > 0 {
                let n = self.lead_rem.min(out.len() - written);
                out[written..written + n].fill(zero_dac);
                written += n;
                self.lead_rem -= n;
                continue;
            }

            if self.chip_idx < total_chips {
                if self.sub_idx == 0
                    && self.chip_idx > 0
                    && self.chip_idx < total_chips - 1
                    && self.cur_i_sign != 0
                    && self.cur_q_sign != 0
                    && out.len() - written >= TX_SAMPLES_PER_CHIP
                {
                    written += self.emit_full_chips(&mut out[written..], total_chips - 1);
                    continue;
                }

                if self.sub_idx == 0 {
                    if (self.chip_idx & 1) == 0 {
                        self.cur_i_sign = self.chip_at(self.chip_idx);
                    } else {
                        self.cur_q_sign = self.chip_at(self.chip_idx);
                    }
                }
                if self.cur_i_sign != 0 && self.cur_q_sign != 0 {
                    let lut_idx =
                        usize::from(self.cur_i_sign > 0) | (usize::from(self.cur_q_sign > 0) << 1);
                    let lut = if (self.chip_idx & 1) == 0 {
                        &self.even_lut[lut_idx]
                    } else {
                        &self.odd_lut[lut_idx]
                    };
                    let n = (TX_SAMPLES_PER_CHIP - self.sub_idx).min(out.len() - written);
                    out[written..written + n].copy_from_slice(&lut[self.sub_idx..self.sub_idx + n]);
                    written += n;
                    self.sub_idx += n;
                    if self.sub_idx >= TX_SAMPLES_PER_CHIP {
                        self.sub_idx = 0;
                        self.chip_idx += 1;
                    }
                    continue;
                }

                // Boundary half-chips (chip 0 where Q=0, final chip where I=0).
                let i_phase = if (self.chip_idx & 1) == 0 {
                    self.sub_idx
                } else {
                    TX_SAMPLES_PER_CHIP + self.sub_idx
                };
                let q_phase = if (self.chip_idx & 1) == 1 {
                    self.sub_idx
                } else {
                    TX_SAMPLES_PER_CHIP + self.sub_idx
                };

                let re = ((self.cur_i_sign * i32::from(HALF_SINE_Q15[i_phase]) * self.amp + 16_384)
                    >> 15) as i16;
                let im = ((self.cur_q_sign * i32::from(HALF_SINE_Q15[q_phase]) * self.amp + 16_384)
                    >> 15) as i16;
                out[written] = Sample::new(re, im).to_esp_dac_iq10();
                written += 1;

                self.sub_idx += 1;
                if self.sub_idx >= TX_SAMPLES_PER_CHIP {
                    self.sub_idx = 0;
                    self.chip_idx += 1;
                }
                continue;
            }

            if self.tail_rem > 0 {
                let n = self.tail_rem.min(out.len() - written);
                out[written..written + n].fill(zero_dac);
                written += n;
                self.tail_rem -= n;
                continue;
            }
            break;
        }

        let done = self.lead_rem == 0 && self.chip_idx >= total_chips && self.tail_rem == 0;
        TxChunk { written, done }
    }
}
