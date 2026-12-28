//! Streaming `40.0 MS/s` OFDM DAC modulator (`5x` linearly interpolated from `8.0 MS/s` IFFT).

use sdr_core::{Complex32, DspAccel, Sample, ScalarDsp, TxChunk, TxStream};

use crate::frame::{BASE_HDR_LEN, CRC_LEN, MAX_WIRE_LEN};

use super::math::{pick_interleave_stride, sig_crc6};
use super::pilots_ltf::{DATA_CARRIERS, PILOT_BINS, PILOT_SIGNS, fill_ltf_freq, fill_stf_freq};
use super::qam::{Q12, QPSK_A, map_pam4, map_pam8};
use super::{
    NUM_LTF, NUM_STF, OFDM_DATA_CARRIERS, OFDM_N, OFDM_SYM, OfdmMod, OfdmProfile, PREAMBLE_SYMS,
    TX_OSR,
};

/// Full 10-bit wire ceiling coded-bit upper bound (`ceil((1023*8 + 6) * 2 / 288) * 288 = 16,416` bits).
const MAX_TX_CODED_BITS: usize = 16_416;

/// Bit-packed storage for `MAX_TX_CODED_BITS` (`2,052` bytes — 8x smaller than unpacked `u8`).
const MAX_TX_CODED_BYTES: usize = MAX_TX_CODED_BITS / 8;

/// `K = 7` convolutional generator polynomials (`G0 = 0o171`, `G1 = 0o133`, matching `sdr_core::fec`).
const CONV_G0: u8 = 0o171;
const CONV_G1: u8 = 0o133;

#[inline]
const fn parity7(x: u8) -> u8 {
    (x.count_ones() & 1) as u8
}

/// Zero-allocation streaming `40.0 MS/s` DAC TX generator for `MCS 5..=7` OFDM frames.
///
/// Generates one `80`-sample `8.0 MS/s` OFDM symbol at a time via `ifft_bfp_unscaled`
/// and emits `400` `40.0 MS/s` packed DAC words via `5x` linear interpolation, plus
/// short quiet lead-in / tail ramps (`80` words each) for clean burst gating.
/// Short frames (`<= 38` symbols) complete in a single `16,384`-word DMA bank.
pub struct OfdmTxStream<A: DspAccel = ScalarDsp> {
    accel: A,
    ofdm_mod: OfdmMod,
    amp: i16,
    n_data_syms: usize,
    inter_bits: [u8; MAX_TX_CODED_BYTES],
    sig_bits: [u8; OFDM_DATA_CARRIERS],
    sym_idx: usize,
    cur_sym: [Sample; OFDM_SYM],
    prev_samp: Sample,
    s_pos: usize,
    sub_pos: usize,
    lead_rem: usize,
    tail_rem: usize,
    sym_loaded: bool,
    invalid: bool,
}

impl OfdmTxStream<ScalarDsp> {
    /// Creates a streaming `40.0 MS/s` OFDM DAC generator for serialized `wire_frame`.
    #[must_use]
    pub fn new(profile: OfdmProfile, wire_frame: &[u8], amp: i16) -> Self {
        Self::new_with(ScalarDsp, profile, wire_frame, amp)
    }
}

impl<A: DspAccel> OfdmTxStream<A> {
    /// Creates a hardware-accelerated streaming `40.0 MS/s` OFDM DAC generator using `accel`.
    #[must_use]
    #[allow(clippy::too_many_lines)]
    pub fn new_with(accel: A, profile: OfdmProfile, wire_frame: &[u8], amp: i16) -> Self {
        let mut st = Self {
            accel,
            ofdm_mod: profile.effective_mod().unwrap_or(OfdmMod::QpskR1_2),
            amp,
            n_data_syms: 0,
            inter_bits: [0; MAX_TX_CODED_BYTES],
            sig_bits: [0; OFDM_DATA_CARRIERS],
            sym_idx: 0,
            cur_sym: [Sample::ZERO; OFDM_SYM],
            prev_samp: Sample::ZERO,
            s_pos: 0,
            sub_pos: 0,
            lead_rem: 80,
            tail_rem: 80,
            sym_loaded: false,
            invalid: true,
        };

        let Some(ofdm_mod) = profile.effective_mod() else {
            return st;
        };
        if wire_frame.len() < BASE_HDR_LEN + CRC_LEN || wire_frame.len() > MAX_WIRE_LEN {
            return st;
        }
        st.ofdm_mod = ofdm_mod;

        // 1. Build 18-bit SIG payload + 6 zero tail bits = 24 info bits -> K=7 R1/2 -> 48 coded bits
        //    filling all 48 BPSK data subcarriers:
        //      byte 0 = wlen[7:0]
        //      byte 1 = (sub_mcs << 6) | crc6
        //      byte 2 = (wlen[9:8] << 6) | 0b00_0000 (6 terminating tail zeros)
        let wlen = wire_frame.len() as u16;
        let sub_code = ofdm_mod as u8;
        let crc6 = sig_crc6(wlen, sub_code, profile.net_id);
        let sig_bytes = [
            (wlen & 0xFF) as u8,
            ((sub_code & 3) << 6) | (crc6 & 0x3F),
            (((wlen >> 8) & 3) as u8) << 6,
        ];
        let mut sig_reg = 0u8;
        let mut sig_pos = 0usize;
        for &b in &sig_bytes {
            for bit in (0..8).rev() {
                sig_reg = ((sig_reg << 1) | ((b >> bit) & 1)) & 0x7F;
                st.sig_bits[sig_pos] = parity7(sig_reg & CONV_G0);
                st.sig_bits[sig_pos + 1] = parity7(sig_reg & CONV_G1);
                sig_pos += 2;
            }
        }
        debug_assert_eq!(sig_pos, OFDM_DATA_CARRIERS);

        // 2. Stream PN9 whitening + K=7 convolutional encoding + coprime interleaving directly
        //    into bit-packed `st.inter_bits` (zero intermediate 16 KiB stack buffer!).
        let rate = ofdm_mod.code_rate();
        let data_bits = wire_frame.len() * 8;
        let raw_bits = rate.coded_len(data_bits);
        let bps = ofdm_mod.bits_per_sym();
        let n_data_syms = raw_bits.div_ceil(bps);
        let n_coded = n_data_syms * bps;
        if n_coded == 0 || n_coded > MAX_TX_CODED_BITS {
            return st;
        }
        let stride = pick_interleave_stride(n_coded);
        let used_bytes = n_coded.div_ceil(8);
        accel.ofdm_encode_interleave(
            wire_frame,
            profile.net_id,
            rate,
            n_coded,
            stride,
            &mut st.inter_bits[..used_bytes],
        );

        st.n_data_syms = n_data_syms;
        st.invalid = false;
        st
    }

    #[inline]
    fn inter_bit(&self, idx: usize) -> u8 {
        (self.inter_bits[idx >> 3] >> (idx & 7)) & 1
    }

    /// Renders symbol `self.sym_idx` into `self.cur_sym` (reusing repeated STF/LTF renders).
    fn load_current_symbol(&mut self) {
        if self.sym_idx == 1 || (self.sym_idx > NUM_STF && self.sym_idx < NUM_STF + NUM_LTF) {
            self.s_pos = 0;
            self.sub_pos = 0;
            self.sym_loaded = true;
            return;
        }
        let mut freq = [Complex32::ZERO; OFDM_N];
        if self.sym_idx < NUM_STF {
            fill_stf_freq(&mut freq);
        } else if self.sym_idx < NUM_STF + NUM_LTF {
            fill_ltf_freq(&mut freq);
        } else if self.sym_idx == NUM_STF + NUM_LTF {
            for (i, &(_, bin)) in DATA_CARRIERS.iter().enumerate() {
                freq[bin] = Complex32::new(if self.sig_bits[i] != 0 { Q12 } else { -Q12 }, 0);
            }
            for (&bin, &sgn) in PILOT_BINS.iter().zip(&PILOT_SIGNS) {
                freq[bin] = Complex32::new(sgn * Q12, 0);
            }
        } else {
            let data_sym = self.sym_idx - PREAMBLE_SYMS;
            let base = data_sym * self.ofdm_mod.bits_per_sym();
            let bpsc = self.ofdm_mod.bits_per_sc();
            for (sc_idx, &(_, bin)) in DATA_CARRIERS.iter().enumerate() {
                let off = base + sc_idx * bpsc;
                let (re, im) = match self.ofdm_mod {
                    OfdmMod::BpskR1_2 => (if self.inter_bit(off) != 0 { Q12 } else { -Q12 }, 0),
                    OfdmMod::QpskR1_2 => (
                        if self.inter_bit(off) != 0 {
                            QPSK_A
                        } else {
                            -QPSK_A
                        },
                        if self.inter_bit(off + 1) != 0 {
                            QPSK_A
                        } else {
                            -QPSK_A
                        },
                    ),
                    OfdmMod::Qam16R1_2 => (
                        map_pam4(self.inter_bit(off), self.inter_bit(off + 1)),
                        map_pam4(self.inter_bit(off + 2), self.inter_bit(off + 3)),
                    ),
                    OfdmMod::Qam64R2_3 => (
                        map_pam8(
                            self.inter_bit(off),
                            self.inter_bit(off + 1),
                            self.inter_bit(off + 2),
                        ),
                        map_pam8(
                            self.inter_bit(off + 3),
                            self.inter_bit(off + 4),
                            self.inter_bit(off + 5),
                        ),
                    ),
                };
                freq[bin] = Complex32::new(re, im);
            }
            for (&bin, &sgn) in PILOT_BINS.iter().zip(&PILOT_SIGNS) {
                freq[bin] = Complex32::new(sgn * Q12, 0);
            }
        }

        let exp = self.accel.ifft_bfp_unscaled(&mut freq);
        self.accel
            .ofdm_render_sym_8m(&freq, exp, self.amp, &mut self.cur_sym);
        self.s_pos = 0;
        self.sub_pos = 0;
        self.sym_loaded = true;
    }

    fn emit_whole_symbol(&mut self, out: &mut [u32]) {
        self.accel
            .ofdm_interp5x_dac_iq10(self.prev_samp, &self.cur_sym, out);
        self.prev_samp = self.cur_sym[OFDM_SYM - 1];
        self.sym_idx += 1;
        self.sym_loaded = false;
    }
}

impl<A: DspAccel> TxStream for OfdmTxStream<A> {
    fn sample_rate_hz(&self) -> u32 {
        40_000_000
    }

    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        // Reciprocal-multiply 5x linear interpolation weights `round((w/5) * 32768)`.
        const INTERP_Q15: [i32; TX_OSR] = [6_554, 13_107, 19_661, 26_214, 32_768];
        if self.invalid {
            return TxChunk {
                written: 0,
                done: true,
            };
        }
        let total_syms = PREAMBLE_SYMS + self.n_data_syms;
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

            if self.sym_idx < total_syms {
                if self.sym_idx >= PREAMBLE_SYMS
                    && !self.sym_loaded
                    && self.s_pos == 0
                    && self.sub_pos == 0
                    && out.len() - written >= OFDM_SYM * TX_OSR
                {
                    let data_sym = self.sym_idx - PREAMBLE_SYMS;
                    let bit_base = data_sym * self.ofdm_mod.bits_per_sym();
                    self.prev_samp = self.accel.ofdm_tx_data_sym_dac_iq10(
                        &self.inter_bits,
                        bit_base,
                        self.ofdm_mod as u8,
                        self.amp,
                        self.prev_samp,
                        &mut out[written..written + OFDM_SYM * TX_OSR],
                    );
                    self.sym_idx += 1;
                    written += OFDM_SYM * TX_OSR;
                    continue;
                }
                if !self.sym_loaded {
                    self.load_current_symbol();
                }
                if self.s_pos == 0 && self.sub_pos == 0 && out.len() - written >= OFDM_SYM * TX_OSR
                {
                    self.emit_whole_symbol(&mut out[written..written + OFDM_SYM * TX_OSR]);
                    written += OFDM_SYM * TX_OSR;
                    continue;
                }

                let next_s = self.cur_sym[self.s_pos];
                let p_re = i32::from(self.prev_samp.re);
                let p_im = i32::from(self.prev_samp.im);
                let d_re = i32::from(next_s.re) - p_re;
                let d_im = i32::from(next_s.im) - p_im;
                let w = INTERP_Q15[self.sub_pos];
                let re = (p_re + ((d_re * w + 16_384) >> 15)) as i16;
                let im = (p_im + ((d_im * w + 16_384) >> 15)) as i16;
                out[written] = Sample::new(re, im).to_esp_dac_iq10();
                written += 1;

                self.sub_pos += 1;
                if self.sub_pos >= TX_OSR {
                    self.sub_pos = 0;
                    self.prev_samp = next_s;
                    self.s_pos += 1;
                    if self.s_pos >= OFDM_SYM {
                        self.sym_idx += 1;
                        self.sym_loaded = false;
                    }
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

        let done = self.lead_rem == 0 && self.sym_idx >= total_syms && self.tail_rem == 0;
        TxChunk { written, done }
    }
}
