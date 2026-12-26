//! Streaming `40.0 MS/s` OFDM DAC modulator (`5x` linearly interpolated from `8.0 MS/s` IFFT).

use sdr_core::{
    CodeRate, Complex32, DspAccel, Sample, ScalarDsp, TxChunk, TxStream, conv_encode_bytes,
};

use crate::frame::{BASE_HDR_LEN, CRC_LEN, MAX_WIRE_LEN, pn9_xor_seeded};

use super::math::{pick_interleave_stride, sig_crc6};
use super::pilots_ltf::{DATA_CARRIERS, PILOT_BINS, PILOT_SIGNS, fill_ltf_freq, fill_stf_freq};
use super::qam::{Q12, QPSK_A, map_pam4, map_pam8};
use super::{
    NUM_LTF, NUM_STF, OFDM_CP, OFDM_DATA_CARRIERS, OFDM_N, OFDM_SYM, OfdmMod, OfdmProfile,
    PREAMBLE_SYMS, TX_OSR,
};

/// Full-MTU coded-bit upper bound for [`OfdmTxStream`] (`ceil((254*8 + 6) * 2 / 96) * 96`).
const MAX_TX_CODED_BITS: usize = 4_224;

/// Converts one `8 MS/s` symbol from `ifft_bfp_unscaled` (`buf`, `exp`) into `80`
/// `Sample` values (16-sample CP + 64-sample body) with constant gain across all symbols.
fn render_ofdm_sym_8m(buf: &[Complex32; OFDM_N], exp: u8, amp: i16, out: &mut [Sample; OFDM_SYM]) {
    let a = i32::from(amp);
    let sh = u32::from(exp).min(6);
    for (dst, &src) in out[..OFDM_CP].iter_mut().zip(&buf[OFDM_N - OFDM_CP..]) {
        let re = ((((src.re << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        let im = ((((src.im << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        *dst = Sample::new(re, im);
    }
    for (dst, &src) in out[OFDM_CP..].iter_mut().zip(buf.iter()) {
        let re = ((((src.re << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        let im = ((((src.im << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
        *dst = Sample::new(re, im);
    }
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
    inter_bits: [u8; MAX_TX_CODED_BITS],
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
    pub fn new_with(accel: A, profile: OfdmProfile, wire_frame: &[u8], amp: i16) -> Self {
        let mut st = Self {
            accel,
            ofdm_mod: profile.effective_mod().unwrap_or(OfdmMod::QpskR1_2),
            amp,
            n_data_syms: 0,
            inter_bits: [0; MAX_TX_CODED_BITS],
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

        // 1. Build 16-bit SIG payload `[wlen, (sub_mcs << 6) | crc6]` -> K=7 R1/2 -> 44 bits,
        //    repeating bits 0..4 into 44..48 for extra header diversity.
        let wlen = wire_frame.len() as u8;
        let sub_code = ofdm_mod as u8;
        let crc6 = sig_crc6(wlen, sub_code, profile.net_id);
        let sig_bytes = [wlen, (sub_code << 6) | crc6];
        let mut sig_coded = [0u8; 48];
        let sig_n = conv_encode_bytes(&sig_bytes, CodeRate::R1_2, &mut sig_coded);
        debug_assert_eq!(sig_n, 44);
        st.sig_bits[..44].copy_from_slice(&sig_coded[..44]);
        st.sig_bits[44..48].copy_from_slice(&sig_coded[..4]);

        // 2. Whiten wire frame with net_id-seeded PN9, K=7 encode, pad to OFDM symbol boundary,
        //    and apply coprime frequency/symbol interleaving.
        let mut whitened = [0u8; MAX_WIRE_LEN];
        whitened[..wire_frame.len()].copy_from_slice(wire_frame);
        pn9_xor_seeded(profile.net_id, &mut whitened[..wire_frame.len()]);

        let mut coded = [0u8; MAX_TX_CODED_BITS];
        let raw_bits = conv_encode_bytes(
            &whitened[..wire_frame.len()],
            ofdm_mod.code_rate(),
            &mut coded,
        );
        if raw_bits == 0 {
            return st;
        }
        let bps = ofdm_mod.bits_per_sym();
        let n_data_syms = raw_bits.div_ceil(bps);
        let n_coded = n_data_syms * bps;
        if n_coded > MAX_TX_CODED_BITS {
            return st;
        }
        for (i, slot) in coded[raw_bits..n_coded].iter_mut().enumerate() {
            *slot = ((i ^ (i >> 2) ^ 1) & 1) as u8;
        }

        let stride = pick_interleave_stride(n_coded);
        for (i, &bit) in coded[..n_coded].iter().enumerate() {
            st.inter_bits[(i * stride) % n_coded] = bit;
        }

        st.n_data_syms = n_data_syms;
        st.invalid = false;
        st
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
                    OfdmMod::BpskR1_2 => (if self.inter_bits[off] != 0 { Q12 } else { -Q12 }, 0),
                    OfdmMod::QpskR1_2 => (
                        if self.inter_bits[off] != 0 {
                            QPSK_A
                        } else {
                            -QPSK_A
                        },
                        if self.inter_bits[off + 1] != 0 {
                            QPSK_A
                        } else {
                            -QPSK_A
                        },
                    ),
                    OfdmMod::Qam16R1_2 => (
                        map_pam4(self.inter_bits[off], self.inter_bits[off + 1]),
                        map_pam4(self.inter_bits[off + 2], self.inter_bits[off + 3]),
                    ),
                    OfdmMod::Qam64R2_3 => (
                        map_pam8(
                            self.inter_bits[off],
                            self.inter_bits[off + 1],
                            self.inter_bits[off + 2],
                        ),
                        map_pam8(
                            self.inter_bits[off + 3],
                            self.inter_bits[off + 4],
                            self.inter_bits[off + 5],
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
        render_ofdm_sym_8m(&freq, exp, self.amp, &mut self.cur_sym);
        self.s_pos = 0;
        self.sub_pos = 0;
        self.sym_loaded = true;
    }

    fn emit_whole_symbol(&mut self, out: &mut [u32]) {
        let mut p_re = i32::from(self.prev_samp.re);
        let mut p_im = i32::from(self.prev_samp.im);
        let mut pos = 0usize;
        for &next_s in &self.cur_sym {
            let n_re = i32::from(next_s.re);
            let n_im = i32::from(next_s.im);
            let d_re = n_re - p_re;
            let d_im = n_im - p_im;
            out[pos] = Sample::new(
                (p_re + ((d_re * 6_554 + 16_384) >> 15)) as i16,
                (p_im + ((d_im * 6_554 + 16_384) >> 15)) as i16,
            )
            .to_esp_dac_iq10();
            out[pos + 1] = Sample::new(
                (p_re + ((d_re * 13_107 + 16_384) >> 15)) as i16,
                (p_im + ((d_im * 13_107 + 16_384) >> 15)) as i16,
            )
            .to_esp_dac_iq10();
            out[pos + 2] = Sample::new(
                (p_re + ((d_re * 19_661 + 16_384) >> 15)) as i16,
                (p_im + ((d_im * 19_661 + 16_384) >> 15)) as i16,
            )
            .to_esp_dac_iq10();
            out[pos + 3] = Sample::new(
                (p_re + ((d_re * 26_214 + 16_384) >> 15)) as i16,
                (p_im + ((d_im * 26_214 + 16_384) >> 15)) as i16,
            )
            .to_esp_dac_iq10();
            out[pos + 4] = next_s.to_esp_dac_iq10();
            pos += TX_OSR;
            p_re = n_re;
            p_im = n_im;
        }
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
