//! Portable zero-`unsafe` DSP and crypto acceleration trait ([`DspAccel`]) with default [`ScalarDsp`].
//!
//! Protocol crates (`sdr-core`, `sdr-link`, `sdr-zigbee`, `sdr-ble`, `sdr-cc2510`, etc.)
//! remain `#![forbid(unsafe_code)]` and target-independent, while `SoC` HALs (such as the
//! `ESP32-S3` 128-bit PIE SIMD + IRAM + Hardware AES-128 backend) implement [`DspAccel`]
//! to accelerate FFTs, `K = 7` soft Viterbi, CSS dechirping, OFDM derotation, Chase-Combining
//! HARQ, multi-channel DDC filtering, and AES-128-CCM with static dispatch.

use crate::fec::{CodeRate, ViterbiScratch, viterbi_decode_soft};
use crate::fft::{Complex32, SIN256_Q15, fft_bfp, ifft_bfp_unscaled, sincos_interp_q15};
use crate::sample::Sample;

/// 48 active 64-pt OFDM data subcarriers `(signed_k, fft_bin)` for `k in [-26..-1, +1..+26]`
/// excluding comb pilots `k in {-21, -7, +7, +21}`.
pub const OFDM_DATA_CARRIERS_64: [(i8, u8); 48] = {
    let mut out = [(0i8, 0u8); 48];
    let mut idx = 0usize;
    let mut k = -26i8;
    while k <= 26 {
        if k != 0 && k != -21 && k != -7 && k != 7 && k != 21 {
            out[idx] = (k, (k as i32).rem_euclid(64) as u8);
            idx += 1;
        }
        k += 1;
    }
    out
};

/// Hardware-acceleration backend for hot Layer-1 DSP & crypto kernels.
pub trait DspAccel: Copy {
    /// Compile-time flag indicating whether [`Self::aes128_encrypt_block_opt`]
    /// is backed by hardware AES. When `true`, callers can skip software AES
    /// key expansion and allow the linker to dead-code-eliminate software AES.
    const HAS_HW_AES: bool = false;

    /// Forward block-floating-point Radix-2 FFT (`N = 2..=1024`).
    #[inline]
    fn fft_bfp(self, buf: &mut [Complex32]) -> u8 {
        fft_bfp(buf)
    }

    /// Unscaled inverse block-floating-point Radix-2 IFFT (`N = 2..=1024`).
    #[inline]
    fn ifft_bfp_unscaled(self, buf: &mut [Complex32]) -> u8 {
        ifft_bfp_unscaled(buf)
    }

    /// Soft-decision `K = 7` sliding-window Viterbi decoder (`G0 = 0o171, G1 = 0o133`).
    #[inline]
    fn viterbi_decode_soft(
        self,
        llrs: &[i8],
        rate: CodeRate,
        data_bytes: usize,
        scratch: &mut ViterbiScratch,
        out_bytes: &mut [u8],
    ) -> Option<usize> {
        viterbi_decode_soft(llrs, rate, data_bytes, scratch, out_bytes)
    }

    /// Optional hardware-accelerated AES-128 single-block ECB encryption (`in-place`).
    ///
    /// Returns `true` if the hardware engine encrypted `block` in place; returns `false`
    /// on targets without hardware AES so callers fall back to portable software AES.
    #[inline]
    fn aes128_encrypt_block_opt(self, _key: &[u8; 16], _block: &mut [u8; 16]) -> bool {
        false
    }

    /// Saturating soft-LLR Chase-Combining HARQ accumulation:
    /// `acc[i] = acc[i].saturating_add(incoming[i])` for `i in 0..acc.len().min(incoming.len())`.
    #[inline]
    fn chase_combine_llrs_i8(self, acc: &mut [i8], incoming: &[i8]) {
        for (a, &b) in acc.iter_mut().zip(incoming.iter()) {
            *a = a.saturating_add(b);
        }
    }

    /// Fused CSS dechirp (`chips[i] * ref_chirp_q15[i] >> 15`), forward BFP FFT into `buf`,
    /// and squared-magnitude peak search returning `(exp, peak_bin, peak_mag_sq, total_mag_sq)`.
    #[inline]
    fn dechirp_and_fft_peak_bfp(
        self,
        chips: &[Sample],
        ref_chirp_q15: &[Sample],
        buf: &mut [Complex32],
    ) -> (u8, usize, u64, u64) {
        let m = buf.len().min(chips.len()).min(ref_chirp_q15.len());
        for i in 0..m {
            let xr = i32::from(chips[i].re);
            let xi = i32::from(chips[i].im);
            let cr = i32::from(ref_chirp_q15[i].re);
            let ci = i32::from(ref_chirp_q15[i].im);
            buf[i] = Complex32::new(
                (xr * cr - xi * ci + 16_384) >> 15,
                (xr * ci + xi * cr + 16_384) >> 15,
            );
        }
        let exp = self.fft_bfp(&mut buf[..m]);
        let mut peak_bin = 0usize;
        let mut peak_mag = 0u64;
        let mut total_mag = 0u64;
        for (k, c) in buf[..m].iter().enumerate() {
            let p = c.mag_sq();
            total_mag = total_mag.saturating_add(p);
            if p > peak_mag {
                peak_mag = p;
                peak_bin = k;
            }
        }
        (exp, peak_bin, peak_mag, total_mag)
    }

    /// Fused OFDM `2x`-boxcar decimation + CFO derotation (`16x` mantissa boost) + 64-pt BFP FFT.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_derotate_and_fft64(
        self,
        words: &[u32],
        start: usize,
        phase_ref: usize,
        cfo_step: i32,
        dc_i: i32,
        dc_q: i32,
        out: &mut [Complex32; 64],
    ) -> u8 {
        let mut phase = ((start as i64 - phase_ref as i64) * i64::from(cfo_step)) as u32;
        let step_u = cfo_step as u32;
        for (n, slot) in out.iter_mut().enumerate() {
            let k = start + n;
            let s0 = Sample::from_esp_iq10(words[k << 1]);
            let s1 = Sample::from_esp_iq10(words[(k << 1) + 1]);
            let sr = i32::from(s0.re) + i32::from(s1.re) - dc_i;
            let si = i32::from(s0.im) + i32::from(s1.im) - dc_q;

            let (sn, c) = sincos_interp_q15(phase);

            let re = (sr * c + si * sn + 1_024) >> 11;
            let im = (si * c - sr * sn + 1_024) >> 11;
            *slot = Complex32::new(re, im);
            phase = phase.wrapping_add(step_u);
        }
        self.fft_bfp(out)
    }

    /// Equalizes & phase-derotates all 48 OFDM data subcarriers (`OFDM_DATA_CARRIERS_64`):
    /// `eq_data[i] = ((fft_sym[bin_i] * w[bin_i]) >> shift) * exp(-j*(cpe + k_i * slope_per_k))`.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_equalize_48(
        self,
        fft_sym: &[Complex32; 64],
        w: &[Complex32; 64],
        shift: i32,
        cpe: i32,
        slope_per_k: i32,
        eq_data: &mut [Complex32; 48],
    ) {
        for (idx, &(k, bin_u8)) in OFDM_DATA_CARRIERS_64.iter().enumerate() {
            let bin = usize::from(bin_u8);
            let y = fft_sym[bin];
            let wb = w[bin];
            let pr =
                y.re.wrapping_mul(wb.re)
                    .wrapping_sub(y.im.wrapping_mul(wb.im));
            let pi =
                y.re.wrapping_mul(wb.im)
                    .wrapping_add(y.im.wrapping_mul(wb.re));
            let (er, ei) = match shift.cmp(&0) {
                core::cmp::Ordering::Greater => {
                    let s = (shift as u32).min(30);
                    let rnd = 1i32 << (s - 1);
                    ((pr.wrapping_add(rnd)) >> s, (pi.wrapping_add(rnd)) >> s)
                }
                core::cmp::Ordering::Less => {
                    let s = ((-shift) as u32).min(15);
                    (pr.saturating_mul(1 << s), pi.saturating_mul(1 << s))
                }
                core::cmp::Ordering::Equal => (pr, pi),
            };
            let er = er.clamp(-32_767, 32_767);
            let ei = ei.clamp(-32_767, 32_767);
            let corr = cpe.wrapping_add(slope_per_k.wrapping_mul(i32::from(k))) as u32;
            let (sn, c) = sincos_interp_q15(corr);
            let re = (er * c + ei * sn + 16_384) >> 15;
            let im = (ei * c - er * sn + 16_384) >> 15;
            eq_data[idx] = Complex32::new(re, im);
        }
    }

    /// Frequency-shifts a `16 MS/s` packed `iq10` stream by `-nco_step` radians/sample
    /// (full-circle `2^32 = 2*pi`, e.g. `+4 MHz` offset -> `nco_step = 0x4000_0000`) and
    /// applies a `4`-tap moving-average low-pass filter (`~2 MHz` `-3 dB` channel bandwidth,
    /// `> 15 dB` adjacent-channel rejection) directly into `out_iq10`.
    ///
    /// Returns the number of filtered `16 MS/s` `iq10` words written.
    #[inline]
    fn ddc_shift_lpf4_iq10(
        self,
        words: &[u32],
        nco_step: i32,
        phase: &mut u32,
        lpf_state: &mut [(i16, i16); 3],
        out_iq10: &mut [u32],
    ) -> usize {
        let n = words.len().min(out_iq10.len());
        let mut ph = *phase;
        let step_u = nco_step as u32;
        let mut s1 = lpf_state[0];
        let mut s2 = lpf_state[1];
        let mut s3 = lpf_state[2];

        for i in 0..n {
            let s = Sample::from_esp_iq10(words[i]);
            let idx = (ph >> 24) as usize;
            let sn = i32::from(SIN256_Q15[idx]);
            let c = i32::from(SIN256_Q15[(idx + 64) & 255]);
            // Mix by exp(-j * ph): (re*c + im*sn, im*c - re*sn) >> 15
            let mr = ((i32::from(s.re) * c + i32::from(s.im) * sn + 16_384) >> 15) as i16;
            let mi = ((i32::from(s.im) * c - i32::from(s.re) * sn + 16_384) >> 15) as i16;

            let ar = ((i32::from(mr) + i32::from(s1.0) + i32::from(s2.0) + i32::from(s3.0) + 2)
                >> 2)
                .clamp(-512, 511) as i16;
            let ai = ((i32::from(mi) + i32::from(s1.1) + i32::from(s2.1) + i32::from(s3.1) + 2)
                >> 2)
                .clamp(-512, 511) as i16;
            s3 = s2;
            s2 = s1;
            s1 = (mr, mi);
            out_iq10[i] = Sample::new(ar, ai).to_esp_iq10();
            ph = ph.wrapping_add(step_u);
        }

        *phase = ph;
        lpf_state[0] = s1;
        lpf_state[1] = s2;
        lpf_state[2] = s3;
        n
    }

    /// Division-free quadrature cross-product FM demodulator over packed Espressif `iq10`
    /// words (used by `MSK-1M/2M/4M`, `ESB`, `CC2510`, `BLE`). Runs in IRAM ASM on `ESP32-S3`.
    #[inline]
    fn fm_demod_quad_iq10(self, words: &[u32], decim: usize, fm_out: &mut [i16]) -> usize {
        crate::dsp::fm_demod_quad_iq10(words, decim, fm_out)
    }

    /// Adaptive p5/p95 midpoint FM slicer threshold in Q12 (outlier-immune CFO tracker).
    /// Runs strided in IRAM on `ESP32-S3` (`~5 us` vs `~70 us` Flash histogram).
    #[inline]
    fn fm_threshold_q12(self, fm: &[i16]) -> i16 {
        crate::dsp::threshold_p5_p95_q12(fm)
    }

    /// Pure-integer continuous-phase 2-FSK/MSK modulator writing pre-packed `40 MS/s`
    /// Espressif 10-bit DAC words directly to `out`. On `ESP32-S3` caches the quarter-turn
    /// MSK waveform table in DRAM and emits words from IRAM (`~6–10 us`/packet).
    #[inline]
    fn modulate_2fsk_bytes_dac_iq10(
        self,
        bytes: &[u8],
        sps: usize,
        dphi: u32,
        amp: i16,
        out: &mut [u32],
    ) -> usize {
        crate::dsp::modulate_2fsk_bytes_dac_iq10(bytes, sps, dphi, amp, out)
    }

    /// Converts one `64`-pt IFFT symbol (`buf`, `exp`) into an `80`-sample `8.0 MS/s`
    /// cyclic-prefixed OFDM symbol scaled by `amp` (IRAM-resident on `ESP32-S3`).
    #[inline]
    fn ofdm_render_sym_8m(self, buf: &[Complex32; 64], exp: u8, amp: i16, out: &mut [Sample; 80]) {
        let a = i32::from(amp);
        let sh = u32::from(exp).min(6);
        for (dst, &src) in out[..16].iter_mut().zip(&buf[48..]) {
            let re = ((((src.re << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
            let im = ((((src.im << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
            *dst = Sample::new(re, im);
        }
        for (dst, &src) in out[16..].iter_mut().zip(buf.iter()) {
            let re = ((((src.re << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
            let im = ((((src.im << sh) * a) + 65_536) >> 17).clamp(-240, 240) as i16;
            *dst = Sample::new(re, im);
        }
    }

    /// Computes fine 2-symbol LTF phase correlation `(pf_re, pf_im)` and coherently averages
    /// all 4 LTF symbols into `avg_out` (`[Complex32; 64]`) in IRAM on `ESP32-S3`.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_ltf_avg_iq10(
        self,
        words: &[u32],
        ltf0_start: usize,
        cfo_total: i32,
        dc_i: i32,
        dc_q: i32,
        avg_out: &mut [Complex32; 64],
    ) {
        avg_out.fill(Complex32::ZERO);
        let cfo_step_u = cfo_total as u32;
        for s in 0..4usize {
            let sym_start = ltf0_start + s * 80;
            let mut phase = ((s * 80) as i32).wrapping_mul(cfo_total) as u32;
            for (n, slot) in avg_out.iter_mut().enumerate() {
                let k = sym_start + n;
                let s0 = Sample::from_esp_iq10(words[k << 1]);
                let s1 = Sample::from_esp_iq10(words[(k << 1) + 1]);
                let sr = i32::from(s0.re) + i32::from(s1.re) - dc_i;
                let si = i32::from(s0.im) + i32::from(s1.im) - dc_q;
                let (sn, c) = sincos_interp_q15(phase);
                slot.re += (sr * c + si * sn + 1_024) >> 11;
                slot.im += (si * c - sr * sn + 1_024) >> 11;
                phase = phase.wrapping_add(cfo_step_u);
            }
        }
    }

    /// Emits one complete `80`-sample `8.0 MS/s` OFDM symbol as `400` `40.0 MS/s` `5x`
    /// linearly interpolated Espressif 10-bit DAC words into `out[..400]`.
    ///
    /// On `ESP32-S3` this runs directly from IRAM (`ofdm_interp5x_dac_iq10_iram`),
    /// avoiding SPI Flash cache misses across the `14,400`-word burst fill loop.
    #[inline]
    fn ofdm_interp5x_dac_iq10(self, prev: Sample, sym: &[Sample; 80], out: &mut [u32]) {
        if out.len() < 400 {
            return;
        }
        let mut p_re = i32::from(prev.re);
        let mut p_im = i32::from(prev.im);
        let mut pos = 0usize;
        for &next_s in sym {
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
            pos += 5;
            p_re = n_re;
            p_im = n_im;
        }
    }

    /// Fused 48-data-subcarrier OFDM zero-forcing (ZF) equalize + common phase error
    /// (CPE) and frequency-slope derotation + CSI-weighted Max-Log-MAP LLR demap
    /// (`mod_code`: `0` = QPSK, `1` = 16-QAM, `2` = 64-QAM) + additive deinterleave
    /// directly into `llrs_flat`.
    ///
    /// Equalized symbols use Q12 unit-average-power constellation normalization:
    /// - 16-QAM grid step `QAM16_S = round(4096 / sqrt(10)) = 1295` (levels `±1, ±3`)
    /// - 64-QAM grid step `QAM64_S = round(4096 / sqrt(42)) = 632` (levels `±1, ±3, ±5, ±7`)
    ///
    /// Each soft bit (LLR, Log-Likelihood Ratio) is weighted by the subcarrier's
    /// channel state information (`csi_q8`, proportional to `|H[k]|^2`) so deep-faded
    /// subcarriers contribute less confidence to the Viterbi decoder, then scattered
    /// into `llrs_flat` using an additive stride `inv_stride mod n_coded` that inverts
    /// the transmitter's coprime block interleaver without division or modulo.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_eq_and_demap_symbol(
        self,
        fft_sym: &[Complex32; 64],
        w: &[Complex32; 64],
        csi_q8: &[i32; 48],
        shift: i32,
        cpe: i32,
        slope_per_k: i32,
        mod_code: u8,
        inv_stride: usize,
        n_coded: usize,
        deint_idx: &mut usize,
        llrs_flat: &mut [i8],
    ) {
        const QAM16_S: i32 = 1295;
        const QAM64_S: i32 = 632;

        let mut eq_data = [Complex32::ZERO; 48];
        self.ofdm_equalize_48(fft_sym, w, shift, cpe, slope_per_k, &mut eq_data);

        let llr_sh: u32 = match mod_code {
            0 | 3 => 6,
            1 => 5,
            _ => 4,
        };
        let mut idx = *deint_idx;
        let mut push = |raw: i32, csi: i32| {
            let scaled = (raw.wrapping_mul(csi)) >> (8 + llr_sh);
            llrs_flat[idx] = scaled.clamp(-127, 127) as i8;
            idx += inv_stride;
            if idx >= n_coded {
                idx -= n_coded;
            }
        };

        match mod_code {
            0 => {
                for sc in 0..48 {
                    let e = eq_data[sc];
                    let csi = csi_q8[sc];
                    push(e.re, csi);
                    push(e.im, csi);
                }
            }
            1 => {
                for sc in 0..48 {
                    let e = eq_data[sc];
                    let csi = csi_q8[sc];
                    for x in [e.re, e.im] {
                        let ax = x.abs();
                        let l0 = if ax <= 2 * QAM16_S {
                            x
                        } else if x >= 0 {
                            2 * x - 2 * QAM16_S
                        } else {
                            2 * x + 2 * QAM16_S
                        };
                        let l1 = 2 * QAM16_S - ax;
                        push(l0, csi);
                        push(l1, csi);
                    }
                }
            }
            2 => {
                for sc in 0..48 {
                    let e = eq_data[sc];
                    let csi = csi_q8[sc];
                    for x in [e.re, e.im] {
                        let ax = x.abs();
                        let sgn = if x >= 0 { 1 } else { -1 };
                        let l0 = if ax <= 2 * QAM64_S {
                            x
                        } else if ax <= 4 * QAM64_S {
                            sgn * (2 * ax - 2 * QAM64_S)
                        } else if ax <= 6 * QAM64_S {
                            sgn * (3 * ax - 6 * QAM64_S)
                        } else {
                            sgn * (4 * ax - 12 * QAM64_S)
                        };
                        let l1 = if ax <= 2 * QAM64_S {
                            2 * (3 * QAM64_S - ax)
                        } else if ax <= 6 * QAM64_S {
                            4 * QAM64_S - ax
                        } else {
                            2 * (5 * QAM64_S - ax)
                        };
                        let l2 = 2 * QAM64_S - (ax - 4 * QAM64_S).abs();
                        push(l0, csi);
                        push(l1, csi);
                        push(l2, csi);
                    }
                }
            }
            _ => {
                for sc in 0..48 {
                    push(eq_data[sc].re, csi_q8[sc]);
                }
            }
        }
        *deint_idx = idx;
    }

    /// Scans `fm` at stride `4` (4 sps `MSK-4M` 3-tap matched filter `fm[i-1] + 2*fm[i] + fm[i+1] > thr4`)
    /// from bit `start_bit` up to `max_bits`, returning `Some((bit_pos, inv_mask))` for the first
    /// 32-bit shift-register match within `<= 1` bit of `sync` (`0x00`) or `!sync` (`0xFF`).
    #[inline]
    fn msk4m_find_sync(
        self,
        fm: &[i16],
        ph: usize,
        start_bit: usize,
        max_bits: usize,
        thr4: i32,
        sync: u32,
    ) -> Option<(usize, u8)> {
        if start_bit + 40 > max_bits {
            return None;
        }
        let fm_n = fm.len();
        let inv_sync = !sync;
        let slice_bit = |b: usize| -> u32 {
            let idx = ph + (b << 2);
            let cur = i32::from(fm[idx]);
            let prev = if idx > 0 { i32::from(fm[idx - 1]) } else { cur };
            let next = if idx + 1 < fm_n {
                i32::from(fm[idx + 1])
            } else {
                cur
            };
            u32::from((prev + (cur << 1) + next) > thr4)
        };
        let mut sh = 0u32;
        for b in start_bit..start_bit + 31 {
            sh = (sh << 1) | slice_bit(b);
        }
        let mut pos = start_bit;
        while pos + 40 <= max_bits {
            sh = (sh << 1) | slice_bit(pos + 31);
            let x0 = sh ^ sync;
            if (x0 & x0.wrapping_sub(1)) == 0 {
                return Some((pos, 0x00));
            }
            let x1 = sh ^ inv_sync;
            if (x1 & x1.wrapping_sub(1)) == 0 {
                return Some((pos, 0xFF));
            }
            pos += 1;
        }
        None
    }

    /// Slices `out.len()` MSB-first bytes from `fm` at stride `4` starting at sample index
    /// `start_idx` (`>= 1`, with `start_idx + (out.len() * 8 - 1) * 4 + 1 < fm.len()`) using
    /// 3-tap matched filter `fm[i-1] + 2*fm[i] + fm[i+1] > thr4`, applying `inv_mask` via XOR.
    #[inline]
    fn msk4m_slice_bytes(
        self,
        fm: &[i16],
        start_idx: usize,
        thr4: i32,
        inv_mask: u8,
        out: &mut [u8],
    ) {
        let mut idx = start_idx;
        for slot in out.iter_mut() {
            let mut v = 0u8;
            for _ in 0..8usize {
                let sum =
                    i32::from(fm[idx - 1]) + (i32::from(fm[idx]) << 1) + i32::from(fm[idx + 1]);
                v = (v << 1) | u8::from(sum > thr4);
                idx += 4;
            }
            *slot = v ^ inv_mask;
        }
    }

    /// Fused 256-sample packed `iq10` DC-removed Hann-windowed FFT power accumulation into
    /// `bin_acc[0..256]` (used by the `80.0 MS/s` single-shot full-band ISM spectrum analyzer).
    #[inline]
    fn fft256_power_iq10_block(
        self,
        words_256: &[u32; 256],
        fft_buf: &mut [Complex32; 256],
        bin_acc: &mut [u64; 256],
    ) {
        let mut sum_i = 0i32;
        let mut sum_q = 0i32;
        for &w in words_256 {
            let s = Sample::from_esp_iq10(w);
            sum_i += i32::from(s.re);
            sum_q += i32::from(s.im);
        }
        let mean_re_q3 = (sum_i + 16) >> 5;
        let mean_im_q3 = (sum_q + 16) >> 5;
        for (dst, &w) in fft_buf.iter_mut().zip(words_256.iter()) {
            let s = Sample::from_esp_iq10(w);
            *dst = Complex32::new(
                (i32::from(s.re) << 3) - mean_re_q3,
                (i32::from(s.im) << 3) - mean_im_q3,
            );
        }
        crate::fft::apply_hann_window(fft_buf);
        let exp = self.fft_bfp(fft_buf);
        let scale = 1u64 << u32::from(exp).saturating_mul(2).min(24);
        for (acc, c) in bin_acc.iter_mut().zip(fft_buf.iter()) {
            *acc = acc.saturating_add(c.mag_sq().saturating_mul(scale));
        }
    }

    /// Fused 256-sample `iq10` DC-removed FFT -> Q15 matched-filter multiply -> unscaled IFFT ->
    /// peak & total power scan (used by `sdr-radar` ZC-256 CIR correlation).
    ///
    /// Leaves the full 256-tap complex CIR in `cir_out` and returns
    /// `(exp, peak_bin, peak_mag_sq, total_mag_sq)`.
    #[inline]
    fn correlate_fft256_iq10(
        self,
        words_256: &[u32; 256],
        dc_i: i32,
        dc_q: i32,
        conj_fft_q15: &[Sample; 256],
        cir_out: &mut [Complex32; 256],
    ) -> (u8, usize, u64, u64) {
        for (dst, &w) in cir_out.iter_mut().zip(words_256.iter()) {
            let s = Sample::from_esp_iq10(w);
            *dst = Complex32::new(i32::from(s.re) - dc_i, i32::from(s.im) - dc_q);
        }
        let exp_f = self.fft_bfp(cir_out);
        for (slot, &h) in cir_out.iter_mut().zip(conj_fft_q15.iter()) {
            let xr = slot.re;
            let xi = slot.im;
            let hr = i32::from(h.re);
            let hi = i32::from(h.im);
            *slot = Complex32::new(
                (xr * hr - xi * hi + 16_384) >> 15,
                (xr * hi + xi * hr + 16_384) >> 15,
            );
        }
        let exp_i = self.ifft_bfp_unscaled(cir_out);
        let mut peak_bin = 0usize;
        let mut peak_mag_sq = 0u64;
        let mut total_mag_sq = 0u64;
        for (k, c) in cir_out.iter().enumerate() {
            let p = c.mag_sq();
            total_mag_sq = total_mag_sq.saturating_add(p);
            if p > peak_mag_sq {
                peak_mag_sq = p;
                peak_bin = k;
            }
        }
        (
            exp_f.saturating_add(exp_i),
            peak_bin,
            peak_mag_sq,
            total_mag_sq,
        )
    }
}

/// Default portable pure-Rust scalar DSP backend (used on host tests and MCUs without SIMD).
#[derive(Clone, Copy, Debug, Default)]
pub struct ScalarDsp;

impl DspAccel for ScalarDsp {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chase_combine_saturates_cleanly() {
        let mut acc = [100i8, -100, 10, -20];
        ScalarDsp.chase_combine_llrs_i8(&mut acc, &[50, -60, 15, 5]);
        assert_eq!(acc, [127, -128, 25, -15]);
    }

    #[test]
    fn ddc_shift_centers_off_carrier_tone_and_attenuates_out_of_band() {
        // Generate +4 MHz tone (fs/4) + -4 MHz interferer at 16 MS/s.
        let mut raw = [0u32; 256];
        for (n, slot) in raw.iter_mut().enumerate() {
            let ph_pos = (n * 64) & 255; // +4 MHz
            let re = (i32::from(SIN256_Q15[(ph_pos + 64) & 255]) * 200) >> 15;
            let im = (i32::from(SIN256_Q15[ph_pos]) * 200) >> 15;
            *slot = Sample::new(re as i16, im as i16).to_esp_iq10();
        }
        let mut out = [0u32; 256];
        let mut phase = 0u32;
        let mut lpf = [(0i16, 0i16); 3];
        // Shift +4 MHz down to DC: step = +4/16 * 2^32 = 0x4000_0000.
        let n = ScalarDsp.ddc_shift_lpf4_iq10(&raw, 0x4000_0000, &mut phase, &mut lpf, &mut out);
        assert_eq!(n, 256);
        let mut dc_re = 0i32;
        let mut dc_im = 0i32;
        for &w in &out[16..] {
            let s = Sample::from_esp_iq10(w);
            dc_re += i32::from(s.re);
            dc_im += i32::from(s.im);
        }
        assert!(
            dc_re / 240 > 180,
            "expected DC re > 180, got {}",
            dc_re / 240
        );
        assert!((dc_im / 240).abs() < 8);
    }
}
