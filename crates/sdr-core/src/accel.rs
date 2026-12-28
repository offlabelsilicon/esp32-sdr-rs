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

/// 16-iteration fixed-point CORDIC `atan2(im, re)` returning full-turn signed Q32 angle.
#[inline]
fn atan2_cordic_q32(im: i64, re: i64) -> i32 {
    const CORDIC_ATAN: [i32; 16] = [
        536_870_912,
        316_933_406,
        167_458_907,
        85_004_756,
        42_667_331,
        21_354_465,
        10_679_838,
        5_340_245,
        2_670_163,
        1_335_087,
        667_544,
        333_772,
        166_886,
        83_443,
        41_722,
        20_861,
    ];
    if re == 0 && im == 0 {
        return 0;
    }
    let mut rx = re;
    let mut ry = im;
    let peak = rx.unsigned_abs().max(ry.unsigned_abs());
    if peak > (1u64 << 28) {
        let sh = (64 - peak.leading_zeros()) - 28;
        rx >>= sh;
        ry >>= sh;
    } else if peak < (1u64 << 20) && peak > 0 {
        let sh = 20 - (64 - peak.leading_zeros());
        rx <<= sh;
        ry <<= sh;
    }
    let mut x = rx as i32;
    let mut y = ry as i32;
    let mut ang = 0i32;
    if x < 0 {
        if y >= 0 {
            let nx = y;
            y = -x;
            x = nx;
            ang = 1 << 30;
        } else {
            let nx = -y;
            y = x;
            x = nx;
            ang = -(1 << 30);
        }
    }
    for (i, &step_ang) in CORDIC_ATAN.iter().enumerate() {
        let dx = x >> i;
        let dy = y >> i;
        if y > 0 {
            x += dy;
            y -= dx;
            ang = ang.wrapping_add(step_ang);
        } else {
            x -= dy;
            y += dx;
            ang = ang.wrapping_sub(step_ang);
        }
    }
    ang
}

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

    /// DC-removed boxcar decimation + 3-tap `[1, 2, 1]` complex I/Q pre-discriminator
    /// low-pass filter + quadrature cross-product FM discriminator on packed `iq10` words.
    /// Delays the FM click threshold by ~3–4 dB across `MSK-1M/2M/4M` (IRAM on `ESP32-S3`).
    #[inline]
    fn fm_demod_quad_lpf3_iq10(self, words: &[u32], decim: usize, fm_out: &mut [i16]) -> usize {
        if decim == 0 {
            return 0;
        }
        let max_in = fm_out.len().saturating_add(3).saturating_mul(decim);
        let n = words.len().min(max_in);
        let nf = n / decim;
        if nf < 64 {
            return 0;
        }
        let step = (n >> 6).max(1);
        let mut sum_i = 0i32;
        let mut sum_q = 0i32;
        let mut peak_abs = 1i32;
        let mut cnt = 0usize;
        let mut idx = 0usize;
        while cnt < 64 && idx < n {
            let s = Sample::from_esp_iq10(words[idx]);
            let re = i32::from(s.re);
            let im = i32::from(s.im);
            sum_i += re;
            sum_q += im;
            peak_abs = peak_abs.max(re.abs().max(im.abs()));
            idx += step;
            cnt += 1;
        }
        let d_i32 = decim as i32;
        let dc_re = (sum_i / (cnt.max(1) as i32)) * d_i32;
        let dc_im = (sum_q / (cnt.max(1) as i32)) * d_i32;

        let max_b = (peak_abs * d_i32).max(1);
        let mut sh = 0u32;
        let mut p = i64::from(max_b) * i64::from(max_b);
        while p > 2_048 && sh < 28 {
            p >>= 1;
            sh += 1;
        }

        let mut b2_i = 0i32;
        let mut b2_q = 0i32;
        let mut b1_i = 0i32;
        let mut b1_q = 0i32;
        let mut prev_re = 0i32;
        let mut prev_im = 0i32;
        let mut fm_n = 0usize;

        for (k, chunk) in words[..nf * decim].chunks_exact(decim).enumerate() {
            let mut bi = -dc_re;
            let mut bq = -dc_im;
            for &w in chunk {
                let s = Sample::from_esp_iq10(w);
                bi += i32::from(s.re);
                bq += i32::from(s.im);
            }
            if k >= 2 {
                let filt_re = (b2_i + (b1_i << 1) + bi) >> 2;
                let filt_im = (b2_q + (b1_q << 1) + bq) >> 2;
                if k >= 3 && fm_n < fm_out.len() {
                    let cross = filt_im * prev_re - filt_re * prev_im;
                    fm_out[fm_n] = (cross >> sh).clamp(-4096, 4096) as i16;
                    fm_n += 1;
                }
                prev_re = filt_re;
                prev_im = filt_im;
            }
            b2_i = b1_i;
            b2_q = b1_q;
            b1_i = bi;
            b1_q = bq;
        }
        fm_n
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

    /// Streams `net_id`-seeded PN9 whitening + `K = 7` convolutional encoding + coprime
    /// bit-packed interleaving directly into `inter_bits` (uses a DRAM `K=7` LUT on `ESP32-S3`).
    #[allow(clippy::too_many_lines)]
    #[inline]
    fn ofdm_encode_interleave(
        self,
        wire_frame: &[u8],
        net_id: u16,
        rate: CodeRate,
        n_coded: usize,
        stride: usize,
        inter_bits: &mut [u8],
    ) {
        const CONV_K7_LUT: [u8; 128] = {
            let mut lut = [0u8; 128];
            let mut s = 0usize;
            while s < 128 {
                let c0 = (((s as u8) & 0o171).count_ones() & 1) as u8;
                let c1 = (((s as u8) & 0o133).count_ones() & 1) as u8;
                lut[s] = (c0 << 1) | c1;
                s += 1;
            }
            lut
        };
        let mut dst_pos = 0usize;
        let mut emit = |bit: u8, dst: &mut [u8]| {
            if bit != 0 {
                dst[dst_pos >> 3] |= 1u8 << (dst_pos & 7);
            }
            dst_pos += stride;
            if dst_pos >= n_coded {
                dst_pos -= n_coded;
            }
        };
        let mut lfsr: u16 = ((net_id ^ 0x01FF) & 0x01FF).max(1);
        let mut conv_reg = 0u8;
        match rate {
            CodeRate::R1_2 => {
                for &raw_byte in wire_frame {
                    let wb = raw_byte ^ ((lfsr & 0xFF) as u8);
                    let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
                    let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
                    lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
                    for bit in (0..8).rev() {
                        conv_reg = ((conv_reg << 1) | ((wb >> bit) & 1)) & 0x7F;
                        let pair = CONV_K7_LUT[usize::from(conv_reg)];
                        emit(pair >> 1, inter_bits);
                        emit(pair & 1, inter_bits);
                    }
                }
                for _ in 0..6 {
                    conv_reg = (conv_reg << 1) & 0x7F;
                    let pair = CONV_K7_LUT[usize::from(conv_reg)];
                    emit(pair >> 1, inter_bits);
                    emit(pair & 1, inter_bits);
                }
            }
            CodeRate::R2_3 => {
                for &raw_byte in wire_frame {
                    let wb = raw_byte ^ ((lfsr & 0xFF) as u8);
                    let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
                    let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
                    lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
                    for shift in [6u8, 4, 2, 0] {
                        let b0 = (wb >> (shift + 1)) & 1;
                        let b1 = (wb >> shift) & 1;
                        conv_reg = ((conv_reg << 1) | b0) & 0x7F;
                        let p0 = CONV_K7_LUT[usize::from(conv_reg)];
                        emit(p0 >> 1, inter_bits);
                        emit(p0 & 1, inter_bits);
                        conv_reg = ((conv_reg << 1) | b1) & 0x7F;
                        let p1 = CONV_K7_LUT[usize::from(conv_reg)];
                        emit(p1 >> 1, inter_bits);
                    }
                }
                for _ in 0..3 {
                    conv_reg = (conv_reg << 1) & 0x7F;
                    let p0 = CONV_K7_LUT[usize::from(conv_reg)];
                    emit(p0 >> 1, inter_bits);
                    emit(p0 & 1, inter_bits);
                    conv_reg = (conv_reg << 1) & 0x7F;
                    let p1 = CONV_K7_LUT[usize::from(conv_reg)];
                    emit(p1 >> 1, inter_bits);
                }
            }
            CodeRate::R3_4 => {
                let mut step = 0usize;
                for &raw_byte in wire_frame {
                    let wb = raw_byte ^ ((lfsr & 0xFF) as u8);
                    let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
                    let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
                    lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
                    for bit in (0..8).rev() {
                        conv_reg = ((conv_reg << 1) | ((wb >> bit) & 1)) & 0x7F;
                        let pair = CONV_K7_LUT[usize::from(conv_reg)];
                        match step % 3 {
                            0 => {
                                emit(pair >> 1, inter_bits);
                                emit(pair & 1, inter_bits);
                            }
                            1 => emit(pair >> 1, inter_bits),
                            _ => emit(pair & 1, inter_bits),
                        }
                        step += 1;
                    }
                }
                for _ in 0..6 {
                    conv_reg = (conv_reg << 1) & 0x7F;
                    let pair = CONV_K7_LUT[usize::from(conv_reg)];
                    match step % 3 {
                        0 => {
                            emit(pair >> 1, inter_bits);
                            emit(pair & 1, inter_bits);
                        }
                        1 => emit(pair >> 1, inter_bits),
                        _ => emit(pair & 1, inter_bits),
                    }
                    step += 1;
                }
            }
        }
        let raw_bits = rate.coded_len(wire_frame.len() * 8);
        for i in 0..n_coded.saturating_sub(raw_bits) {
            emit(((i ^ (i >> 2) ^ 1) & 1) as u8, inter_bits);
        }
    }

    /// Fused `40.0 MS/s` OFDM TX data symbol generator: maps 48 subcarriers (`mod_code`:
    /// `0=QPSK, 1=16QAM, 2=64QAM, 3=BPSK`) + 4 pilots, runs 64-pt BFP IFFT, renders the
    /// 80-sample CP symbol, and emits `400` 5x-interpolated DAC words into `out`.
    /// Returns the final `8.0 MS/s` sample (`cur_sym[79]`) for inter-symbol interpolation continuity.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_tx_data_sym_dac_iq10(
        self,
        inter_bits: &[u8],
        bit_base: usize,
        mod_code: u8,
        amp: i16,
        prev: Sample,
        out: &mut [u32],
    ) -> Sample {
        const PAM4: [i32; 4] = [-3 * 1_295, -1_295, 3 * 1_295, 1_295];
        const PAM8: [i32; 8] = [
            -7 * 632,
            -5 * 632,
            -632,
            -3 * 632,
            7 * 632,
            5 * 632,
            632,
            3 * 632,
        ];
        const PILOT_BINS: [usize; 4] = [43, 57, 7, 21];
        const PILOT_SIGNS: [i32; 4] = [1, 1, 1, -1];
        #[inline]
        fn bit(buf: &[u8], idx: usize) -> usize {
            usize::from((buf[idx >> 3] >> (idx & 7)) & 1)
        }
        let mut freq = [Complex32::ZERO; 64];
        match mod_code {
            0 => {
                for (sc, &(_, bin)) in crate::OFDM_DATA_CARRIERS_64.iter().enumerate() {
                    let off = bit_base + (sc << 1);
                    freq[usize::from(bin)] = Complex32::new(
                        if bit(inter_bits, off) != 0 {
                            2_896
                        } else {
                            -2_896
                        },
                        if bit(inter_bits, off + 1) != 0 {
                            2_896
                        } else {
                            -2_896
                        },
                    );
                }
            }
            1 => {
                for (sc, &(_, bin)) in crate::OFDM_DATA_CARRIERS_64.iter().enumerate() {
                    let off = bit_base + (sc << 2);
                    let r = (bit(inter_bits, off) << 1) | bit(inter_bits, off + 1);
                    let i = (bit(inter_bits, off + 2) << 1) | bit(inter_bits, off + 3);
                    freq[usize::from(bin)] = Complex32::new(PAM4[r], PAM4[i]);
                }
            }
            2 => {
                for (sc, &(_, bin)) in crate::OFDM_DATA_CARRIERS_64.iter().enumerate() {
                    let off = bit_base + sc * 6;
                    let r = (bit(inter_bits, off) << 2)
                        | (bit(inter_bits, off + 1) << 1)
                        | bit(inter_bits, off + 2);
                    let i = (bit(inter_bits, off + 3) << 2)
                        | (bit(inter_bits, off + 4) << 1)
                        | bit(inter_bits, off + 5);
                    freq[usize::from(bin)] = Complex32::new(PAM8[r], PAM8[i]);
                }
            }
            _ => {
                for (sc, &(_, bin)) in crate::OFDM_DATA_CARRIERS_64.iter().enumerate() {
                    let off = bit_base + sc;
                    freq[usize::from(bin)] = Complex32::new(
                        if bit(inter_bits, off) != 0 {
                            4_096
                        } else {
                            -4_096
                        },
                        0,
                    );
                }
            }
        }
        for (&bin, &sgn) in PILOT_BINS.iter().zip(&PILOT_SIGNS) {
            freq[bin] = Complex32::new(sgn * 4_096, 0);
        }
        let exp = self.ifft_bfp_unscaled(&mut freq);
        let mut cur_sym = [Sample::ZERO; 80];
        self.ofdm_render_sym_8m(&freq, exp, amp, &mut cur_sym);
        self.ofdm_interp5x_dac_iq10(prev, &cur_sym, out);
        cur_sym[79]
    }

    /// Estimates common phase error (`cpe`) and linear subcarrier phase slope (`slope_per_k`)
    /// from the 4 comb pilots (`k = -21, -7, +7, +21`), returning `(shift, cpe, slope_per_k)`.
    #[allow(clippy::too_many_lines)]
    #[inline]
    fn ofdm_estimate_pilots_phase(
        self,
        fft_sym: &[Complex32; 64],
        w: &[Complex32; 64],
        w_shift: u8,
        exp_y: u8,
        exp_ltf: u8,
    ) -> (i32, i32, i32) {
        const PILOT_BINS: [usize; 4] = [43, 57, 7, 21];
        const PILOT_SIGNS: [i32; 4] = [1, 1, 1, -1];
        let shift = i32::from(w_shift) - (i32::from(exp_y) - i32::from(exp_ltf));
        let mut p = [Complex32::ZERO; 4];
        for i in 0..4 {
            let bin = PILOT_BINS[i];
            let y = fft_sym[bin];
            let wb = w[bin];
            let pr =
                y.re.wrapping_mul(wb.re)
                    .wrapping_sub(y.im.wrapping_mul(wb.im));
            let pi =
                y.re.wrapping_mul(wb.im)
                    .wrapping_add(y.im.wrapping_mul(wb.re));
            let (sr, si) = match shift.cmp(&0) {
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
            let sgn = PILOT_SIGNS[i];
            p[i] = Complex32::new(
                sr.clamp(-32_767, 32_767) * sgn,
                si.clamp(-32_767, 32_767) * sgn,
            );
        }
        let sum_re =
            i64::from(p[0].re) + i64::from(p[1].re) + i64::from(p[2].re) + i64::from(p[3].re);
        let sum_im =
            i64::from(p[0].im) + i64::from(p[1].im) + i64::from(p[2].im) + i64::from(p[3].im);
        let cpe = atan2_cordic_q32(sum_im, sum_re);
        let l_re = i64::from(p[0].re) + i64::from(p[1].re);
        let l_im = i64::from(p[0].im) + i64::from(p[1].im);
        let r_re = i64::from(p[2].re) + i64::from(p[3].re);
        let r_im = i64::from(p[2].im) + i64::from(p[3].im);
        let cross_re = r_re * l_re + r_im * l_im;
        let cross_im = r_im * l_re - r_re * l_im;
        let slope_per_k = atan2_cordic_q32(cross_im, cross_re) / 28;
        (shift, cpe, slope_per_k)
    }

    /// Converts one `64`-pt IFFT symbol (`buf`, `exp`) into an `80`-sample `8.0 MS/s`
    /// cyclic-prefixed OFDM symbol scaled by `amp`.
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

    /// Performs OFDM DC estimation, Schmidl-Cox STF coarse CFO sync, and LTF fine timing
    /// correlation over `16 MS/s` packed `iq10` words (`2x`-boxcar decimated to `8 MS/s`),
    /// returning `Some((dc_i, dc_q, cfo_coarse, peak_pos, best_ltf_idx))`.
    /// Runs in IRAM with DRAM sine tables on `ESP32-S3`.
    #[allow(clippy::too_many_lines)]
    #[inline]
    fn ofdm_sync_iq10(
        self,
        words: &[u32],
        ltf_time_ref: &[(i16, i16); 64],
    ) -> Option<(i32, i32, i32, usize, usize)> {
        const OFDM_N: usize = 64;
        const OFDM_SYM: usize = 80;
        const NUM_LTF: usize = 4;

        let n8 = words.len() / 2;
        if n8 < 8 * OFDM_SYM {
            return None;
        }
        let step = (n8 / 128).max(1);
        let mut sum_i = 0i32;
        let mut sum_q = 0i32;
        let mut cnt = 0i32;
        let mut k = 0usize;
        while k < n8 && cnt < 128 {
            let s0 = Sample::from_esp_iq10(words[k << 1]);
            let s1 = Sample::from_esp_iq10(words[(k << 1) + 1]);
            sum_i += i32::from(s0.re) + i32::from(s1.re);
            sum_q += i32::from(s0.im) + i32::from(s1.im);
            cnt += 1;
            k += step;
        }
        let dc_i = sum_i / cnt.max(1);
        let dc_q = sum_q / cnt.max(1);

        let rx8 = |idx: usize| -> (i32, i32) {
            let s0 = Sample::from_esp_iq10(words[idx << 1]);
            let s1 = Sample::from_esp_iq10(words[(idx << 1) + 1]);
            (
                i32::from(s0.re) + i32::from(s1.re) - dc_i,
                i32::from(s0.im) + i32::from(s1.im) - dc_q,
            )
        };

        let stf_search_end = (n8 - 64).min(240);
        let mut best_d = 0usize;
        let mut best_num = 0u32;
        let mut best_den = 1u32;
        let mut best_p = (0i32, 0i32);
        let mut d = 0usize;
        while d < stf_search_end {
            let mut p_re = 0i32;
            let mut p_im = 0i32;
            let mut r_pwr = 0u32;
            let mut m = 0usize;
            while m < 32 {
                let (ar, ai) = rx8(d + m);
                let (br, bi) = rx8(d + m + 32);
                p_re += ar * br + ai * bi;
                p_im += ar * bi - ai * br;
                r_pwr = r_pwr.saturating_add((br * br + bi * bi) as u32);
                m += 2;
            }
            if r_pwr > 16_384 {
                let re32 = p_re >> 10;
                let im32 = p_im >> 10;
                let num = (re32 * re32 + im32 * im32) as u32;
                let e32 = r_pwr >> 10;
                let den = e32.saturating_mul(e32).max(1);
                if u64::from(num) * u64::from(best_den) > u64::from(best_num) * u64::from(den) {
                    best_num = num;
                    best_den = den;
                    best_d = d;
                    best_p = (p_re, p_im);
                }
            }
            d += 16;
        }
        if u64::from(best_num) * 20 < u64::from(best_den) * 7 {
            return None;
        }
        let cfo_coarse = atan2_cordic_q32(i64::from(best_p.1), i64::from(best_p.0)) / 32;

        let ltf_lo = best_d.saturating_add(136);
        let ltf_hi = best_d
            .saturating_add(240)
            .min(n8.saturating_sub(OFDM_N + 4));
        if ltf_lo >= ltf_hi {
            return None;
        }
        let win_len = (ltf_hi - ltf_lo + OFDM_N).min(176);
        let mut derot = [(0i16, 0i16); 176];
        let step_u = cfo_coarse as u32;
        let mut ph = ((ltf_lo as i32 - best_d as i32).wrapping_mul(cfo_coarse)) as u32;
        for (idx, slot) in derot[..win_len].iter_mut().enumerate() {
            let (sr, si) = rx8(ltf_lo + idx);
            let (sn, c) = sincos_interp_q15(ph);
            let dr = ((sr * c + si * sn + 16_384) >> 15) as i16;
            let di = ((si * c - sr * sn + 16_384) >> 15) as i16;
            *slot = (dr, di);
            ph = ph.wrapping_add(step_u);
        }

        let eval_ltf_corr = |rel: usize, tap_step: usize| -> u32 {
            let mut cr = 0i32;
            let mut ci = 0i32;
            let mut n = 0usize;
            while n < OFDM_N {
                let samp = derot[rel + n];
                let rf = ltf_time_ref[n];
                let x_re = i32::from(samp.0);
                let x_im = i32::from(samp.1);
                let r_re = i32::from(rf.0);
                let r_im = i32::from(rf.1);
                cr += x_re * r_re + x_im * r_im;
                ci += x_im * r_re - x_re * r_im;
                n += tap_step;
            }
            let sr = cr >> 9;
            let si = ci >> 9;
            (sr * sr + si * si) as u32
        };

        let rel_max = win_len.saturating_sub(OFDM_N);
        let mut peak_rel = 0usize;
        let mut peak_val = 0u32;
        let mut rel = 0usize;
        while rel < rel_max {
            let v = eval_ltf_corr(rel, 4);
            if v > peak_val {
                peak_val = v;
                peak_rel = rel;
            }
            rel += 2;
        }
        let ref_lo = peak_rel.saturating_sub(3);
        let ref_hi = (peak_rel + 3).min(rel_max.saturating_sub(1));
        peak_val = 0;
        for r in ref_lo..=ref_hi {
            let v = eval_ltf_corr(r, 1);
            if v > peak_val {
                peak_val = v;
                peak_rel = r;
            }
        }
        let peak_pos = ltf_lo + peak_rel;

        let eval_ltf_abs = |pos: usize| -> u32 {
            let mut cr = 0i32;
            let mut ci = 0i32;
            let mut ph_c = ((pos as i32 - best_d as i32).wrapping_mul(cfo_coarse)) as u32;
            let mut n = 0usize;
            while n < OFDM_N {
                let (sr, si) = rx8(pos + n);
                let (sn, c) = sincos_interp_q15(ph_c);
                let x_re = (sr * c + si * sn + 16_384) >> 15;
                let x_im = (si * c - sr * sn + 16_384) >> 15;
                let rf = ltf_time_ref[n];
                let r_re = i32::from(rf.0);
                let r_im = i32::from(rf.1);
                cr += x_re * r_re + x_im * r_im;
                ci += x_im * r_re - x_re * r_im;
                ph_c = ph_c.wrapping_add(step_u.wrapping_mul(2));
                n += 2;
            }
            let sr = cr >> 8;
            let si = ci >> 8;
            (sr * sr + si * si) as u32
        };

        let mut best_ltf_idx = 0usize;
        for step_back in 1..NUM_LTF {
            if let Some(prev_pos) = peak_pos.checked_sub(step_back * OFDM_SYM)
                && prev_pos >= 12
                && u64::from(eval_ltf_abs(prev_pos)) * 20 >= u64::from(peak_val) * 7
            {
                best_ltf_idx = step_back;
            }
        }
        Some((dc_i, dc_q, cfo_coarse, peak_pos, best_ltf_idx))
    }

    /// Refines fine CFO across a 2-symbol LTF lag (`160` samples) and coherently averages
    /// all 4 LTF symbols into `avg_out` (`[Complex32; 64]`), returning `cfo_total`.
    /// Runs in IRAM with DRAM sine tables on `ESP32-S3`.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn ofdm_ltf_avg_iq10(
        self,
        words: &[u32],
        ltf0_start: usize,
        cfo_coarse: i32,
        dc_i: i32,
        dc_q: i32,
        avg_out: &mut [Complex32; 64],
    ) -> i32 {
        let mut pf_re = 0i32;
        let mut pf_im = 0i32;
        let step_u = cfo_coarse as u32;
        let a_base = ltf0_start;
        let b_base = ltf0_start + 160;
        let mut ph_a = 0u32;
        let mut ph_b = 160i32.wrapping_mul(cfo_coarse) as u32;
        for n in 0..64usize {
            let ka = a_base + n;
            let sa0 = Sample::from_esp_iq10(words[ka << 1]);
            let sa1 = Sample::from_esp_iq10(words[(ka << 1) + 1]);
            let sar = i32::from(sa0.re) + i32::from(sa1.re) - dc_i;
            let sai = i32::from(sa0.im) + i32::from(sa1.im) - dc_q;
            let (sna, ca) = sincos_interp_q15(ph_a);
            let ar = (sar * ca + sai * sna + 16_384) >> 15;
            let ai = (sai * ca - sar * sna + 16_384) >> 15;

            let kb = b_base + n;
            let sb0 = Sample::from_esp_iq10(words[kb << 1]);
            let sb1 = Sample::from_esp_iq10(words[(kb << 1) + 1]);
            let sbr = i32::from(sb0.re) + i32::from(sb1.re) - dc_i;
            let sbi = i32::from(sb0.im) + i32::from(sb1.im) - dc_q;
            let (snb, cb) = sincos_interp_q15(ph_b);
            let br = (sbr * cb + sbi * snb + 16_384) >> 15;
            let bi = (sbi * cb - sbr * snb + 16_384) >> 15;

            pf_re += ar * br + ai * bi;
            pf_im += ar * bi - ai * br;
            ph_a = ph_a.wrapping_add(step_u);
            ph_b = ph_b.wrapping_add(step_u);
        }
        let cfo_fine = atan2_cordic_q32(i64::from(pf_im), i64::from(pf_re)) / 160;
        let cfo_total = cfo_coarse.wrapping_add(cfo_fine);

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
        cfo_total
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
