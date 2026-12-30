//! Pure-integer, `#![no_std]`, zero-heap block-floating-point Radix-2 FFT/IFFT
//! (`N = 2..=1024`, powers of two).
//!
//! ## What is Block Floating Point (BFP)?
//! Each butterfly stage of a Radix-2 FFT can double the amplitude of complex
//! values. With fixed 16- or 32-bit integers, scaling down on every stage wastes
//! dynamic range on quiet signals, while never scaling risks overflow. Block
//! Floating Point tracks the maximum magnitude across the whole buffer after
//! each stage; only if the peak exceeds `BFP_STAGE_LIMIT` (`16,384`) does it
//! right-shift every element by 1 bit and increment a shared exponent `exp`.
//! The true unnormalized DFT bin equals `buf[k] * 2^exp`.
//!
//! Uses a single 256-entry Q15 sine lookup table (512 B `.rodata`), pure 32-bit
//! butterflies (zero `i64` multiplies, zero floating-point), and achieves
//! `> 45–55 dB` roundtrip SQNR across `N = 64..1024`.

use crate::Sample;

/// Signed 32-bit complex sample for block-floating-point FFT/IFFT processing.
///
/// Marked `#[repr(C)]` so hardware DSP backends (such as ESP32-S3 PIE assembly)
/// can safely view `&mut [Complex32]` as interleaved `[re, im]` `i32` pairs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct Complex32 {
    /// In-phase (real) component.
    pub re: i32,
    /// Quadrature (imaginary) component.
    pub im: i32,
}

impl Complex32 {
    /// Zero complex value (`0 + 0j`).
    pub const ZERO: Self = Self { re: 0, im: 0 };

    /// Creates a new complex integer value.
    #[must_use]
    #[inline]
    pub const fn new(re: i32, im: i32) -> Self {
        Self { re, im }
    }

    /// Promotes a 16-bit baseband [`Sample`] into [`Complex32`].
    #[must_use]
    #[inline]
    pub const fn from_sample(s: Sample) -> Self {
        Self {
            re: s.re as i32,
            im: s.im as i32,
        }
    }

    /// Squared magnitude `re^2 + im^2` in `u64` (overflow-free for all `i32` inputs).
    #[must_use]
    #[inline]
    pub const fn mag_sq(self) -> u64 {
        let r = self.re as i64;
        let i = self.im as i64;
        (r * r + i * i) as u64
    }
}

/// 256-entry Q15 sine table: `round(sin(2 * pi * k / 256) * 32767)` for `k in 0..256`.
///
/// Covers all power-of-two FFT sizes up to `N = 256` directly via stride
/// `256 / stage_len`, and `N = 512..=1024` via linear interpolation.
/// `cos(2 * pi * k / 256)` is `SIN256_Q15[(k + 64) & 255]`.
pub const SIN256_Q15: [i16; 256] = [
    0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787,
    21403, 22005, 22594, 23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683,
    28105, 28510, 28898, 29268, 29621, 29956, 30273, 30571, 30852, 31113, 31356, 31580, 31785,
    31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767, 32757, 32728, 32678,
    32609, 32521, 32412, 32285, 32137, 31971, 31785, 31580, 31356, 31113, 30852, 30571, 30273,
    29956, 29621, 29268, 28898, 28510, 28105, 27683, 27245, 26790, 26319, 25832, 25329, 24811,
    24279, 23731, 23170, 22594, 22005, 21403, 20787, 20159, 19519, 18868, 18204, 17530, 16846,
    16151, 15446, 14732, 14010, 13279, 12539, 11793, 11039, 10278, 9512, 8739, 7962, 7179, 6393,
    5602, 4808, 4011, 3212, 2410, 1608, 804, 0, -804, -1608, -2410, -3212, -4011, -4808, -5602,
    -6393, -7179, -7962, -8739, -9512, -10278, -11039, -11793, -12539, -13279, -14010, -14732,
    -15446, -16151, -16846, -17530, -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
    -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790, -27245, -27683, -28105, -28510,
    -28898, -29268, -29621, -29956, -30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971,
    -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757, -32767, -32757, -32728, -32678,
    -32609, -32521, -32412, -32285, -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
    -30273, -29956, -29621, -29268, -28898, -28510, -28105, -27683, -27245, -26790, -26319, -25832,
    -25329, -24811, -24279, -23731, -23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868,
    -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279, -12539, -11793, -11039, -10278,
    -9512, -8739, -7962, -7179, -6393, -5602, -4808, -4011, -3212, -2410, -1608, -804,
];

/// Linearly interpolated `(sin(phase), cos(phase))` in Q15 from [`SIN256_Q15`],
/// where `phase` spans `[0, 2^32)` for `[0, 2*pi)` (`> 80 dB` SFDR).
#[must_use]
#[inline]
pub fn sincos_interp_q15(phase: u32) -> (i32, i32) {
    let idx = (phase >> 24) as usize;
    let frac = ((phase >> 8) & 0xFFFF) as i32;
    let s0 = i32::from(SIN256_Q15[idx]);
    let s1 = i32::from(SIN256_Q15[(idx + 1) & 255]);
    let sin = s0 + (((s1 - s0) * frac + 32_768) >> 16);
    let c_idx = (idx + 64) & 255;
    let c0 = i32::from(SIN256_Q15[c_idx]);
    let c1 = i32::from(SIN256_Q15[(c_idx + 1) & 255]);
    let cos = c0 + (((c1 - c0) * frac + 32_768) >> 16);
    (sin, cos)
}

/// Guard threshold keeping `|re|, |im| <= 32767` before every Q15 multiply so
/// `b_r * wr - b_i * wi` can never overflow signed 32-bit arithmetic (`< 1.52e9 < i32::MAX`).
const BFP_STAGE_LIMIT: i32 = 16_384;

/// In-place bit-reversal permutation for power-of-two lengths (`2..=1024`).
#[inline]
fn bit_reverse(buf: &mut [Complex32]) {
    let n = buf.len();
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while (j & bit) != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            buf.swap(i, j);
        }
    }
}

#[inline]
fn bfp_downshift_if_needed(buf: &mut [Complex32], peak: i32, exp: &mut u8) {
    if peak > BFP_STAGE_LIMIT {
        for c in buf.iter_mut() {
            c.re = (c.re + 1) >> 1;
            c.im = (c.im + 1) >> 1;
        }
        *exp = exp.saturating_add(1);
    }
}

#[inline]
fn bfp_stage0_stage1(buf: &mut [Complex32], inverse: bool, mut peak: i32, exp: &mut u8) -> i32 {
    // Stage 0 (half = 1, step = 2): all twiddles are (1, 0) -> zero multiplies.
    bfp_downshift_if_needed(buf, peak, exp);
    let mut next_peak = 0i32;
    for pair in buf.as_chunks_mut::<2>().0 {
        let (a, b) = (pair[0], pair[1]);
        let (r0, i0) = (a.re + b.re, a.im + b.im);
        let (r1, i1) = (a.re - b.re, a.im - b.im);
        pair[0] = Complex32::new(r0, i0);
        pair[1] = Complex32::new(r1, i1);
        next_peak = next_peak
            .max(r0.abs())
            .max(i0.abs())
            .max(r1.abs())
            .max(i1.abs());
    }
    peak = next_peak;

    // Stage 1 (half = 2, step = 4): twiddles are (1, 0) and (0, ±1) -> zero multiplies.
    if buf.len() >= 4 {
        bfp_downshift_if_needed(buf, peak, exp);
        next_peak = 0;
        for quad in buf.as_chunks_mut::<4>().0 {
            let (a0, b0) = (quad[0], quad[2]);
            let (r0, i0) = (a0.re + b0.re, a0.im + b0.im);
            let (r2, i2) = (a0.re - b0.re, a0.im - b0.im);
            quad[0] = Complex32::new(r0, i0);
            quad[2] = Complex32::new(r2, i2);

            let (a1, b1) = (quad[1], quad[3]);
            let (tr, ti) = if inverse {
                (-b1.im, b1.re)
            } else {
                (b1.im, -b1.re)
            };
            let (r1, i1) = (a1.re + tr, a1.im + ti);
            let (r3, i3) = (a1.re - tr, a1.im - ti);
            quad[1] = Complex32::new(r1, i1);
            quad[3] = Complex32::new(r3, i3);
            next_peak = next_peak
                .max(r0.abs())
                .max(i0.abs())
                .max(r1.abs())
                .max(i1.abs())
                .max(r2.abs())
                .max(i2.abs())
                .max(r3.abs())
                .max(i3.abs());
        }
        peak = next_peak;
    }
    peak
}

/// Runs one Radix-2 butterfly stage for `step <= 256` using direct [`SIN256_Q15`] lookups.
#[inline]
fn bfp_stage_direct(buf: &mut [Complex32], half: usize, step: usize, sign: i32) -> i32 {
    let mut next_peak = 0i32;
    let tw_stride = 256 / step;
    for group in buf.chunks_exact_mut(step) {
        let (lo, hi) = group.split_at_mut(half);
        let (a0, b0) = (lo[0], hi[0]);
        let (r0, i0) = (a0.re + b0.re, a0.im + b0.im);
        let (r1, i1) = (a0.re - b0.re, a0.im - b0.im);
        lo[0] = Complex32::new(r0, i0);
        hi[0] = Complex32::new(r1, i1);
        next_peak = next_peak
            .max(r0.abs())
            .max(i0.abs())
            .max(r1.abs())
            .max(i1.abs());

        let mut idx = tw_stride;
        for (a_slot, b_slot) in lo[1..].iter_mut().zip(hi[1..].iter_mut()) {
            let wr = i32::from(SIN256_Q15[(idx + 64) & 255]);
            let wi = sign * i32::from(SIN256_Q15[idx & 255]);
            idx += tw_stride;
            let (a, b) = (*a_slot, *b_slot);
            let tr = (b.re * wr - b.im * wi + 16_384) >> 15;
            let ti = (b.re * wi + b.im * wr + 16_384) >> 15;
            let (pr, pi) = (a.re + tr, a.im + ti);
            let (qr, qi) = (a.re - tr, a.im - ti);
            *a_slot = Complex32::new(pr, pi);
            *b_slot = Complex32::new(qr, qi);
            next_peak = next_peak
                .max(pr.abs())
                .max(pi.abs())
                .max(qr.abs())
                .max(qi.abs());
        }
    }
    next_peak
}

/// Runs one Radix-2 butterfly stage for `step == 512` or `1024` using linearly
/// interpolated Q15 twiddles from [`SIN256_Q15`] (`> 78 dB` twiddle SFDR, zero extra `.rodata`).
#[inline]
fn bfp_stage_interp(buf: &mut [Complex32], half: usize, step: usize, sign: i32) -> i32 {
    let mut next_peak = 0i32;
    let tw_q2_stride = 1024 / step;
    for group in buf.chunks_exact_mut(step) {
        let (lo, hi) = group.split_at_mut(half);
        let (a0, b0) = (lo[0], hi[0]);
        let (r0, i0) = (a0.re + b0.re, a0.im + b0.im);
        let (r1, i1) = (a0.re - b0.re, a0.im - b0.im);
        lo[0] = Complex32::new(r0, i0);
        hi[0] = Complex32::new(r1, i1);
        next_peak = next_peak
            .max(r0.abs())
            .max(i0.abs())
            .max(r1.abs())
            .max(i1.abs());

        let mut pos_q2 = tw_q2_stride;
        for (a_slot, b_slot) in lo[1..].iter_mut().zip(hi[1..].iter_mut()) {
            let i0_t = pos_q2 >> 2;
            let frac = (pos_q2 & 3) as i32;
            let s0 = i32::from(SIN256_Q15[i0_t & 255]);
            let s1 = i32::from(SIN256_Q15[(i0_t + 1) & 255]);
            let c0 = i32::from(SIN256_Q15[(i0_t + 64) & 255]);
            let c1 = i32::from(SIN256_Q15[(i0_t + 65) & 255]);
            let wr = c0 + (((c1 - c0) * frac + 2) >> 2);
            let wi = sign * (s0 + (((s1 - s0) * frac + 2) >> 2));
            pos_q2 += tw_q2_stride;

            let (a, b) = (*a_slot, *b_slot);
            let tr = (b.re * wr - b.im * wi + 16_384) >> 15;
            let ti = (b.re * wi + b.im * wr + 16_384) >> 15;
            let (pr, pi) = (a.re + tr, a.im + ti);
            let (qr, qi) = (a.re - tr, a.im - ti);
            *a_slot = Complex32::new(pr, pi);
            *b_slot = Complex32::new(qr, qi);
            next_peak = next_peak
                .max(pr.abs())
                .max(pi.abs())
                .max(qr.abs())
                .max(qi.abs());
        }
    }
    next_peak
}

/// Core in-place block-floating-point Radix-2 DIT FFT/IFFT engine.
///
/// Supported lengths: `2, 4, 8, 16, 32, 64, 128, 256, 512, 1024`. Returns the
/// total block-floating-point right-shift exponent `exp` applied across stages
/// (so the true mathematical unnormalized DFT value is `buf[k] * 2^exp`).
#[inline(never)]
fn bfp_radix2_core(buf: &mut [Complex32], inverse: bool) -> u8 {
    let n = buf.len();
    if !(2..=1024).contains(&n) || !n.is_power_of_two() {
        return 0;
    }

    // Pre-scale if caller supplied large i32 values so stage 0 cannot overflow.
    let mut exp = 0u8;
    let mut peak = 0i32;
    for c in buf.iter() {
        peak = peak.max(c.re.saturating_abs()).max(c.im.saturating_abs());
    }
    if peak > BFP_STAGE_LIMIT {
        let mut sh = 0u8;
        let mut v = peak;
        while v > BFP_STAGE_LIMIT && sh < 16 {
            v >>= 1;
            sh += 1;
        }
        for c in buf.iter_mut() {
            c.re >>= sh;
            c.im >>= sh;
        }
        exp = exp.saturating_add(sh);
        peak >>= sh;
    }

    bit_reverse(buf);
    peak = bfp_stage0_stage1(buf, inverse, peak, &mut exp);

    // Stages 2..log2(N) (half >= 4): Q15 twiddle butterflies with in-flight peak tracking.
    let mut half = 4usize;
    let sign = if inverse { 1i32 } else { -1i32 };
    while half < n {
        bfp_downshift_if_needed(buf, peak, &mut exp);
        let step = half << 1;
        peak = if step <= 256 {
            bfp_stage_direct(buf, half, step, sign)
        } else {
            bfp_stage_interp(buf, half, step, sign)
        };
        half = step;
    }

    exp
}

/// Computes an in-place forward block-floating-point Radix-2 FFT (`N = 2..=1024`).
///
/// Returns the block-floating-point shift exponent `exp`: the true mathematical
/// unnormalized DFT bin equals `buf[k] * 2^exp`.
pub fn fft_bfp(buf: &mut [Complex32]) -> u8 {
    bfp_radix2_core(buf, false)
}

/// Computes an in-place inverse block-floating-point Radix-2 IFFT (`N = 2..=1024`),
/// returning the net shift exponent `exp` **before** `1/N` normalization.
///
/// The true mathematical IFFT (`(1/N) * sum X[k] e^{+j 2pi kn/N}`) equals
/// `buf[n] * 2^(exp - log2(N))`.
pub fn ifft_bfp_unscaled(buf: &mut [Complex32]) -> u8 {
    bfp_radix2_core(buf, true)
}

/// Computes an in-place normalized inverse FFT (`1/N` applied, accounting for
/// `input_exp` from a preceding [`fft_bfp`] call) so `ifft(fft(x)) ≈ x`.
pub fn ifft_bfp(buf: &mut [Complex32], input_exp: u8) {
    let n = buf.len();
    if !(2..=1024).contains(&n) || !n.is_power_of_two() {
        return;
    }
    let log2_n = n.trailing_zeros() as i32;
    let out_exp = i32::from(bfp_radix2_core(buf, true));
    let net_shift = log2_n - i32::from(input_exp) - out_exp;
    if net_shift > 0 {
        let sh = net_shift as u32;
        let round = 1i32 << (sh - 1);
        for c in buf.iter_mut() {
            c.re = (c.re + round) >> sh;
            c.im = (c.im + round) >> sh;
        }
    } else if net_shift < 0 {
        let sh = (-net_shift) as u32;
        for c in buf.iter_mut() {
            c.re = c.re.saturating_mul(1i32 << sh.min(15));
            c.im = c.im.saturating_mul(1i32 << sh.min(15));
        }
    }
}

/// Applies a Q15 Hann window `0.5 * (1 - cos(2*pi*i/N))` in-place to `buf`
/// (`N <= 256`, power of two) to suppress spectral leakage before an FFT.
pub fn apply_hann_window(buf: &mut [Complex32]) {
    let n = buf.len();
    if !(2..=256).contains(&n) || !n.is_power_of_two() {
        return;
    }
    let stride = 256 / n;
    for (i, c) in buf.iter_mut().enumerate() {
        let cos_q15 = i32::from(SIN256_Q15[(i * stride + 64) & 255]);
        // w in [0, 32768] representing [0.0, 1.0] in Q15.
        let w = (32_768 - cos_q15) >> 1;
        c.re = (c.re * w + 16_384) >> 15;
        c.im = (c.im * w + 16_384) >> 15;
    }
}

/// 16-entry `10 * log10(1 + m/16)` table in `Q4` (`1/16 dB` units) for integer dB conversion.
const LOG10_FRAC_Q4: [i16; 16] = [0, 4, 8, 12, 16, 19, 22, 26, 29, 32, 35, 38, 40, 43, 46, 48];

/// Converts an unsigned linear power value (plus optional BFP exponent `bfp_exp`
/// where amplitude was shifted right by `bfp_exp`, so power was shifted by `2 * bfp_exp`)
/// into `10 * log10(power)` in `Q4` (`1/16 dB` units) using zero floating-point.
///
/// Returns `-1600` (`-100.0 dB`) for `power == 0`.
#[must_use]
pub fn power_to_db_q4(power: u64, bfp_exp: u8) -> i16 {
    if power == 0 {
        return -1_600;
    }
    let msb = power.ilog2();
    let frac_idx = if msb >= 4 {
        ((power >> (msb - 4)) & 0xF) as usize
    } else {
        ((power << (4 - msb)) & 0xF) as usize
    };
    // 10 * log10(2) = 3.0103 dB = 48.1648 in Q4 -> (bits * 48165) / 1000.
    let total_bits = i32::from(bfp_exp) * 2 + (msb as i32);
    let db_q4 = (total_bits * 48_165) / 1_000 + i32::from(LOG10_FRAC_Q4[frac_idx]);
    db_q4.clamp(-1_600, 3_200) as i16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_64_single_tone_lands_on_exact_bin() {
        // Tone at bin k = 7 -> exp(+j 2*pi*7*n/64).
        let mut buf = [Complex32::ZERO; 64];
        for (n, slot) in buf.iter_mut().enumerate() {
            let idx = (n * 7 * 4) & 255;
            let re = i32::from(SIN256_Q15[(idx + 64) & 255]) >> 7;
            let im = i32::from(SIN256_Q15[idx]) >> 7;
            *slot = Complex32::new(re, im);
        }
        let exp = fft_bfp(&mut buf);
        let mut peak_bin = 0usize;
        let mut peak_pwr = 0u64;
        let mut second_pwr = 0u64;
        for (k, c) in buf.iter().enumerate() {
            let p = c.mag_sq();
            if p > peak_pwr {
                second_pwr = peak_pwr;
                peak_pwr = p;
                peak_bin = k;
            } else if p > second_pwr {
                second_pwr = p;
            }
        }
        assert_eq!(peak_bin, 7);
        assert!(
            peak_pwr > second_pwr.saturating_mul(100_000),
            "peak={peak_pwr} second={second_pwr} exp={exp}"
        );
    }

    #[test]
    fn fft_ifft_roundtrip_high_sqnr_for_64qam_and_css256() {
        let mut x64 = [Complex32::ZERO; 64];
        let mut state = 0x1234_5678u32;
        for slot in &mut x64 {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let re = ((state >> 22) as i32) - 512;
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let im = ((state >> 22) as i32) - 512;
            *slot = Complex32::new(re, im);
        }
        let orig64 = x64;
        let exp = fft_bfp(&mut x64);
        ifft_bfp(&mut x64, exp);
        let mut sig = 0u64;
        let mut err = 0u64;
        for (a, b) in orig64.iter().zip(x64.iter()) {
            sig += a.mag_sq();
            let d = Complex32::new(a.re - b.re, a.im - b.im);
            err += d.mag_sq();
        }
        assert!(
            sig > err.saturating_mul(30_000),
            "64-pt sig={sig} err={err}"
        );

        let mut x256 = [Complex32::ZERO; 256];
        for slot in &mut x256 {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let re = ((state >> 22) as i32) - 512;
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let im = ((state >> 22) as i32) - 512;
            *slot = Complex32::new(re, im);
        }
        let orig256 = x256;
        let exp256 = fft_bfp(&mut x256);
        ifft_bfp(&mut x256, exp256);
        let mut sig256 = 0u64;
        let mut err256 = 0u64;
        for (a, b) in orig256.iter().zip(x256.iter()) {
            sig256 += a.mag_sq();
            let d = Complex32::new(a.re - b.re, a.im - b.im);
            err256 += d.mag_sq();
        }
        assert!(
            sig256 > err256.saturating_mul(30_000),
            "256-pt sig={sig256} err={err256}"
        );
    }

    #[test]
    fn power_to_db_q4_tracks_exact_doublings_and_decades() {
        let p1 = power_to_db_q4(1_000, 0);
        let p2 = power_to_db_q4(2_000, 0);
        let p10 = power_to_db_q4(10_000, 0);
        assert!((p2 - p1 - 48).abs() <= 4, "3 dB step: p1={p1} p2={p2}");
        assert!((p10 - p1 - 160).abs() <= 6, "10 dB step: p1={p1} p10={p10}");
        // BFP shift of +1 doubles amplitude -> 4x power -> +6.02 dB (~96 Q4).
        let p_bfp = power_to_db_q4(1_000, 1);
        assert!(
            (p_bfp - p1 - 96).abs() <= 4,
            "bfp +6 dB: p1={p1} p_bfp={p_bfp}"
        );
    }

    #[test]
    fn fft_512_and_1024_roundtrip_high_sqnr_for_css_sf9_sf10() {
        for n in [512usize, 1024usize] {
            let mut orig = [Complex32::ZERO; 1024];
            let mut rng = 0x1337_5120u32 ^ (n as u32);
            for slot in &mut orig[..n] {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let re = (((rng >> 20) as i32) & 0xFFF) - 2048;
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let im = (((rng >> 20) as i32) & 0xFFF) - 2048;
                *slot = Complex32::new(re, im);
            }
            let mut work = orig;
            let exp = fft_bfp(&mut work[..n]);
            ifft_bfp(&mut work[..n], exp);

            let mut sig = 0u64;
            let mut err = 0u64;
            for (a, b) in orig[..n].iter().zip(work[..n].iter()) {
                sig += a.mag_sq();
                err += Complex32::new(a.re - b.re, a.im - b.im).mag_sq();
            }
            // Expect > 55 dB SQNR (sig / err > 300,000) for N = 512 and N = 1024.
            assert!(
                sig > err.saturating_mul(300_000),
                "N={n} SQNR too low: sig={sig} err={err}"
            );
        }
    }
}
