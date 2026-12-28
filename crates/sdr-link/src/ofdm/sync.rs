//! OFDM packet detection, Schmidl-Cox STF coarse CFO sync, and LTF fine timing.

use sdr_core::{Complex32, Sample};

use super::{OFDM_SYM, PREAMBLE_SYMS};

/// Zero-copy `2x` boxcar decimation reading `8.0 MS/s` sample `k` directly from a
/// `16.0 MS/s` packed `iq10` burst slice with DC offset `(dc_i, dc_q)` removed.
#[inline]
pub(crate) fn rx8_sample(words: &[u32], k: usize, dc_i: i32, dc_q: i32) -> Complex32 {
    let s0 = Sample::from_esp_iq10(words[k << 1]);
    let s1 = Sample::from_esp_iq10(words[(k << 1) + 1]);
    Complex32::new(
        i32::from(s0.re) + i32::from(s1.re) - dc_i,
        i32::from(s0.im) + i32::from(s1.im) - dc_q,
    )
}

/// Estimates DC offset in `2x`-summed `8.0 MS/s` units over up to `128` interior samples.
pub(crate) fn estimate_dc_2x(words: &[u32]) -> (i32, i32) {
    let n8 = words.len() / 2;
    if n8 < 128 {
        return (0, 0);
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
    (sum_i / cnt.max(1), sum_q / cnt.max(1))
}

/// Fast orthogonal preamble classifier checking for the `32`-sample periodic,
/// non-constant-envelope OFDM STF plateau at the front of a `16 MS/s` burst.
///
/// Rejects constant-envelope `1M/2M/4M` MSK preambles (`peak/avg < 1.7x`) via an
/// interior PAPR pre-check, then confirms `32`-sample periodicity
/// (`|P_32|^2 > 0.45 R^2`) and low `16`-sample periodicity (`|P_16|^2 < 0.35 R^2`).
#[must_use]
pub fn is_ofdm_burst_iq10(words: &[u32]) -> bool {
    let n8 = words.len() / 2;
    if n8 < PREAMBLE_SYMS * OFDM_SYM {
        return false;
    }
    let (dc_i, dc_q) = estimate_dc_2x(words);

    let papr_lo = (n8 / 8).min(n8 - 64);
    let papr_step = ((n8 - papr_lo * 2) / 64).max(1);
    let mut sum_p = 0u32;
    let mut max_p = 0u32;
    let mut cnt_p = 0u32;
    let mut papr_idx = papr_lo;
    while cnt_p < 64 && papr_idx < n8 {
        let samp = rx8_sample(words, papr_idx, dc_i, dc_q);
        let pwr = (samp.re * samp.re + samp.im * samp.im) as u32;
        sum_p = sum_p.saturating_add(pwr);
        if pwr > max_p {
            max_p = pwr;
        }
        cnt_p += 1;
        papr_idx += papr_step;
    }
    let avg_p = sum_p / cnt_p.max(1);
    if u64::from(max_p) * 10 < u64::from(avg_p) * 17 {
        return false;
    }

    let max_d = (n8 - 64).min(240);
    let mut d = 0usize;
    while d < max_d {
        let mut p32_re = 0i32;
        let mut p32_im = 0i32;
        let mut p16_re = 0i32;
        let mut p16_im = 0i32;
        let mut r_pwr = 0u32;
        let mut peak_pwr = 0u32;
        let mut m = 0usize;
        while m < 32 {
            let a = rx8_sample(words, d + m, dc_i, dc_q);
            let b16 = rx8_sample(words, d + m + 16, dc_i, dc_q);
            let b32 = rx8_sample(words, d + m + 32, dc_i, dc_q);
            p32_re += a.re * b32.re + a.im * b32.im;
            p32_im += a.re * b32.im - a.im * b32.re;
            p16_re += a.re * b16.re + a.im * b16.im;
            p16_im += a.re * b16.im - a.im * b16.re;
            let p = (b32.re * b32.re + b32.im * b32.im) as u32;
            r_pwr = r_pwr.saturating_add(p);
            if p > peak_pwr {
                peak_pwr = p;
            }
            m += 2;
        }
        if r_pwr > 16_384 {
            let p32_r = i64::from(p32_re >> 3);
            let p32_i = i64::from(p32_im >> 3);
            let p16_r = i64::from(p16_re >> 3);
            let p16_i = i64::from(p16_im >> 3);
            let p32_sq = (p32_r * p32_r + p32_i * p32_i) as u64;
            let p16_sq = (p16_r * p16_r + p16_i * p16_i) as u64;
            let rp64 = u64::from(r_pwr >> 3);
            let r_sq = rp64 * rp64;
            let avg_pwr = r_pwr / 16;
            if p32_sq * 20 > r_sq * 9 && p16_sq * 20 < r_sq * 7 && peak_pwr * 10 > avg_pwr * 18 {
                return true;
            }
        }
        d += 8;
    }
    false
}
