//! OFDM packet detection, Schmidl-Cox STF coarse CFO sync, and LTF fine timing.

use sdr_core::{Complex32, Sample};

use super::math::{atan2_u32, sincos_q15};
use super::pilots_ltf::LTF_TIME_REF;
use super::{NUM_LTF, OFDM_N, OFDM_SYM, PREAMBLE_SYMS};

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

/// Decimated (16-tap) Schmidl-Cox 32-sample autocorrelation `(P_re, P_im, R_pwr)`
/// at `8 MS/s` offset `d`. Because STF populates only even subcarriers, its time
/// waveform repeats every 32 samples, so `arg(P) / 32` yields coarse CFO directly.
#[inline]
fn schmidl_cox_at(words: &[u32], d: usize, dc_i: i32, dc_q: i32) -> (i32, i32, u32) {
    let mut p_re = 0i32;
    let mut p_im = 0i32;
    let mut r_pwr = 0u32;
    let mut m = 0usize;
    while m < 32 {
        let a = rx8_sample(words, d + m, dc_i, dc_q);
        let b = rx8_sample(words, d + m + 32, dc_i, dc_q);
        p_re += a.re * b.re + a.im * b.im;
        p_im += a.re * b.im - a.im * b.re;
        r_pwr = r_pwr.saturating_add((b.re * b.re + b.im * b.im) as u32);
        m += 2;
    }
    (p_re, p_im, r_pwr)
}

/// Searches the burst prefix for the 32-sample periodic STF plateau, returning
/// `Some((best_d, cfo_coarse_step))` when correlation exceeds `0.35`.
pub(crate) fn find_stf_plateau(words: &[u32], dc_i: i32, dc_q: i32) -> Option<(usize, i32)> {
    let n8 = words.len() / 2;
    let stf_search_end = (n8 - 64).min(240);
    let mut best_d = 0usize;
    let mut best_num = 0u32;
    let mut best_den = 1u32;
    let mut best_p = (0i32, 0i32);
    let mut d = 0usize;
    while d < stf_search_end {
        let (pr, pi, rp) = schmidl_cox_at(words, d, dc_i, dc_q);
        if rp > 16_384 {
            let re32 = pr >> 10;
            let im32 = pi >> 10;
            let num = (re32 * re32 + im32 * im32) as u32;
            let e32 = rp >> 10;
            let den = e32.saturating_mul(e32).max(1);
            if u64::from(num) * u64::from(best_den) > u64::from(best_num) * u64::from(den) {
                best_num = num;
                best_den = den;
                best_d = d;
                best_p = (pr, pi);
            }
        }
        d += 16;
    }
    if u64::from(best_num) * 20 < u64::from(best_den) * 7 {
        return None;
    }
    let cfo_coarse = atan2_u32(i64::from(best_p.1), i64::from(best_p.0)) / 32;
    Some((best_d, cfo_coarse))
}

/// Cross-correlates a targeted 104-sample window after `best_d` against [`LTF_TIME_REF`]
/// to locate an exact 80-sample LTF boundary, then steps back to identify LTF-0 first.
pub(crate) fn find_ltf_peak(
    words: &[u32],
    dc_i: i32,
    dc_q: i32,
    best_d: usize,
    cfo_coarse: i32,
) -> Option<(usize, usize)> {
    let n8 = words.len() / 2;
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
        let s = rx8_sample(words, ltf_lo + idx, dc_i, dc_q);
        let (c, sn) = sincos_q15(ph);
        let dr = ((s.re * c + s.im * sn + 16_384) >> 15) as i16;
        let di = ((s.im * c - s.re * sn + 16_384) >> 15) as i16;
        *slot = (dr, di);
        ph = ph.wrapping_add(step_u);
    }

    let eval_ltf_corr = |rel: usize, tap_step: usize| -> u32 {
        let mut cr = 0i32;
        let mut ci = 0i32;
        let mut n = 0usize;
        while n < OFDM_N {
            let samp = derot[rel + n];
            let rf = LTF_TIME_REF[n];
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
            let s = rx8_sample(words, pos + n, dc_i, dc_q);
            let (c, sn) = sincos_q15(ph_c);
            let x_re = (s.re * c + s.im * sn + 16_384) >> 15;
            let x_im = (s.im * c - s.re * sn + 16_384) >> 15;
            let rf = LTF_TIME_REF[n];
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
    Some((peak_pos, best_ltf_idx))
}
