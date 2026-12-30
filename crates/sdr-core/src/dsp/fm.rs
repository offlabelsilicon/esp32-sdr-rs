//! Fixed-point FM demodulators and adaptive slicer thresholding.
//!
//! In a baseband I/Q receiver, an FM or FSK signal encodes data in the
//! instantaneous frequency offset `df/dt`, which is proportional to the phase
//! rotation between consecutive complex samples `z[n] * conj(z[n - 1])`:
//! - Real part (dot product): `re = I[n]*I[n-1] + Q[n]*Q[n-1] = |z|^2 cos(dphi)`
//! - Imaginary part (cross product): `im = Q[n]*I[n-1] - I[n]*Q[n-1] = |z|^2 sin(dphi)`
//!
//! [`fm_discrim_q12`] computes an integer `atan2(im, re)` approximation for
//! general FM/GFSK signals. [`fm_demod_quad_iq10`] skips the division entirely
//! by using `im = |z|^2 sin(dphi)` directly—valid for constant-envelope 2-FSK
//! and MSK where amplitude stays flat across a burst.

use crate::Sample;

/// Fast integer four-quadrant phase-step discriminator returning an angle in
/// `[-4096, 4096]` (representing `[-pi, pi]` in Q12).
///
/// Uses the classic diamond-angle approximation `(im * 2048) / (|re| + |im|)`
/// (maximum error ~4 deg, strictly monotonic across all quadrants for FSK
/// slicing). Avoids `leading_zeros()` (which expands to a long software routine
/// on Xtensa targets without `nsau` codegen) and stays strictly in 32-bit math.
#[must_use]
#[inline]
pub fn fm_discrim_q12(mut im: i32, mut re: i32) -> i16 {
    let mag = re.unsigned_abs() | im.unsigned_abs();
    if mag == 0 {
        return 0;
    }
    // Keep |im| * 2048 and |re| + |im| inside signed 32-bit range using at most
    // one branch+shift instead of a variable `leading_zeros()` count.
    if mag >= (1 << 20) {
        let sh = if mag >= (1 << 26) { 12 } else { 8 };
        re >>= sh;
        im >>= sh;
    }
    let den = (re.abs() + im.abs()).max(1);
    let ratio = (im * 2048) / den;
    let q = if re >= 0 {
        ratio
    } else if im >= 0 {
        4096 - ratio
    } else {
        -4096 - ratio
    };
    q.clamp(-4096, 4096) as i16
}

/// DC-removed boxcar decimation followed by a Q12 FM discriminator over [`Sample`] slices.
///
/// Boxcar decimation sums `decim` adjacent I/Q samples (a simple moving-average
/// low-pass filter that suppresses out-of-band noise before nonlinear FM
/// discrimination). Writes up to `fm_out.len()` values and returns the count.
pub fn fm_demod_boxcar_samples(samples: &[Sample], decim: usize, fm_out: &mut [i16]) -> usize {
    if decim == 0 {
        return 0;
    }
    let max_in = fm_out.len().saturating_add(1).saturating_mul(decim);
    let n = samples.len().min(max_in);
    let nf = n / decim;
    if nf < 64 {
        return 0;
    }
    let mut sum_i = 0i64;
    let mut sum_q = 0i64;
    for s in samples[..n].iter().step_by(decim) {
        sum_i += i64::from(s.re);
        sum_q += i64::from(s.im);
    }
    let mi = (sum_i / (nf as i64)) as i32;
    let mq = (sum_q / (nf as i64)) as i32;

    let mut prev_i = 0i32;
    let mut prev_q = 0i32;
    let mut fm_n = 0usize;
    for (k, chunk) in samples[..nf * decim].chunks_exact(decim).enumerate() {
        let mut bi = 0i32;
        let mut bq = 0i32;
        for s in chunk {
            bi += i32::from(s.re) - mi;
            bq += i32::from(s.im) - mq;
        }
        if k > 0 {
            let re = bi * prev_i + bq * prev_q;
            let im = bq * prev_i - bi * prev_q;
            fm_out[fm_n] = fm_discrim_q12(im, re);
            fm_n += 1;
        }
        prev_i = bi;
        prev_q = bq;
    }
    fm_n
}

/// Estimates per-burst DC offset and an auto-gain right-shift `sh` so that the
/// squared cross-product `bq * prev_i - bi * prev_q` scales cleanly into
/// `[-4096, 4096]` without saturating on strong signals or vanishing on weak ones.
fn estimate_dc_and_shift(words: &[u32], decim: usize) -> (i32, i32, u32) {
    let n = words.len();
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
        let a = re.abs().max(im.abs());
        if a > peak_abs {
            peak_abs = a;
        }
        idx += step;
        cnt += 1;
    }
    let mi = if cnt == 64 {
        sum_i >> 6
    } else {
        sum_i / (cnt.max(1) as i32)
    };
    let mq = if cnt == 64 {
        sum_q >> 6
    } else {
        sum_q / (cnt.max(1) as i32)
    };
    let ac_peak = (peak_abs + mi.abs().max(mq.abs())).max(4);
    let box_peak = (decim as u32).saturating_mul(ac_peak as u32);
    let cross_peak = box_peak.saturating_mul(box_peak);
    let mut sh = 0u32;
    while sh < 20 && (cross_peak >> sh) > 3_072 {
        sh += 1;
    }
    (mi * (decim as i32), mq * (decim as i32), sh)
}

/// Division-free quadrature cross-product FM demodulator (`bq * prev_i - bi * prev_q`)
/// over packed Espressif 10-bit `u32` words with 1-pass per-burst auto-gain scaling.
///
/// For constant-envelope 2-FSK/MSK/GFSK waveforms (`ESB`, `CC2510`, `BLE`), the
/// cross product equals `|z|^2 * sin(dphi)`, preserving the sign and relative
/// magnitude of frequency deviation while avoiding integer division in the
/// inner sample loop.
#[inline(never)]
pub fn fm_demod_quad_iq10(words: &[u32], decim: usize, fm_out: &mut [i16]) -> usize {
    if decim == 0 {
        return 0;
    }
    let max_in = fm_out.len().saturating_add(1).saturating_mul(decim);
    let n = words.len().min(max_in);
    let nf = n / decim;
    if nf < 64 {
        return 0;
    }

    let (dc_re, dc_im, sh) = estimate_dc_and_shift(&words[..n], decim);

    let mut fm_n = 0usize;
    if decim == 1 {
        // Fast path for 4 Mbps MSK (16 MS/s raw, 4 samples/symbol).
        let a0 = Sample::from_esp_iq10(words[0]);
        let mut prev_i = i32::from(a0.re) - dc_re;
        let mut prev_q = i32::from(a0.im) - dc_im;
        for (&w, dst) in words[1..nf].iter().zip(fm_out.iter_mut()) {
            let s = Sample::from_esp_iq10(w);
            let bi = i32::from(s.re) - dc_re;
            let bq = i32::from(s.im) - dc_im;
            let cross = bq * prev_i - bi * prev_q;
            *dst = (cross >> sh).clamp(-4096, 4096) as i16;
            prev_i = bi;
            prev_q = bq;
            fm_n += 1;
        }
    } else if decim == 2 {
        // Fast path for 2 Mbps MSK/GFSK (16 -> 8 MS/s, 4 samples/symbol).
        let a0 = Sample::from_esp_iq10(words[0]);
        let a1 = Sample::from_esp_iq10(words[1]);
        let mut prev_i = i32::from(a0.re) + i32::from(a1.re) - dc_re;
        let mut prev_q = i32::from(a0.im) + i32::from(a1.im) - dc_im;
        for (chunk, dst) in words[2..nf * 2]
            .as_chunks::<2>()
            .0
            .iter()
            .zip(fm_out.iter_mut())
        {
            let s0 = Sample::from_esp_iq10(chunk[0]);
            let s1 = Sample::from_esp_iq10(chunk[1]);
            let bi = i32::from(s0.re) + i32::from(s1.re) - dc_re;
            let bq = i32::from(s0.im) + i32::from(s1.im) - dc_im;
            let cross = bq * prev_i - bi * prev_q;
            *dst = (cross >> sh).clamp(-4096, 4096) as i16;
            prev_i = bi;
            prev_q = bq;
            fm_n += 1;
        }
    } else if decim == 4 {
        // Fast path for 1 Mbps GFSK/MSK (16 -> 4 MS/s, 4 samples/symbol).
        let mut prev_i = 0i32;
        let mut prev_q = 0i32;
        for (k, chunk) in words[..nf * 4].as_chunks::<4>().0.iter().enumerate() {
            let s0 = Sample::from_esp_iq10(chunk[0]);
            let s1 = Sample::from_esp_iq10(chunk[1]);
            let s2 = Sample::from_esp_iq10(chunk[2]);
            let s3 = Sample::from_esp_iq10(chunk[3]);
            let bi =
                i32::from(s0.re) + i32::from(s1.re) + i32::from(s2.re) + i32::from(s3.re) - dc_re;
            let bq =
                i32::from(s0.im) + i32::from(s1.im) + i32::from(s2.im) + i32::from(s3.im) - dc_im;
            if k > 0 {
                let cross = bq * prev_i - bi * prev_q;
                fm_out[fm_n] = (cross >> sh).clamp(-4096, 4096) as i16;
                fm_n += 1;
            }
            prev_i = bi;
            prev_q = bq;
        }
    } else {
        let mut prev_i = 0i32;
        let mut prev_q = 0i32;
        for (k, chunk) in words[..nf * decim].chunks_exact(decim).enumerate() {
            let mut bi = -dc_re;
            let mut bq = -dc_im;
            for &w in chunk {
                let s = Sample::from_esp_iq10(w);
                bi += i32::from(s.re);
                bq += i32::from(s.im);
            }
            if k > 0 {
                let cross = bq * prev_i - bi * prev_q;
                fm_out[fm_n] = (cross >> sh).clamp(-4096, 4096) as i16;
                fm_n += 1;
            }
            prev_i = bi;
            prev_q = bq;
        }
    }
    fm_n
}

/// Estimates the `(p5 + p95) / 2` midpoint of a Q12 FM slice in `O(N)` using a
/// 64-bin stack histogram (strided for large slices).
///
/// Carrier frequency offset (CFO) shifts all FM discriminator samples up or down
/// by a constant bias. Using the 5th and 95th percentiles instead of the mean
/// tracks that DC bias reliably even for unbalanced payloads (such as runs of
/// all-zero bytes) while ignoring isolated noise spikes.
#[must_use]
pub fn threshold_p5_p95_q12(fm: &[i16]) -> i16 {
    const BINS: usize = 64;
    if fm.is_empty() {
        return 0;
    }
    let stride = (fm.len() >> 8).max(1);
    let mut hist = [0u16; BINS];
    let mut total = 0usize;
    for &v in fm.iter().step_by(stride) {
        let bin = ((i32::from(v) + 4096) >> 7).clamp(0, (BINS as i32) - 1) as usize;
        hist[bin] = hist[bin].saturating_add(1);
        total += 1;
    }
    let lo_tgt = total / 20;
    let hi_tgt = total - lo_tgt;
    let mut acc = 0usize;
    let mut lo_bin = 0i32;
    let mut hi_bin = (BINS as i32) - 1;
    let mut got_lo = false;
    for (b, &cnt) in hist.iter().enumerate() {
        acc += usize::from(cnt);
        if !got_lo && acc >= lo_tgt {
            lo_bin = b as i32;
            got_lo = true;
        }
        if acc >= hi_tgt {
            hi_bin = b as i32;
            break;
        }
    }
    let lo_q = lo_bin * 128 - 4096 + 64;
    let hi_q = hi_bin * 128 - 4096 + 64;
    i32::midpoint(lo_q, hi_q) as i16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fm_discrim_quadrants() {
        assert_eq!(fm_discrim_q12(0, 1000), 0);
        assert_eq!(fm_discrim_q12(1000, 1000), 1024);
        assert_eq!(fm_discrim_q12(-1000, 1000), -1024);
        assert_eq!(fm_discrim_q12(1000, 0), 2048);
        assert_eq!(fm_discrim_q12(-1000, 0), -2048);
    }
}
