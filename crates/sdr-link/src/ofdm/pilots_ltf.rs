//! OFDM subcarrier map, comb pilots, and STF / LTF training sequences.

use sdr_core::{Complex32, SIN256_Q15};

use super::qam::Q12;
use super::{OFDM_DATA_CARRIERS, OFDM_N};

/// Comb pilot FFT bin indices `(k & 63)` for `k in {-21, -7, +7, +21}`.
pub(crate) const PILOT_BINS: [usize; 4] = [43, 57, 7, 21];

/// Comb pilot BPSK polarities `{+1, +1, +1, -1}`.
pub(crate) const PILOT_SIGNS: [i32; 4] = [1, 1, 1, -1];

/// Compile-time table of the 48 active data subcarriers `(signed_k, fft_bin)`.
const fn build_data_carriers() -> [(i8, usize); OFDM_DATA_CARRIERS] {
    let mut out = [(0i8, 0usize); OFDM_DATA_CARRIERS];
    let mut idx = 0usize;
    let mut k = -26i8;
    while k <= 26 {
        if k != 0 && k != -21 && k != -7 && k != 7 && k != 21 {
            out[idx] = (k, (k as i32).rem_euclid(64) as usize);
            idx += 1;
        }
        k += 1;
    }
    out
}

pub(crate) const DATA_CARRIERS: [(i8, usize); OFDM_DATA_CARRIERS] = build_data_carriers();

/// Deterministic BPSK sign (`+1` or `-1`) for LTF subcarrier `k in [-26..=26]`.
#[inline]
pub(crate) const fn ltf_sign(k: i8) -> i32 {
    const LTF_POS: u32 = 0b00_1100_1011_1110_0110_1011_0010;
    const LTF_NEG: u32 = 0b01_0011_0100_1111_0010_1101_0110;
    let bit = if k > 0 {
        (LTF_POS >> ((k - 1) as u32)) & 1
    } else if k < 0 {
        (LTF_NEG >> (((-k) - 1) as u32)) & 1
    } else {
        0
    };
    if bit != 0 { 1 } else { -1 }
}

/// Deterministic BPSK sign (`+1` or `-1`) for even STF subcarriers (`k % 2 == 0`, `k != 0`).
#[inline]
const fn stf_sign(k: i8) -> i32 {
    const STF_MASK: u32 = 0b01_1010_0111_0010_1100_1001_1010;
    let idx = if k < 0 {
        i8::midpoint(k, 26) as u32
    } else {
        (13 + (k / 2) - 1) as u32
    };
    if ((STF_MASK >> idx) & 1) != 0 { 1 } else { -1 }
}

/// Populates the 64-bin STF frequency vector (even active subcarriers, `±5793 = sqrt(2) * Q12`
/// so STF matches LTF/data RMS power while repeating every 32 samples in time).
pub(crate) fn fill_stf_freq(buf: &mut [Complex32; OFDM_N]) {
    const STF_AMP: i32 = 5_793;
    buf.fill(Complex32::ZERO);
    let mut k = -26i8;
    while k <= 26 {
        if k != 0 && (k & 1) == 0 {
            let bin = i32::from(k).rem_euclid(64) as usize;
            buf[bin] = Complex32::new(stf_sign(k) * STF_AMP, 0);
        }
        k += 1;
    }
}

/// Populates the 64-bin LTF frequency vector (all 52 active subcarriers, `±4096`).
pub(crate) fn fill_ltf_freq(buf: &mut [Complex32; OFDM_N]) {
    buf.fill(Complex32::ZERO);
    let mut k = -26i8;
    while k <= 26 {
        if k != 0 {
            let bin = i32::from(k).rem_euclid(64) as usize;
            buf[bin] = Complex32::new(ltf_sign(k) * Q12, 0);
        }
        k += 1;
    }
}

/// Compile-time 64-sample `8 MS/s` time-domain LTF template scaled to `[-256, +256]`
/// for integer fine-timing cross-correlation without running a per-burst IFFT.
const fn build_ltf_time_ref() -> [(i16, i16); OFDM_N] {
    let mut raw_re = [0i32; OFDM_N];
    let mut raw_im = [0i32; OFDM_N];
    let mut n = 0usize;
    let mut peak = 1i32;
    while n < OFDM_N {
        let mut re = 0i32;
        let mut im = 0i32;
        let mut k = -26i8;
        while k <= 26 {
            if k != 0 {
                let sgn = ltf_sign(k);
                let bin = (k as i32).rem_euclid(64) as usize;
                let ph = ((bin * n) << 2) & 255;
                let c = SIN256_Q15[(ph + 64) & 255] as i32;
                let s = SIN256_Q15[ph] as i32;
                re += sgn * c;
                im += sgn * s;
            }
            k += 1;
        }
        raw_re[n] = re;
        raw_im[n] = im;
        let ar = if re < 0 { -re } else { re };
        let ai = if im < 0 { -im } else { im };
        if ar > peak {
            peak = ar;
        }
        if ai > peak {
            peak = ai;
        }
        n += 1;
    }
    let mut out = [(0i16, 0i16); OFDM_N];
    let mut i = 0usize;
    while i < OFDM_N {
        out[i] = (
            ((raw_re[i] * 256) / peak) as i16,
            ((raw_im[i] * 256) / peak) as i16,
        );
        i += 1;
    }
    out
}

pub(crate) const LTF_TIME_REF: [(i16, i16); OFDM_N] = build_ltf_time_ref();
