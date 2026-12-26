//! Shared Chirp Spread Spectrum (CSS) primitives used by both [`crate::css`]
//! (`SF7/SF8`) and [`crate::css_deep`] (`SF8/SF9/SF10 + K=7 R1/2` soft Viterbi).
//!
//! ## How Chirp Spread Spectrum Works
//! A base up-chirp sweeps frequency linearly from `-BW/2` to `+BW/2` over `M`
//! chips (`1 MHz` bandwidth => `1 chip = 1 us`). A data symbol `s in 0..M`
//! cyclically shifts that chirp by `s` chips. Multiplying a received symbol by
//! a conjugate down-chirp ("de-chirping") collapses the linear sweep into a
//! single constant-frequency tone at FFT bin `s`, concentrating all `M` chips
//! of signal energy into one bin (`10 * log10(M)` dB of processing gain) so
//! frames decode cleanly well below the thermal noise floor.

pub mod decimator;
pub mod tx;

use sdr_core::{Complex32, SIN256_Q15};

/// Number of preamble up-chirps (`sym = 0`) transmitted at the start of every CSS frame.
pub const PREAMBLE_SYMS: usize = 12;

/// TX DAC oversampling ratio for `1.0 MHz` CSS bandwidth at `40.0 MS/s` DAC.
pub const TX_OSR: usize = 40;

/// Receiver FFT pacing policy for CSS modems, trading acquisition latency against
/// per-callback CPU load so each target can match its core count, clock speed,
/// and RX DMA ring depth without changing the on-air waveform.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CssRxPacing {
    /// Preamble search stride in `SF7` symbols (`1` = every symbol; `3` = every 3 symbols).
    pub preamble_stride_sf7: usize,
    /// Preamble search stride in `SF8+` symbols (`1` = every symbol; `4` = every 4 symbols).
    pub preamble_stride_sf8: usize,
    /// SFD search/tracking stride in symbols (`1` = every symbol; `2` = every 2 symbols).
    pub sfd_stride_syms: usize,
    /// Spacing in symbols between CFO measurement and each header symbol FFT (`1` = immediate).
    pub header_pace_syms: usize,
}

impl CssRxPacing {
    /// Full-rate symbol-by-symbol pacing for fast MCUs, dual-core pipelines, or host SDRs.
    pub const FULL_RATE: Self = Self {
        preamble_stride_sf7: 1,
        preamble_stride_sf8: 1,
        sfd_stride_syms: 1,
        header_pace_syms: 1,
    };

    /// CPU-bounded pacing for constrained single-core MCUs sharing a ~1 ms RX DMA ring
    /// (keeps peak active-RX FFT duty below ~50% with zero ring overruns).
    pub const CONSTRAINED_SINGLE_CORE: Self = Self {
        preamble_stride_sf7: 3,
        preamble_stride_sf8: 4,
        sfd_stride_syms: 2,
        header_pace_syms: 3,
    };
}

/// Binary-to-Gray code (`v ^ (v >> 1)`): adjacent CSS bins differ by only 1 bit,
/// minimizing bit errors when a fractional timing/CFO slip shifts a peak by ±1 bin.
#[inline]
pub const fn gray_encode16(v: u16) -> u16 {
    v ^ (v >> 1)
}

/// Inverse Gray code (up to 16-bit symbols).
#[inline]
pub const fn gray_decode16(mut g: u16) -> u16 {
    g ^= g >> 8;
    g ^= g >> 4;
    g ^= g >> 2;
    g ^= g >> 1;
    g
}

/// Wraps `v` into the symmetric signed interval `[-m/2, m/2)`.
#[inline]
pub const fn signed_mod(v: i32, m: i32) -> i32 {
    let r = v.rem_euclid(m);
    if r >= (m >> 1) { r - m } else { r }
}

/// Evaluates `SIN256_Q15` at `10-bit` phase `p1024` (`0..1024` = 1 full turn)
/// via linear interpolation, returning `(cos_q15, sin_q15)`.
#[inline]
pub const fn sin_cos_q15_1024(p1024: i32) -> (i32, i32) {
    let p = (p1024 & 1023) as usize;
    let idx = p >> 2;
    let frac = (p & 3) as i32;
    let s0 = SIN256_Q15[idx] as i32;
    let s1 = SIN256_Q15[(idx + 1) & 255] as i32;
    let im = (s0 * (4 - frac) + s1 * frac + 2) >> 2;
    let cidx = (idx + 64) & 255;
    let c0 = SIN256_Q15[cidx] as i32;
    let c1 = SIN256_Q15[(cidx + 1) & 255] as i32;
    let re = (c0 * (4 - frac) + c1 * frac + 2) >> 2;
    (re, im)
}

/// Estimates sub-bin peak offset in `Q8` (`-128..=+128` = `±0.5` bins) using
/// Jacobsen's complex 3-bin rectangular-window estimator:
/// `Re((X[k-1] - X[k+1]) / (2*X[k] - X[k-1] - X[k+1]))`.
///
/// Unlike magnitude-only `c / (b + c)` heuristics, this is exact (`< 0.001` bin),
/// continuous through `delta = 0`, cancels symmetric sidelobes/noise, and requires
/// no square roots.
#[inline]
pub fn parabolic_offset_q8(buf: &[Complex32], pk: usize) -> i32 {
    let m = buf.len();
    let xm = buf[(pk + m - 1) & (m - 1)];
    let x0 = buf[pk];
    let xp = buf[(pk + 1) & (m - 1)];

    let mut nr = i64::from(xm.re) - i64::from(xp.re);
    let mut ni = i64::from(xm.im) - i64::from(xp.im);
    let mut dr = 2 * i64::from(x0.re) - i64::from(xm.re) - i64::from(xp.re);
    let mut di = 2 * i64::from(x0.im) - i64::from(xm.im) - i64::from(xp.im);

    // Keep magnitudes within 24 bits so `((nr*dr + ni*di) << 8)` never overflows `i64`.
    let max_abs = nr
        .unsigned_abs()
        .max(ni.unsigned_abs())
        .max(dr.unsigned_abs())
        .max(di.unsigned_abs());
    let bits = 64 - max_abs.leading_zeros();
    if bits > 24 {
        let sh = bits - 24;
        nr >>= sh;
        ni >>= sh;
        dr >>= sh;
        di >>= sh;
    }

    let den = dr * dr + di * di;
    if den <= 0 {
        return 0;
    }
    let num = nr * dr + ni * di;
    ((num << 8) / den).clamp(-128, 128) as i32
}
