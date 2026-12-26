//! Q12 unit-average-power QAM constellation mappers and Max-Log-MAP soft LLR demappers.
//!
//! All three constellations (`QPSK`, `16-QAM`, `64-QAM`) are normalized to unit
//! average symbol power in Q12 (`1.0 = 4096`) so pilot-based channel equalization
//! works identically regardless of modulation order.

/// Q12 unity (`1.0 = 4096`).
pub(crate) const Q12: i32 = 4_096;

/// Q12 QPSK coordinate (`round(4096 / sqrt(2)) = 2896`).
pub(crate) const QPSK_A: i32 = 2_896;

/// Q12 16-QAM grid step (`round(4096 / sqrt(10)) = 1295`; levels `±1S, ±3S`).
const QAM16_S: i32 = 1_295;

/// Q12 64-QAM grid step (`round(4096 / sqrt(42)) = 632`; levels `±1S, ±3S, ±5S, ±7S`).
const QAM64_S: i32 = 632;

/// Maps 2 Gray-coded bits `(b_sign, b_mag)` to a Q12 4-PAM level (`±1S, ±3S`).
#[inline]
pub(crate) const fn map_pam4(b0: u8, b1: u8) -> i32 {
    match ((b0 & 1) << 1) | (b1 & 1) {
        0b00 => -3 * QAM16_S,
        0b01 => -QAM16_S,
        0b11 => QAM16_S,
        _ => 3 * QAM16_S,
    }
}

/// Maps 3 Gray-coded bits `(b0, b1, b2)` to a Q12 8-PAM level (`±1S, ±3S, ±5S, ±7S`).
#[inline]
pub(crate) const fn map_pam8(b0: u8, b1: u8, b2: u8) -> i32 {
    match ((b0 & 1) << 2) | ((b1 & 1) << 1) | (b2 & 1) {
        0b000 => -7 * QAM64_S,
        0b001 => -5 * QAM64_S,
        0b011 => -3 * QAM64_S,
        0b010 => -QAM64_S,
        0b110 => QAM64_S,
        0b111 => 3 * QAM64_S,
        0b101 => 5 * QAM64_S,
        _ => 7 * QAM64_S,
    }
}

/// Piecewise-linear Max-Log-MAP raw LLRs for 4-PAM (positive = bit `1`, negative = bit `0`),
/// returning `(llr_b0, llr_b1, nearest_ideal_level)`.
#[inline]
pub(crate) fn demap_pam4(x: i32) -> (i32, i32, i32) {
    let ax = x.abs();
    let llr0 = if ax <= 2 * QAM16_S {
        x
    } else if x > 0 {
        2 * (x - QAM16_S)
    } else {
        2 * (x + QAM16_S)
    };
    let llr1 = 2 * QAM16_S - ax;
    let ideal = if x < -2 * QAM16_S {
        -3 * QAM16_S
    } else if x < 0 {
        -QAM16_S
    } else if x < 2 * QAM16_S {
        QAM16_S
    } else {
        3 * QAM16_S
    };
    (llr0, llr1, ideal)
}

/// Piecewise-linear Max-Log-MAP raw LLRs for 8-PAM (positive = bit `1`, negative = bit `0`),
/// returning `(llr_b0, llr_b1, llr_b2, nearest_ideal_level)`.
#[inline]
pub(crate) fn demap_pam8(x: i32) -> (i32, i32, i32, i32) {
    let ax = x.abs();
    let sgn = if x >= 0 { 1 } else { -1 };
    let llr0 = if ax <= 2 * QAM64_S {
        x
    } else if ax <= 4 * QAM64_S {
        sgn * (2 * ax - 2 * QAM64_S)
    } else if ax <= 6 * QAM64_S {
        sgn * (3 * ax - 6 * QAM64_S)
    } else {
        sgn * (4 * ax - 12 * QAM64_S)
    };
    let llr1 = if ax <= 2 * QAM64_S {
        2 * (3 * QAM64_S - ax)
    } else if ax <= 6 * QAM64_S {
        4 * QAM64_S - ax
    } else {
        2 * (5 * QAM64_S - ax)
    };
    let llr2 = 2 * QAM64_S - (ax - 4 * QAM64_S).abs();
    let ideal = if x < -6 * QAM64_S {
        -7 * QAM64_S
    } else if x < -4 * QAM64_S {
        -5 * QAM64_S
    } else if x < -2 * QAM64_S {
        -3 * QAM64_S
    } else if x < 0 {
        -QAM64_S
    } else if x < 2 * QAM64_S {
        QAM64_S
    } else if x < 4 * QAM64_S {
        3 * QAM64_S
    } else if x < 6 * QAM64_S {
        5 * QAM64_S
    } else {
        7 * QAM64_S
    };
    (llr0, llr1, llr2, ideal)
}

/// Scales a raw Q12 LLR by precomputed Q8 subcarrier CSI weight `csi_q8` (`32..=512`)
/// using 32-bit multiply + shift.
#[inline]
pub(crate) fn scale_csi_llr_fast(raw: i32, csi_q8: i32, llr_shift: u32) -> i8 {
    let scaled = (raw * csi_q8) >> (llr_shift + 8);
    scaled.clamp(-127, 127) as i8
}
