//! Compile-time IEEE 802.15.4 2.4 GHz O-QPSK DSSS chip sequences, differential MSK
//! correlation tables, 4-chip Gray-tree lookup indices, and half-sine pulse shape.

use sdr_core::SIN256_Q15;

/// Lowest 2.4 GHz IEEE 802.15.4 channel (`2405 MHz`).
pub const CH_MIN: u8 = 11;

/// Highest 2.4 GHz IEEE 802.15.4 channel (`2480 MHz`).
pub const CH_MAX: u8 = 26;

/// Standard IEEE 802.15.4 Start-of-Frame Delimiter (`0xA7`, transmitted LSB-nibble `7` then `A`).
pub const SFD_BYTE: u8 = 0xA7;

/// Samples per chip at `40.0 MS/s` TX DAC rate (`2.0 Mcps` -> `20` DAC samples/chip).
pub(crate) const TX_SAMPLES_PER_CHIP: usize = 20;

/// Half-sine pulse duration (`2` chips = `40` DAC samples @ `40.0 MS/s`).
pub(crate) const HALF_SINE_LEN: usize = 2 * TX_SAMPLES_PER_CHIP;

/// Returns the center LO frequency in kHz for IEEE 802.15.4 channel `ch` (`11..=26`).
#[must_use]
#[inline]
pub const fn channel_khz(ch: u8) -> u32 {
    let c = if ch < CH_MIN {
        CH_MIN
    } else if ch > CH_MAX {
        CH_MAX
    } else {
        ch
    };
    2_405_000 + ((c - CH_MIN) as u32) * 5_000
}

/// Official IEEE 802.15.4-2015 Table 12-1 `32`-chip PN sequence for symbol `0`
/// (ordered `c_0..c_31` as transmitted over the air; even chips on I, odd chips on Q).
const CHIP_SEQ_0: [u8; 32] = [
    1, 1, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0,
];

/// Generates all 16 official IEEE 802.15.4 32-chip bipolar sequences (`-1` / `+1`) at compile time:
/// - Symbols `0..=7`: cyclic right shift of `CHIP_SEQ_0` by `4 * sym` chips.
/// - Symbols `8..=15`: same as `sym - 8` with odd (Q-channel) chips inverted.
const fn build_chip_table() -> [[i8; 32]; 16] {
    let mut tbl = [[0i8; 32]; 16];
    let mut sym = 0usize;
    while sym < 16 {
        let shift = (sym & 7) * 4;
        let inv_q = sym >= 8;
        let mut c = 0usize;
        while c < 32 {
            let mut bit = CHIP_SEQ_0[(c + 32 - shift) & 31];
            if inv_q && (c & 1) == 1 {
                bit ^= 1;
            }
            tbl[sym][c] = if bit != 0 { 1 } else { -1 };
            c += 1;
        }
        sym += 1;
    }
    tbl
}

/// All 16 official IEEE 802.15.4 bipolar chip sequences (`±1`).
pub(crate) const CHIP_TABLE: [[i8; 32]; 16] = build_chip_table();

/// Compact 32-bit packed chip masks for all 16 symbols (`bit k == 1` iff `CHIP_TABLE[sym][k] > 0`).
/// Fits in 64 bytes so `ZigbeeTxStream` can stream a full 32-chip symbol from one `u32` register.
const fn build_chip_bits() -> [u32; 16] {
    let mut out = [0u32; 16];
    let mut sym = 0usize;
    while sym < 16 {
        let mut mask = 0u32;
        let mut c = 0usize;
        while c < 32 {
            if CHIP_TABLE[sym][c] > 0 {
                mask |= 1u32 << c;
            }
            c += 1;
        }
        out[sym] = mask;
        sym += 1;
    }
    out
}

pub(crate) const CHIP_BITS: [u32; 16] = build_chip_bits();

/// Precomputed 31-step intra-symbol differential MSK phase-sign sequences (`±1`) for
/// non-coherent demodulation of half-sine pulse-shaped O-QPSK.
///
/// Why half-sine O-QPSK maps directly to differential MSK:
/// - IEEE 802.15.4 places even chips on I and odd chips on Q offset by one chip (`0.5 us`),
///   with each 2-chip pulse shaped by `sin(pi * t / (2 T_c))`.
/// - Because `cos^2 + sin^2 = 1`, the transmitted baseband vector moves along a constant-radius
///   circle at `±pi/2` radians per chip (`±500 kHz` instantaneous frequency), which is
///   mathematically identical to Minimum Shift Keying (MSK):
///   * Even step `k = 2m` (I -> Q): `d[k] = c[2m] * c[2m + 1]`
///   * Odd step `k = 2m + 1` (Q -> I): `d[k] = -c[2m + 1] * c[2m + 2]`
/// - On RX, the conjugate product `Im(z[n] * conj(z[n-1])) = q[n]*i[n-1] - i[n]*q[n-1]`
///   measures `|z|^2 * sin(delta_phase)`. Any static carrier phase cancels out completely
///   (non-coherent demodulation), and a carrier frequency offset (CFO) up to `±100 kHz`
///   merely adds a small constant DC offset to `delta_phase` that is removed per symbol.
const fn build_diff_msk_table() -> [[i8; 31]; 16] {
    let mut tbl = [[0i8; 31]; 16];
    let mut sym = 0usize;
    while sym < 16 {
        let mut k = 0usize;
        while k < 31 {
            let prod = CHIP_TABLE[sym][k] * CHIP_TABLE[sym][k + 1];
            tbl[sym][k] = if (k & 1) == 0 { prod } else { -prod };
            k += 1;
        }
        sym += 1;
    }
    tbl
}

pub(crate) const DIFF_MSK_TABLE: [[i8; 31]; 16] = build_diff_msk_table();

/// Compile-time sum of `DIFF_MSK_TABLE[0]` for single-pass DC removal in `corr_sym0_fast`.
const fn sum_seq0() -> i32 {
    let mut s = 0i32;
    let mut k = 0usize;
    while k < 31 {
        s += DIFF_MSK_TABLE[0][k] as i32;
        k += 1;
    }
    s
}

pub(crate) const SEQ0_SUM: i32 = sum_seq0();

/// Compile-time split of `DIFF_MSK_TABLE[0]` into `+1` and `-1` ring offsets (`2 * k`)
/// for branchless straight-line preamble correlation.
const fn count_seq0_pos() -> usize {
    let mut n = 0usize;
    let mut k = 0usize;
    while k < 31 {
        if DIFF_MSK_TABLE[0][k] > 0 {
            n += 1;
        }
        k += 1;
    }
    n
}

const SEQ0_POS_LEN: usize = count_seq0_pos();
const SEQ0_NEG_LEN: usize = 31 - SEQ0_POS_LEN;

const fn build_seq0_pos() -> [usize; SEQ0_POS_LEN] {
    let mut out = [0usize; SEQ0_POS_LEN];
    let mut w = 0usize;
    let mut k = 0usize;
    while k < 31 {
        if DIFF_MSK_TABLE[0][k] > 0 {
            out[w] = k * 2;
            w += 1;
        }
        k += 1;
    }
    out
}

const fn build_seq0_neg() -> [usize; SEQ0_NEG_LEN] {
    let mut out = [0usize; SEQ0_NEG_LEN];
    let mut w = 0usize;
    let mut k = 0usize;
    while k < 31 {
        if DIFF_MSK_TABLE[0][k] < 0 {
            out[w] = k * 2;
            w += 1;
        }
        k += 1;
    }
    out
}

pub(crate) const SEQ0_POS_OFF: [usize; SEQ0_POS_LEN] = build_seq0_pos();
pub(crate) const SEQ0_NEG_OFF: [usize; SEQ0_NEG_LEN] = build_seq0_neg();

/// Compile-time 4-chip Gray-tree index table (`0..16` into `[+t0..+t7, -t0..-t7]`)
/// for base symbols `0..=7`.
///
/// How the 4-chip Gray-tree 16-symbol correlator works:
/// - Symbols `8..=15` are defined as symbols `0..=7` with odd (Q-channel) chips negated.
///   Every differential product `d[k] = ±c[k] * c[k+1]` pairs one even chip with one odd
///   chip, so negating all odd chips negates every entry of `DIFF_MSK_TABLE[sym]`.
///   Therefore `DIFF_MSK_TABLE[sym + 8] == -DIFF_MSK_TABLE[sym]`: computing the signed
///   correlation for `sym in 0..8` automatically evaluates `sym + 8` via its negation.
/// - Splitting the 31 chips (padded with `chip[31] = 0`) into 8 groups of 4 chips lets the
///   correlator precompute all 16 signed 4-chip sums (`±c0 ± c1 ± c2 ± c3`) once per symbol
///   in `96` adds, then evaluate all 8 base symbols (and by sign all 16 symbols) in `64`
///   table-indexed adds instead of `16 * 31 = 496` multiply-adds, with bit-identical results.
const fn build_sym_g4_table() -> [[u8; 8]; 8] {
    let mut out = [[0u8; 8]; 8];
    let mut sym = 0usize;
    while sym < 8 {
        let mut g = 0usize;
        while g < 8 {
            let b0 = g * 4;
            let s0 = DIFF_MSK_TABLE[sym][b0];
            let s1 = DIFF_MSK_TABLE[sym][b0 + 1];
            let s2 = DIFF_MSK_TABLE[sym][b0 + 2];
            let s3 = if b0 + 3 < 31 {
                DIFF_MSK_TABLE[sym][b0 + 3]
            } else {
                1
            };
            // Normalize so the leading chip sign is `+1`; if `s0 < 0`, add 8 to select the negated half.
            let neg = if s0 < 0 { 8u8 } else { 0u8 };
            let r1 = if s0 * s1 < 0 { 4u8 } else { 0u8 };
            let r2 = if s0 * s2 < 0 { 2u8 } else { 0u8 };
            let r3 = if s0 * s3 < 0 { 1u8 } else { 0u8 };
            out[sym][g] = neg + r1 + r2 + r3;
            g += 1;
        }
        sym += 1;
    }
    out
}

pub(crate) const SYM_G4_IDX: [[u8; 8]; 8] = build_sym_g4_table();

/// Precomputed 40-sample Q15 half-sine pulse `sin(pi * (n + 0.5) / 40)` for `40.0 MS/s` O-QPSK TX.
const fn build_half_sine_q15() -> [i16; HALF_SINE_LEN] {
    let mut out = [0i16; HALF_SINE_LEN];
    let mut n = 0usize;
    while n < HALF_SINE_LEN {
        let pos_q8 = ((2 * n + 1) * 128 * 256) / (2 * HALF_SINE_LEN);
        let idx = pos_q8 >> 8;
        let frac = (pos_q8 & 0xFF) as i32;
        let s0 = SIN256_Q15[idx & 255] as i32;
        let s1 = SIN256_Q15[(idx + 1) & 255] as i32;
        out[n] = (s0 + (((s1 - s0) * frac + 128) >> 8)) as i16;
        n += 1;
    }
    out
}

pub(crate) const HALF_SINE_Q15: [i16; HALF_SINE_LEN] = build_half_sine_q15();
