//! Pure-integer CORDIC `atan2`, coprime interleaver math, and `SIG` CRC-6.

use sdr_core::sincos_interp_q15;

/// 16-iteration CORDIC `atan(2^-i)` table scaled to full-circle `u32` (`2^32 = 2*pi`).
const CORDIC_ATAN_U32: [i32; 16] = [
    536_870_912, // atan(1)       = pi/4
    316_933_406, // atan(1/2)
    167_458_907, // atan(1/4)
    85_004_756,  // atan(1/8)
    42_667_331,  // atan(1/16)
    21_354_465,  // atan(1/32)
    10_679_838,  // atan(1/64)
    5_340_245,   // atan(1/128)
    2_670_163,   // atan(1/256)
    1_335_087,   // atan(1/512)
    667_544,     // atan(1/1024)
    333_772,     // atan(1/2048)
    166_886,     // atan(1/4096)
    83_443,      // atan(1/8192)
    41_722,      // atan(1/16384)
    20_861,      // atan(1/32768)
];

/// Linearly interpolated `(cos_q15, sin_q15)` from `sdr_core::SIN256_Q15`.
#[inline]
#[must_use]
pub(crate) fn sincos_q15(phase: u32) -> (i32, i32) {
    let (sin, cos) = sincos_interp_q15(phase);
    (cos, sin)
}

/// Pure-integer 16-iteration CORDIC `atan2(im, re)` returning signed full-circle angle
/// (`±2^31 = ±pi`, `0.0017 deg` precision, overflow-free for all `i64` inputs).
#[must_use]
pub(crate) fn atan2_u32(im: i64, re: i64) -> i32 {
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

    let mut ang: i32 = 0;
    if x < 0 {
        if y >= 0 {
            let nx = y;
            y = -x;
            x = nx;
            ang = 1 << 30; // +pi/2
        } else {
            let nx = -y;
            y = x;
            x = nx;
            ang = -(1 << 30); // -pi/2
        }
    }

    for (i, &step_ang) in CORDIC_ATAN_U32.iter().enumerate() {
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

#[inline]
const fn gcd(mut a: usize, mut b: usize) -> usize {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

/// Picks a coprime frequency/symbol interleaver stride for `n_coded` bits so adjacent
/// coded bits land on well-separated OFDM subcarriers and symbols.
#[inline]
pub(crate) const fn pick_interleave_stride(n_coded: usize) -> usize {
    const CANDIDATES: [usize; 8] = [29, 23, 19, 17, 13, 11, 7, 5];
    let mut i = 0;
    while i < CANDIDATES.len() {
        let c = CANDIDATES[i];
        if c < n_coded && gcd(c, n_coded) == 1 {
            return c;
        }
        i += 1;
    }
    1
}

/// Computes modular multiplicative inverse `st^-1 mod m` (`gcd(st, m) == 1`) so
/// the receiver can invert the interleaver with a simple additive wrapping cursor.
#[inline]
pub(crate) const fn mod_inv(st: usize, m: usize) -> usize {
    if m <= 1 || st <= 1 {
        return 1;
    }
    let mut t = 0i64;
    let mut new_t = 1i64;
    let mut r = m as i64;
    let mut new_r = (st % m) as i64;
    while new_r != 0 {
        let q = r / new_r;
        let tmp_t = t - q * new_t;
        t = new_t;
        new_t = tmp_t;
        let tmp_r = r - q * new_r;
        r = new_r;
        new_r = tmp_r;
    }
    if t < 0 {
        t += m as i64;
    }
    t as usize
}

/// 6-bit CRC (poly `x^6 + x + 1` = `0x03`) binding 10-bit `wlen` and `sub_mcs` to `net_id`.
#[inline]
pub(crate) fn sig_crc6(wlen: u16, sub_mcs: u8, net_id: u16) -> u8 {
    let bytes = [
        (wlen & 0xFF) as u8,
        (((wlen >> 8) & 3) as u8) | ((sub_mcs & 3) << 2),
        (net_id & 0xFF) as u8,
        ((net_id >> 8) & 0xFF) as u8,
    ];
    let mut crc = 0x3Fu8;
    for &b in &bytes {
        for bit in (0..8).rev() {
            let in_bit = (b >> bit) & 1;
            let fb = ((crc >> 5) & 1) ^ in_bit;
            crc = ((crc << 1) & 0x3F) ^ if fb != 0 { 0x03 } else { 0 };
        }
    }
    crc & 0x3F
}
