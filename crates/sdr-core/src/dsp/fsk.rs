//! Pure-integer continuous-phase 2-FSK and quarter-turn MSK baseband modulators.
//!
//! Each bit advances a 32-bit phase accumulator by `+dphi` (bit `1`) or `-dphi`
//! (bit `0`) per DAC sample, where a full 360 deg turn equals `2^32`. Looking up
//! `(cos(phase), sin(phase))` in [`SIN64_Q14`] produces a constant-envelope I/Q
//! waveform ready for the hardware DAC.
//!
//! When modulation index `h = 0.5` (Minimum Shift Keying, MSK), each bit rotates
//! the phase by exactly `±90 deg` (`±2^30`). Every bit therefore starts on one of
//! only four cardinal quadrants (`0, 90, 180, 270 deg`), so there are only
//! `4 * 2 = 8` distinct per-bit waveforms. [`modulate_2fsk_bytes_dac_iq10`]
//! exploits this to precompute those 8 waveforms once per packet and emit bits
//! with a fast slice copy.

use crate::Sample;

/// 64-entry Q14 sine table (`round(sin(2 * pi * k / 64) * 16384)`) for integer TX modulation.
pub const SIN64_Q14: [i16; 64] = [
    0, 1606, 3196, 4756, 6270, 7723, 9102, 10394, 11585, 12665, 13623, 14449, 15137, 15679, 16069,
    16305, 16384, 16305, 16069, 15679, 15137, 14449, 13623, 12665, 11585, 10394, 9102, 7723, 6270,
    4756, 3196, 1606, 0, -1606, -3196, -4756, -6270, -7723, -9102, -10394, -11585, -12665, -13623,
    -14449, -15137, -15679, -16069, -16305, -16384, -16305, -16069, -15679, -15137, -14449, -13623,
    -12665, -11585, -10394, -9102, -7723, -6270, -4756, -3196, -1606,
];

/// Builds a 64-entry lookup table of packed Espressif 10-bit TX DAC words
/// (`(Q << 10) | I`) representing one full circle at peak amplitude `amp` (`1..=511`).
#[must_use]
#[inline]
pub fn build_dac_lut64(amp: i16) -> [u32; 64] {
    let a = i32::from(amp.clamp(1, 511));
    let mut lut = [0u32; 64];
    for (idx, slot) in lut.iter_mut().enumerate() {
        let re = ((i32::from(SIN64_Q14[(idx + 16) & 63]) * a) >> 14) as i16;
        let im = ((i32::from(SIN64_Q14[idx]) * a) >> 14) as i16;
        *slot = Sample::new(re, im).to_esp_dac_iq10();
    }
    lut
}

/// Pure-integer continuous-phase 2-FSK modulator writing [`Sample`]s to `out`.
///
/// Each element of `bits` (`0` or `1`) produces `sps` samples at phase increment
/// `±dphi` (full turn = `2^32`). Returns the number of samples written.
pub fn modulate_2fsk_bits(
    bits: &[u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    out: &mut [Sample],
) -> usize {
    let a = i32::from(amp.clamp(1, 511));
    let mut phase = 0u32;
    let mut written = 0usize;
    for &b in bits {
        let step = if (b & 1) != 0 {
            dphi
        } else {
            dphi.wrapping_neg()
        };
        for _ in 0..sps {
            if written >= out.len() {
                return written;
            }
            phase = phase.wrapping_add(step);
            let idx = (phase >> 26) as usize;
            let re = (i32::from(SIN64_Q14[(idx + 16) & 63]) * a) >> 14;
            let im = (i32::from(SIN64_Q14[idx]) * a) >> 14;
            out[written] = Sample::new(re as i16, im as i16);
            written += 1;
        }
    }
    written
}

/// Pure-integer continuous-phase 2-FSK modulator over MSB-first packed bytes.
pub fn modulate_2fsk_bytes(
    bytes: &[u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    out: &mut [Sample],
) -> usize {
    let a = i32::from(amp.clamp(1, 511));
    let mut phase = 0u32;
    let mut written = 0usize;
    for &byte in bytes {
        for bit_i in (0..8).rev() {
            let step = if ((byte >> bit_i) & 1) != 0 {
                dphi
            } else {
                dphi.wrapping_neg()
            };
            for _ in 0..sps {
                if written >= out.len() {
                    return written;
                }
                phase = phase.wrapping_add(step);
                let idx = (phase >> 26) as usize;
                let re = (i32::from(SIN64_Q14[(idx + 16) & 63]) * a) >> 14;
                let im = (i32::from(SIN64_Q14[idx]) * a) >> 14;
                out[written] = Sample::new(re as i16, im as i16);
                written += 1;
            }
        }
    }
    written
}

/// Const-specialized quarter-turn (`h = 0.5`) MSK waveform emitter.
///
/// Precomputes the 8 possible per-bit waveforms (4 starting quadrants x 2 bit
/// values) and copies one waveform per bit while advancing `quad` by `±1 mod 4`.
fn modulate_quarter_turn<const SPS: usize>(
    bytes: &[u8],
    dphi: u32,
    lut: &[u32; 64],
    out: &mut [u32],
) -> usize {
    let neg_dphi = dphi.wrapping_neg();
    let mut waves = [[0u32; SPS]; 8];
    for q in 0..4usize {
        let base = (q as u32) << 30;
        for b in 0..2usize {
            let step = if b != 0 { dphi } else { neg_dphi };
            let mut ph = base;
            for slot in &mut waves[q * 2 + b] {
                ph = ph.wrapping_add(step);
                *slot = lut[(ph >> 26) as usize];
            }
        }
    }
    let mut quad = 0usize;
    let mut written = 0usize;
    for &byte in bytes {
        for bit_i in (0..8).rev() {
            let end = written + SPS;
            if end > out.len() {
                return written;
            }
            let b = usize::from((byte >> bit_i) & 1);
            out[written..end].copy_from_slice(&waves[quad * 2 + b]);
            quad = if b != 0 {
                (quad + 1) & 3
            } else {
                quad.wrapping_sub(1) & 3
            };
            written = end;
        }
    }
    written
}

/// Pure-integer continuous-phase 2-FSK modulator over unpacked `0`/`1` bits
/// writing pre-packed Espressif 10-bit DAC words (`(Q << 10) | I`) directly to `out`.
///
/// Used by bit-aligned protocols such as Enhanced `ShockBurst` (whose 9-bit
/// Packet Control Field breaks byte alignment).
#[inline(never)]
pub fn modulate_2fsk_bits_dac_iq10(
    bits: &[u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    out: &mut [u32],
) -> usize {
    if sps == 0 {
        return 0;
    }
    let lut = build_dac_lut64(amp);
    let neg_dphi = dphi.wrapping_neg();
    let mut phase = 0u32;
    let mut written = 0usize;
    for &b in bits {
        let end = written.saturating_add(sps);
        if end > out.len() {
            return written;
        }
        let step = if (b & 1) != 0 { dphi } else { neg_dphi };
        for dst in &mut out[written..end] {
            phase = phase.wrapping_add(step);
            *dst = lut[(phase >> 26) as usize];
        }
        written = end;
    }
    written
}

/// Pure-integer continuous-phase 2-FSK modulator writing pre-packed Espressif
/// 10-bit DAC words (`(Q << 10) | I`) directly to `out`.
///
/// Precomputes a 64-entry packed DAC LUT once per call. For quarter-turn `h = 0.5`
/// MSK bitrates (`sps` in `{4, 8, 10, 20, 40}` where `sps * dphi ≈ 2^30`),
/// uses the quarter-turn 8-waveform table to avoid per-sample phase math.
#[inline(never)]
pub fn modulate_2fsk_bytes_dac_iq10(
    bytes: &[u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    out: &mut [u32],
) -> usize {
    if sps == 0 {
        return 0;
    }
    let lut = build_dac_lut64(amp);
    let neg_dphi = dphi.wrapping_neg();

    // Quarter-turn MSK fast paths (`h = 0.5`, `sps * dphi == 2^30 ± 64`):
    // - `sps == 4`:  20 Mbps MSK (`±5.0 MHz` @ `80 MS/s`, TURBO-20M)
    // - `sps == 8`:  10 Mbps MSK (`±2.5 MHz` @ `80 MS/s`, TURBO-10M)
    // - `sps == 10`:  4 Mbps MSK (`±1.0 MHz` @ `40 MS/s`, TURBO-4M)
    // - `sps == 20`:  2 Mbps MSK (`±500 kHz` @ `40 MS/s`, BLE 2M / ESB 2M / TURBO-2M)
    // - `sps == 40`:  1 Mbps MSK (`±250 kHz` @ `40 MS/s`, ESB 1M / TURBO-1M)
    if sps == 4 && dphi.wrapping_mul(4).abs_diff(1u32 << 30) <= 64 {
        return modulate_quarter_turn::<4>(bytes, dphi, &lut, out);
    }
    if sps == 8 && dphi.wrapping_mul(8).abs_diff(1u32 << 30) <= 64 {
        return modulate_quarter_turn::<8>(bytes, dphi, &lut, out);
    }
    if sps == 10 && dphi.wrapping_mul(10).abs_diff(1u32 << 30) <= 64 {
        return modulate_quarter_turn::<10>(bytes, dphi, &lut, out);
    }
    if sps == 20 && dphi.wrapping_mul(20).abs_diff(1u32 << 30) <= 64 {
        return modulate_quarter_turn::<20>(bytes, dphi, &lut, out);
    }
    if sps == 40 && dphi.wrapping_mul(40).abs_diff(1u32 << 30) <= 64 {
        return modulate_quarter_turn::<40>(bytes, dphi, &lut, out);
    }

    let mut phase = 0u32;
    let mut written = 0usize;
    for &byte in bytes {
        for bit_i in (0..8).rev() {
            let end = written.saturating_add(sps);
            if end > out.len() {
                return written;
            }
            let step = if ((byte >> bit_i) & 1) != 0 {
                dphi
            } else {
                neg_dphi
            };
            for dst in &mut out[written..end] {
                phase = phase.wrapping_add(step);
                *dst = lut[(phase >> 26) as usize];
            }
            written = end;
        }
    }
    written
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dac_iq10_modulator_matches_sample_modulator() {
        let bytes = [0xAA, 0xD3, 0x91, 0x42];
        let mut samp_out = [Sample::ZERO; 1_280];
        let mut dac_out = [0u32; 1_280];
        let n1 = modulate_2fsk_bytes(&bytes, 40, 26_843_546, 192, &mut samp_out);
        let n2 = modulate_2fsk_bytes_dac_iq10(&bytes, 40, 26_843_546, 192, &mut dac_out);
        assert_eq!(n1, n2);
        // Quarter-turn MSK resets small phase-rounding residual at each bit boundary,
        // keeping samples within one 1/64-turn LUT step (`<= 20` counts) everywhere.
        for i in 0..n1 {
            let s1 = samp_out[i];
            let s2 = Sample::from_esp_dac_iq10(dac_out[i]);
            assert!((s1.re - s2.re).abs() <= 20);
            assert!((s1.im - s2.im).abs() <= 20);
        }
        // Bit-level DAC LUT modulator must match `modulate_2fsk_bits` identically.
        let bits = [1u8, 0, 1, 0, 1, 1, 0, 0];
        let mut s_bits = [Sample::ZERO; 320];
        let mut d_bits = [0u32; 320];
        let m1 = modulate_2fsk_bits(&bits, 40, 34_896_609, 192, &mut s_bits);
        let m2 = modulate_2fsk_bits_dac_iq10(&bits, 40, 34_896_609, 192, &mut d_bits);
        assert_eq!(m1, m2);
        for i in 0..m1 {
            assert_eq!(d_bits[i], s_bits[i].to_esp_dac_iq10());
        }
    }
}
