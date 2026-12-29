//! Baseband I/Q sample representation and crystal-locked sample timestamps.

use core::ops::{Add, Sub};

/// One complex baseband I/Q sample.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct Sample {
    /// In-phase component.
    pub re: i16,
    /// Quadrature component.
    pub im: i16,
}

impl Sample {
    /// Silent zero sample.
    pub const ZERO: Self = Self { re: 0, im: 0 };

    /// Creates a sample from signed in-phase and quadrature parts.
    #[must_use]
    pub const fn new(re: i16, im: i16) -> Self {
        Self { re, im }
    }

    /// Unpacks an Espressif 10-bit signed RX dump word `(I << 10) | Q`.
    ///
    /// Note that Espressif's baseband ADC dump engine packs I in bits `[19:10]`
    /// and Q in bits `[9:0]`, whereas the TX DAC expects them swapped (`(Q << 10) | I`).
    /// Left-shifting so bit 9 reaches bit 31 and arithmetic right-shifting by 22
    /// performs branchless 10-bit two's-complement sign extension.
    #[must_use]
    #[inline]
    pub const fn from_esp_iq10(word: u32) -> Self {
        let re = (((word << 12) as i32) >> 22) as i16;
        let im = (((word << 22) as i32) >> 22) as i16;
        Self { re, im }
    }

    /// Packs a signed 10-bit `(I, Q)` sample into an Espressif RX dump word `(I << 10) | Q`.
    #[must_use]
    #[inline]
    pub const fn to_esp_iq10(self) -> u32 {
        (((self.re as u32) & 0x3FF) << 10) | ((self.im as u32) & 0x3FF)
    }

    /// Packs a signed 10-bit `(I, Q)` sample into an Espressif TX DAC word `(Q << 10) | I`.
    #[must_use]
    #[inline]
    pub const fn to_esp_dac_iq10(self) -> u32 {
        (((self.im as u32) & 0x3FF) << 10) | ((self.re as u32) & 0x3FF)
    }

    /// Unpacks an Espressif 10-bit signed TX DAC word `(Q << 10) | I`.
    #[must_use]
    #[inline]
    pub const fn from_esp_dac_iq10(word: u32) -> Self {
        let re = (((word << 22) as i32) >> 22) as i16;
        let im = (((word << 12) as i32) >> 22) as i16;
        Self { re, im }
    }

    /// Extracts the live ESP32-S3 hardware AGC gain-table index (`0..=82`, ~`1 dB`/step)
    /// latched into bits `[27:20]` of every `0x6003_3D5C` RX IQ dump word.
    #[must_use]
    #[inline]
    pub const fn esp_iq10_gain_index(word: u32) -> u8 {
        ((word >> 20) & 0x7F) as u8
    }
}

/// Voltage attenuation lookup table in `Q15` (`round(32768 * 10^(-d/20))`) for `d = 0..=82` dB.
const AGC_ATTEN_Q15: [u16; 83] = [
    32768, 29205, 26029, 23198, 20675, 18427, 16423, 14637, 13045, 11626, 10362, 9235, 8231, 7336,
    6538, 5827, 5193, 4629, 4125, 3677, 3277, 2920, 2603, 2320, 2068, 1843, 1642, 1464, 1305, 1163,
    1036, 924, 823, 734, 654, 583, 519, 463, 413, 368, 328, 292, 260, 232, 207, 184, 164, 146, 130,
    116, 104, 92, 82, 73, 65, 58, 52, 46, 41, 37, 33, 29, 26, 23, 21, 18, 16, 15, 13, 12, 10, 9, 8,
    7, 7, 6, 5, 5, 4, 4, 3, 3, 3,
];

/// Fast integer power-to-quarter-dB conversion (`10 * log10(pwr) * 4`, max error `< 0.15 dB`).
///
/// Designed for IRAM real-time energy gating where `1` ESP32-S3 HW AGC gain-index step equals
/// `4` quarter-dB (`1.0 dB`), yielding an overflow-free input-referred power metric across the
/// entire `82 dB` AGC range (`in_qdb = power_to_qdb(pwr) - 4 * gain_idx`).
#[must_use]
#[inline]
pub const fn power_to_qdb(pwr: u32) -> i32 {
    const FRAC_QDB: [u8; 16] = [0, 1, 2, 3, 4, 5, 5, 6, 7, 8, 8, 9, 10, 10, 11, 11];
    let p = if pwr == 0 { 1 } else { pwr };
    let lz = p.leading_zeros();
    let exp = (31 - lz) as i32;
    let frac = ((p << lz) >> 27) & 0x0F;
    exp * 12 + ((exp * 42) >> 10) + (FRAC_QDB[frac as usize] as i32)
}

/// Normalizes an ESP32-S3 RX `iq10` burst in place when hardware AGC stepped the `[27:20]`
/// gain index mid-burst, returning `(min_gain, max_gain)`.
///
/// - **Zero-overhead fast path:** when all sampled gain indices match (manual gain or steady
///   HW AGC), returns immediately without modifying any sample.
/// - **Dynamic AGC path:** scales samples captured at `g > min_gain` down by `10^(-(g - min_gain)/20)`
///   so the entire burst presents uniform amplitude to OFDM/MSK sync and demodulators without
///   10-bit saturation.
pub fn normalize_esp_iq10_burst(words: &mut [u32]) -> (u8, u8) {
    if words.is_empty() {
        return (0, 0);
    }
    let first_g = Sample::esp_iq10_gain_index(words[0]).min(82);
    let mut min_g = first_g;
    let mut max_g = first_g;
    for &w in words.iter().step_by(32) {
        let g = Sample::esp_iq10_gain_index(w).min(82);
        if g < min_g {
            min_g = g;
        }
        if g > max_g {
            max_g = g;
        }
    }
    if min_g == max_g {
        return (min_g, max_g);
    }
    // Full scan to find exact minimum gain across every sample before scaling.
    for &w in words.iter() {
        let g = Sample::esp_iq10_gain_index(w).min(82);
        if g < min_g {
            min_g = g;
        }
        if g > max_g {
            max_g = g;
        }
    }
    let ref_bits = u32::from(min_g) << 20;
    for w in words.iter_mut() {
        let g = Sample::esp_iq10_gain_index(*w).min(82);
        let delta = usize::from(g - min_g);
        if delta > 0 {
            let s = Sample::from_esp_iq10(*w);
            let scale = i32::from(AGC_ATTEN_Q15[delta]);
            let re = ((i32::from(s.re) * scale + 16_384) >> 15).clamp(-512, 511) as i16;
            let im = ((i32::from(s.im) * scale + 16_384) >> 15).clamp(-512, 511) as i16;
            *w = Sample::new(re, im).to_esp_iq10() | ref_bits;
        }
    }
    (min_g, max_g)
}

/// Monotonic sample counter locked to the radio's crystal clock.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct SampleTime(pub u64);

impl Add<u64> for SampleTime {
    type Output = Self;

    #[inline]
    fn add(self, samples: u64) -> Self {
        Self(self.0 + samples)
    }
}

impl Sub for SampleTime {
    type Output = u64;

    #[inline]
    fn sub(self, earlier: Self) -> u64 {
        self.0 - earlier.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn esp_iq10_roundtrip() {
        for &(i, q) in &[(0, 0), (511, -512), (-512, 511), (-17, 42), (200, -199)] {
            let s = Sample::new(i, q);
            assert_eq!(Sample::from_esp_iq10(s.to_esp_iq10()), s);
            assert_eq!(Sample::from_esp_dac_iq10(s.to_esp_dac_iq10()), s);
        }
    }

    #[test]
    fn power_to_qdb_matches_agc_1db_law() {
        // Measured ESP32-S3 idle AGC points: g=73 mean_p=700, g=76 mean_p=1414, g=82 mean_p=5925.
        let in73 = power_to_qdb(700 * 64) - 73 * 4;
        let in76 = power_to_qdb(1414 * 64) - 76 * 4;
        let in82 = power_to_qdb(5925 * 64) - 82 * 4;
        assert!((in73 - in76).abs() <= 2, "in73={in73} in76={in76}");
        assert!((in76 - in82).abs() <= 2, "in76={in76} in82={in82}");
    }

    #[test]
    fn normalize_esp_iq10_burst_flattens_6db_step() {
        let mut words = [0u32; 64];
        for (i, w) in words.iter_mut().enumerate() {
            if i < 32 {
                // +6 dB higher gain -> 2x amplitude
                *w = Sample::new(200, -100).to_esp_iq10() | (36u32 << 20);
            } else {
                *w = Sample::new(100, -50).to_esp_iq10() | (30u32 << 20);
            }
        }
        let (lo, hi) = normalize_esp_iq10_burst(&mut words);
        assert_eq!((lo, hi), (30, 36));
        let s0 = Sample::from_esp_iq10(words[0]);
        let s1 = Sample::from_esp_iq10(words[40]);
        assert!((s0.re - s1.re).abs() <= 2, "s0={s0:?} s1={s1:?}");
        assert!((s0.im - s1.im).abs() <= 2, "s0={s0:?} s1={s1:?}");
        assert_eq!(Sample::esp_iq10_gain_index(words[0]), 30);
    }
}
