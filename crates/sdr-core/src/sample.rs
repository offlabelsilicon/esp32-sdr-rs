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
}
