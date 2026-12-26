//! ETSI EN 300 175-2/-3 receive-only DECT GFSK physical layer and A-field decoder.
//!
//! Pure `no_std`, zero-heap, zero-float implementation.
//!
//! Ported to integer Rust from `esp-dect` (`dect_rx.c` and `dect_mac.c`,
//! `GPL-3.0-or-later`).
#![no_std]

pub mod afield;
pub mod phy;

pub use afield::{AHeader, QtSsi, TailType, afield_crc_ok, afield_seal, rcrc16};
pub use phy::{
    DectPacket, DectScratch, MAX_INPUT_SAMPLES, demod_16msps, demod_iq10_16msps, demod_iq10_window,
    find_burst_window_iq10,
};
use sdr_core::dsp::BurstGateConfig;
use sdr_core::{BurstRxModem, RxMeta};

/// Operating profile for [`DectModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DectProfile {
    /// Regional DECT band (`Eu` or `Us`).
    pub band: DectBand,
    /// `true` when tuned `+2 MHz` above carrier (`-2 MHz` baseband mix).
    pub if_neg_2mhz: bool,
}

/// Receive-only Layer-4A DECT modem implementing [`BurstRxModem`].
///
/// This crate implements receive-only DECT decoding and does not provide a
/// `TxModem` implementation.
#[derive(Clone, Copy, Debug, Default)]
pub struct DectModem;

impl BurstRxModem for DectModem {
    type Profile = DectProfile;
    type Scratch = DectScratch;
    type Frame = DectPacket;

    #[inline]
    fn gate_config(&self, _profile: Self::Profile) -> BurstGateConfig {
        BurstGateConfig::SENSITIVE
    }

    #[inline]
    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        mut on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        demod_iq10_window(words, 0, profile.if_neg_2mhz, scratch, |pkt| {
            on_frame(
                pkt,
                RxMeta {
                    cfo_khz: (pkt.cfo_hz / 1_000) as i16,
                    ..RxMeta::default()
                },
            );
        })
    }
}

/// DECT frequency band plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DectBand {
    /// European DECT (10 carriers, 1881.792..=1897.344 MHz).
    Eu,
    /// US DECT 6.0 (5 carriers, 1921.536..=1928.448 MHz).
    Us,
}

impl DectBand {
    /// Number of RF carriers in this band.
    #[must_use]
    pub const fn carriers(self) -> u8 {
        match self {
            Self::Eu => 10,
            Self::Us => 5,
        }
    }

    /// Carrier center frequency in kHz, or `None` if `carrier` is out of range.
    #[must_use]
    pub const fn carrier_khz(self, carrier: u8) -> Option<u32> {
        if carrier >= self.carriers() {
            return None;
        }
        let base = match self {
            Self::Eu => 1_897_344,
            Self::Us => 1_928_448,
        };
        Some(base - (carrier as u32) * 1_728)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_carrier_frequencies() {
        assert_eq!(DectBand::Eu.carrier_khz(0), Some(1_897_344));
        assert_eq!(DectBand::Eu.carrier_khz(5), Some(1_888_704));
        assert_eq!(DectBand::Eu.carrier_khz(9), Some(1_881_792));
        assert_eq!(DectBand::Eu.carrier_khz(10), None);
        assert_eq!(DectBand::Us.carrier_khz(0), Some(1_928_448));
        assert_eq!(DectBand::Us.carrier_khz(4), Some(1_921_536));
        assert_eq!(DectBand::Us.carrier_khz(5), None);
    }
}
