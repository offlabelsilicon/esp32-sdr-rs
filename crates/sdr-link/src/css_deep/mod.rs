//! Deep sub-noise Chirp Spread Spectrum (`CSS SF5..=SF10`) + `K = 7` `R1/2`
//! soft-decision Max-Log-MAP Viterbi FEC modem (`#![no_std]`, zero-heap, zero-float).
//!
//! Covers the entire sub-noise to near-zero-dB SNR bridge (`-16.5 dB` on `SF10` up to
//! `-2 dB` on `SF5`, `4.9 -> 78.1 kbps` net coded PHY bitrate):
//! - **Spreading factors `SF5..=SF10`** (`M = 32..=1024`, `15.1..=30.1 dB` gain)
//! - **Implicit fixed-length FEC block** protected end-to-end by `K = 7` `R1/2`
//!   convolutional coding (avoiding uncoded length-header failures at sub-noise SNR)
//! - **Non-coherent Max-Log-MAP soft bit LLR demapper** normalized by per-symbol
//!   average FFT magnitude (BFP-invariant soft scaling)
//! - **3-symbol SFD** (`SFD_SYMS = 3`) with `0/+M/-M` buffered retry

mod encode;
mod rx;
mod tables;
#[cfg(test)]
mod tests;

pub use crate::css_common::decimator::CssChipDecimator;
pub use encode::encode_css_deep_symbols;
pub use rx::{CssDeepModem, CssDeepState};

use sdr_core::{CodeRate, TxChunk, TxModem, TxStream};

use crate::css_common::tx::{CssChirpTxCore, CssTxParams};
use crate::frame::LinkKey;

/// Default chip ring depth (`32,768` chips = `64 KiB` = `32.768 ms` @ `1 MS/s`, holding
/// an entire `64`-symbol `SF9` payload in SRAM simultaneously).
pub const DEFAULT_CSS_DEEP_RING_CHIPS: usize = 32_768;

/// Default Viterbi traceback depth (`320` bits = up to `39` uncoded block bytes = `38 B` wire frame).
pub const DEFAULT_CSS_DEEP_VITERBI_BITS: usize = 320;

/// Maximum wire-frame bytes per [`CssDeepProfile`] implicit FEC block (`<= 64 B`).
pub const MAX_DEEP_BLOCK_WIRE_BYTES: usize = 64;

/// Maximum coded bits for a `64 B` wire block (`((64 + 1) * 8 + 6) * 2 = 1,052`).
pub(crate) const MAX_DEEP_CODED_BITS: usize = ((MAX_DEEP_BLOCK_WIRE_BYTES + 1) * 8 + 6) * 2;

/// Maximum CSS payload symbols (`ceil(1052 / 5) = 211`, rounded up to `212`).
pub const MAX_CSS_DEEP_SYMS: usize = 212;

/// Number of SFD down-chirps (`3` guarantees at least one unsplit down-chirp window
/// regardless of fractional symbol alignment even at sub-noise SNR).
pub(crate) const SFD_SYMS: usize = 3;

/// Spreading factor for [`CssDeepModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CssDeepSf {
    /// `M = 32` chips/symbol (`32 us`/sym @ 1 MHz BW, 5 bits/sym, `15.1 dB` proc gain, `78.1 kbps` net).
    Sf5,
    /// `M = 64` chips/symbol (`64 us`/sym @ 1 MHz BW, 6 bits/sym, `18.1 dB` proc gain, `46.9 kbps` net).
    Sf6,
    /// `M = 128` chips/symbol (`128 us`/sym @ 1 MHz BW, 7 bits/sym, `21.1 dB` proc gain, `27.3 kbps` net).
    Sf7,
    /// `M = 256` chips/symbol (`256 us`/sym @ 1 MHz BW, 8 bits/sym, `24.1 dB` proc gain, `15.6 kbps` net).
    Sf8,
    /// `M = 512` chips/symbol (`512 us`/sym @ 1 MHz BW, 9 bits/sym, `27.1 dB` proc gain, `8.8 kbps` net).
    Sf9,
    /// `M = 1024` chips/symbol (`1024 us`/sym @ 1 MHz BW, 10 bits/sym, `30.1 dB` proc gain, `4.9 kbps` net).
    Sf10,
}

impl CssDeepSf {
    /// Number of chips (and FFT bins) per CSS symbol (`32`, `64`, `128`, `256`, `512`, or `1024`).
    #[must_use]
    #[inline]
    pub const fn chips(self) -> usize {
        match self {
            Self::Sf5 => 32,
            Self::Sf6 => 64,
            Self::Sf7 => 128,
            Self::Sf8 => 256,
            Self::Sf9 => 512,
            Self::Sf10 => 1_024,
        }
    }

    /// Number of coded bits carried per CSS symbol (`5`, `6`, `7`, `8`, `9`, or `10`).
    #[must_use]
    #[inline]
    pub const fn bits_per_sym(self) -> usize {
        match self {
            Self::Sf5 => 5,
            Self::Sf6 => 6,
            Self::Sf7 => 7,
            Self::Sf8 => 8,
            Self::Sf9 => 9,
            Self::Sf10 => 10,
        }
    }

    /// Processing gain `10 * log10(M)` in `Q4` (`1/16 dB`) units (`15.1` .. `30.1 dB`).
    #[must_use]
    #[inline]
    pub const fn proc_gain_q4(self) -> i16 {
        match self {
            Self::Sf5 => 241,
            Self::Sf6 => 289,
            Self::Sf7 => 337,
            Self::Sf8 => 385,
            Self::Sf9 => 433,
            Self::Sf10 => 482,
        }
    }

    pub(crate) const fn tx_params(self) -> CssTxParams {
        match self {
            Self::Sf5 => CssTxParams {
                chips: 32,
                sfd_syms: SFD_SYMS,
                df_q2: 21_474_836, // round(2^34 / 800)
            },
            Self::Sf6 => CssTxParams {
                chips: 64,
                sfd_syms: SFD_SYMS,
                df_q2: 10_737_418, // round(2^34 / 1,600)
            },
            Self::Sf7 => CssTxParams {
                chips: 128,
                sfd_syms: SFD_SYMS,
                df_q2: 5_368_709, // round(2^34 / 3,200)
            },
            Self::Sf8 => CssTxParams {
                chips: 256,
                sfd_syms: SFD_SYMS,
                df_q2: 2_684_355, // round(2^34 / 6,400)
            },
            Self::Sf9 => CssTxParams {
                chips: 512,
                sfd_syms: SFD_SYMS,
                df_q2: 1_342_177, // round(2^34 / 12,800)
            },
            Self::Sf10 => CssTxParams {
                chips: 1_024,
                sfd_syms: SFD_SYMS,
                df_q2: 671_089, // round(2^34 / 25,600)
            },
        }
    }
}

/// Profile parameters for [`CssDeepModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CssDeepProfile {
    /// Spreading factor (`Sf8`, `Sf9`, or `Sf10`).
    pub sf: CssDeepSf,
    /// 16-bit network ID (seeds PN9 whitening and filters decoded frames).
    pub net_id: u16,
    /// Fixed implicit FEC block size in wire-frame bytes (`BASE_HDR_LEN + CRC_LEN..=64`).
    /// Both TX and RX must agree on this block size so every bit (including `actual_wlen`)
    /// is protected by `K = 7` `R1/2` soft-decision Viterbi FEC.
    pub block_wire_bytes: u8,
    /// Optional 128-bit CCM key (`None` for cleartext links).
    pub key: Option<LinkKey>,
    /// Board-selected RX FFT pacing policy.
    pub pacing: crate::css::CssRxPacing,
}

impl CssDeepProfile {
    /// Creates a cleartext deep-range CSS+FEC profile with [`crate::css::CssRxPacing::FULL_RATE`].
    #[must_use]
    pub const fn new(sf: CssDeepSf, net_id: u16, block_wire_bytes: u8) -> Self {
        Self {
            sf,
            net_id,
            block_wire_bytes,
            key: None,
            pacing: crate::css::CssRxPacing::FULL_RATE,
        }
    }

    /// Number of uncoded block bytes (`1 + block_wire_bytes`).
    #[must_use]
    #[inline]
    pub const fn block_bytes(self) -> usize {
        (self.block_wire_bytes as usize) + 1
    }

    /// Number of `K = 7` `R1/2` coded bits per block.
    #[must_use]
    #[inline]
    pub const fn coded_bits(self) -> usize {
        CodeRate::R1_2.coded_len(self.block_bytes() * 8)
    }

    /// Number of CSS payload symbols per block.
    #[must_use]
    #[inline]
    pub const fn payload_syms(self) -> usize {
        self.coded_bits().div_ceil(self.sf.bits_per_sym())
    }
}

/// Zero-heap, continuous-phase `40.0 MS/s` streaming DAC modulator for `CSS SF8/SF9/SF10 + FEC`.
pub struct CssDeepTxStream<'a> {
    core: CssChirpTxCore<&'a [u16]>,
}

impl<'a> CssDeepTxStream<'a> {
    /// Creates a streaming `40.0 MS/s` CSS DAC generator for pre-encoded `syms`.
    #[must_use]
    pub fn new(sf: CssDeepSf, syms: &'a [u16], amp: i16) -> Self {
        Self {
            core: CssChirpTxCore::new(sf.tx_params(), syms, amp),
        }
    }
}

impl TxStream for CssDeepTxStream<'_> {
    #[inline]
    fn sample_rate_hz(&self) -> u32 {
        40_000_000
    }

    #[inline]
    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        self.core.next_chunk(out)
    }
}

impl<const RING_CHIPS: usize, const MAX_VITERBI_BITS: usize> TxModem
    for CssDeepModem<RING_CHIPS, MAX_VITERBI_BITS>
{
    type Profile = CssDeepProfile;
    type TxFrame<'a> = &'a [u16];
    type Stream<'a> = CssDeepTxStream<'a>;

    #[inline]
    fn begin_tx<'a>(
        &'a self,
        profile: Self::Profile,
        syms: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a> {
        CssDeepTxStream::new(profile.sf, syms, amp)
    }
}
