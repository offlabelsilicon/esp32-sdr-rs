//! Sub-noise Chirp Spread Spectrum (CSS) PHY for `sdr-link` `MCS 0` (`SF8`, `M = 256`)
//! and `MCS 1` (`SF7`, `M = 128`) at `1.0 MHz` bandwidth (`16.0 MS/s` RX decimated `16x`,
//! `40.0 MS/s` multi-bank circular streaming DAC TX).
//!
//! Implements [`sdr_core::StreamingRxModem`] directly (no energy gate — decodes reliably at
//! `-4` to `-10 dB` below the noise floor) and [`TxModem`] returning a zero-alloc
//! streaming [`CssTxStream`] (`sample_rate_hz() == 40_000_000`).

mod encode;
mod rx;
#[cfg(test)]
mod tests;

pub use crate::css_common::CssRxPacing;
pub use encode::encode_css_symbols;
pub use rx::{CssModem, CssState};

use sdr_core::{TxChunk, TxModem, TxStream};

use crate::css_common::tx::{CssChirpTxCore, CssTxParams};
use crate::frame::{LinkKey, Mcs};

/// Default power-of-two CSS chip ring depth (`16,384` compact `(i8, i8)` chips = `32 KiB`,
/// holding `16.384 ms` = `64` `SF8` symbols or `128` `SF7` symbols).
pub const DEFAULT_CSS_RING_CHIPS: usize = 16_384;

/// Maximum serialized wire frame bytes supported by CSS (`u8` length header `[len, !len]`).
pub const MAX_CSS_WIRE_LEN: usize = 254;

/// Maximum CSS symbols per frame (`ceil((254 + 2) * 8 / 7) = 293` for full-MTU `SF7`).
pub const MAX_CSS_SYMS: usize = 296;

/// Number of SFD down-chirps separating preamble and payload.
pub(crate) const SFD_SYMS: usize = 2;

/// CSS Spreading Factor (`SF7 = MCS 1`, `SF8 = MCS 0`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CssSf {
    /// `MCS 1`: 128 chips/symbol (`128 us`/sym @ 1 MHz BW, 7 bits/sym, `-7 dB` floor).
    Sf7,
    /// `MCS 0`: 256 chips/symbol (`256 us`/sym @ 1 MHz BW, 8 bits/sym, `-10 dB` floor).
    Sf8,
}

impl CssSf {
    /// Number of chips (and FFT bins) per CSS symbol (`128` or `256`).
    #[must_use]
    #[inline]
    pub const fn chips(self) -> usize {
        match self {
            Self::Sf7 => 128,
            Self::Sf8 => 256,
        }
    }

    /// Number of payload bits encoded per CSS symbol (`7` or `8`).
    #[must_use]
    #[inline]
    pub const fn bits_per_sym(self) -> usize {
        match self {
            Self::Sf7 => 7,
            Self::Sf8 => 8,
        }
    }

    /// Corresponding `sdr-link` [`Mcs`] tier.
    #[must_use]
    #[inline]
    pub const fn mcs(self) -> Mcs {
        match self {
            Self::Sf7 => Mcs::CssSf7,
            Self::Sf8 => Mcs::CssSf8,
        }
    }

    /// Processing gain `10 * log10(M)` in `Q4` (`1/16 dB`) units (`21.1 dB` / `24.1 dB`).
    #[must_use]
    #[inline]
    pub(crate) const fn proc_gain_q4(self) -> i16 {
        match self {
            Self::Sf7 => 337,
            Self::Sf8 => 385,
        }
    }

    pub(crate) const fn tx_params(self) -> CssTxParams {
        match self {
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
        }
    }
}

/// Profile parameters for [`CssModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CssProfile {
    /// Spreading factor (`Sf7` = MCS 1, `Sf8` = MCS 0).
    pub sf: CssSf,
    /// 16-bit network ID (seeds PN9 whitening and filters decoded frames).
    pub net_id: u16,
    /// Optional 128-bit CCM key (`None` for cleartext links).
    pub key: Option<LinkKey>,
    /// Board-selected RX FFT pacing policy.
    pub pacing: CssRxPacing,
}

impl CssProfile {
    /// Creates a cleartext CSS profile for `sf` and `net_id` with [`CssRxPacing::FULL_RATE`].
    #[must_use]
    pub const fn new(sf: CssSf, net_id: u16) -> Self {
        Self {
            sf,
            net_id,
            key: None,
            pacing: CssRxPacing::FULL_RATE,
        }
    }
}

/// Zero-heap, continuous-phase `40.0 MS/s` streaming DAC CSS modulator (`TxStream`).
///
/// Streams `12` preamble up-chirps + `2` SFD down-chirps + `payload_syms` across
/// arbitrary DMA bank boundaries using `8x` zero-order hold (`5.0 MS/s` phase step).
pub struct CssTxStream<'a> {
    core: CssChirpTxCore<&'a [u8]>,
}

impl<'a> CssTxStream<'a> {
    /// Creates a streaming `40.0 MS/s` CSS DAC generator for pre-encoded `syms`.
    #[must_use]
    pub fn new(sf: CssSf, syms: &'a [u8], amp: i16) -> Self {
        Self {
            core: CssChirpTxCore::new(sf.tx_params(), syms, amp),
        }
    }
}

impl TxStream for CssTxStream<'_> {
    #[inline]
    fn sample_rate_hz(&self) -> u32 {
        40_000_000
    }

    #[inline]
    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        self.core.next_chunk(out)
    }
}

impl<const RING_CHIPS: usize> TxModem for CssModem<RING_CHIPS> {
    type Profile = CssProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = CssTxStream<'a>;

    #[inline]
    fn begin_tx<'a>(
        &'a self,
        profile: Self::Profile,
        syms: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a> {
        CssTxStream::new(profile.sf, syms, amp)
    }
}
