//! Negotiated adaptive link controller (`McsPolicy`, `AckMode`, `ChannelPolicy`,
//! `LinkController`), decaying-EWMA channel manager (`AdaptiveChannelManager`),
//! and 16-packet Selective ACK (`SACK`) windows.
//!
//! ## Negotiated MCS Adaptation
//! - Both peers stay synchronized on `current_mcs`.
//! - To step up (`up_streak` clean ACKs with `>= 5 dB` SNR margin above the next tier),
//!   the sender advertises `peer_mcs_hint = target` and commits (`MCS_COMMIT`) only
//!   after the peer echoes agreement in its ACK.
//! - To step down cleanly when SNR drops while the link is alive, either peer requests
//!   `peer_mcs_hint = lower` and commits on ACK; if contact is lost after `max_retries`
//!   timeouts, both peers fall back to the agreed anchor (`min_mcs`).

mod channel;
mod controller;
mod sack;
#[cfg(test)]
mod tests;

pub use channel::{AdaptiveChannelManager, ism_ch_to_khz, khz_to_ism_ch};
pub use controller::{LinkController, LinkNonceError};
pub use sack::{SackRxWindow, SackTxWindow};

use crate::frame::{LinkKey, Mcs};

/// Rate adaptation policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum McsPolicy {
    /// Lock the link to one fixed MCS (zero switching overhead).
    Fixed(Mcs),
    /// Negotiated adaptive rate ladder restricted to the set bits of `mask`
    /// (`bit k` = `MCS k`, `k in 0..=7`). The lowest set bit is the fallback anchor;
    /// the highest set bit is the ceiling.
    Auto {
        /// Non-empty bitmask of permitted MCS tiers (`1 << (mcs as u8)`).
        mask: u8,
    },
}

impl McsPolicy {
    /// Builds a policy from an 8-bit MCS bitmask (`Fixed` if exactly one bit is set,
    /// `Auto { mask }` otherwise; an empty `0` mask falls back to `Mcs::CssSf8`).
    #[must_use]
    pub const fn from_mask(mask: u8) -> Self {
        if mask == 0 {
            Self::Fixed(Mcs::CssSf8)
        } else if mask.is_power_of_two() {
            match Mcs::min_in_mask(mask) {
                Some(m) => Self::Fixed(m),
                None => Self::Fixed(Mcs::CssSf8),
            }
        } else {
            Self::Auto { mask }
        }
    }

    /// Builds a policy covering the inclusive contiguous range `min..=max`.
    #[must_use]
    pub const fn auto_range(min: Mcs, max: Mcs) -> Self {
        Self::from_mask(Mcs::mask_range(min, max))
    }

    /// Returns the non-zero 8-bit bitmask of permitted MCS tiers.
    #[must_use]
    pub const fn mask(self) -> u8 {
        match self {
            Self::Fixed(m) => m.bit(),
            Self::Auto { mask } => {
                if mask == 0 {
                    Mcs::CssSf8.bit()
                } else {
                    mask
                }
            }
        }
    }

    /// Returns `true` if `mcs` is permitted by this policy.
    #[must_use]
    pub const fn allows(self, mcs: Mcs) -> bool {
        (self.mask() & mcs.bit()) != 0
    }

    /// Returns `(min_mcs, max_mcs)` anchor and ceiling for this policy.
    #[must_use]
    pub const fn bounds(self) -> (Mcs, Mcs) {
        let mask = self.mask();
        let min = match Mcs::min_in_mask(mask) {
            Some(m) => m,
            None => Mcs::CssSf8,
        };
        let max = match Mcs::max_in_mask(mask) {
            Some(m) => m,
            None => Mcs::CssSf8,
        };
        (min, max)
    }
}

/// Acknowledgement and reliability mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AckMode {
    /// Unacknowledged fire-and-forget.
    None,
    /// Immediate `< 1 ms` Auto-ACK per frame.
    Immediate,
    /// Selective ACK window (`1..=16` frames per SACK bitmap).
    SackWindow(u8),
}

/// RF channel selection and coexistence policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChannelPolicy {
    /// Fixed RF frequency in kHz (`0 us` scanning overhead).
    Fixed(u32),
    /// Adaptive 83-bin ISM coexistence with CSA switches and rescue `home_ch` (`0..=82`).
    Adaptive {
        /// Rescue / rendezvous 1 MHz ISM channel index (`0..=82` -> `2400..=2482 MHz`).
        home_ch: u8,
        /// Periodic full-band scan cadence in seconds.
        scan_interval_s: u16,
        /// Timed cooldown in seconds before a degraded channel is re-probed.
        cooldown_s: u16,
    },
}

/// Static configuration for an `sdr-link` node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkConfig {
    /// 16-bit network isolation identifier.
    pub net_id: u16,
    /// Local 16-bit node address (`ROOT_ADDR = 0x0000` for coordinator).
    pub node_addr: u16,
    /// Rate adaptation policy (`Fixed` or `Auto`).
    pub mcs_policy: McsPolicy,
    /// Acknowledgement mode.
    pub ack_mode: AckMode,
    /// RF channel policy.
    pub channel_policy: ChannelPolicy,
    /// Maximum TX retries before stepping down or falling back to anchor.
    pub max_retries: u8,
    /// Consecutive clean ACKs with `>= 5 dB` SNR margin required before probing up.
    pub up_streak_threshold: u8,
    /// Optional 128-bit AES-CCM pre-shared key (`None` = cleartext).
    pub key: Option<LinkKey>,
}

impl LinkConfig {
    /// Full 8-tier adaptive `sdr-link` configuration (`MCS 0..=7`, immediate ACK, ch 75 / 2475 MHz).
    #[must_use]
    pub const fn auto_full(net_id: u16, node_addr: u16) -> Self {
        Self {
            net_id,
            node_addr,
            mcs_policy: McsPolicy::auto_range(Mcs::CssSf8, Mcs::Ofdm64Qam),
            ack_mode: AckMode::Immediate,
            channel_policy: ChannelPolicy::Fixed(2_475_000),
            max_retries: 3,
            up_streak_threshold: 5,
            key: None,
        }
    }

    /// 5-tier CSS + MSK adaptive configuration (`MCS 0..=4`, immediate ACK, ch 75 / 2475 MHz).
    #[must_use]
    pub const fn auto_adaptive(net_id: u16, node_addr: u16) -> Self {
        Self {
            net_id,
            node_addr,
            mcs_policy: McsPolicy::auto_range(Mcs::CssSf8, Mcs::Msk4m),
            ack_mode: AckMode::Immediate,
            channel_policy: ChannelPolicy::Fixed(2_475_000),
            max_retries: 3,
            up_streak_threshold: 5,
            key: None,
        }
    }

    /// Fixed-MCS configuration for deterministic bench runs or constrained nodes.
    #[must_use]
    pub const fn fixed(net_id: u16, node_addr: u16, mcs: Mcs, freq_khz: u32) -> Self {
        Self {
            net_id,
            node_addr,
            mcs_policy: McsPolicy::Fixed(mcs),
            ack_mode: AckMode::Immediate,
            channel_policy: ChannelPolicy::Fixed(freq_khz),
            max_retries: 2,
            up_streak_threshold: 5,
            key: None,
        }
    }

    /// Returns the non-zero 8-bit bitmask of permitted MCS tiers (`bit k` = `MCS k`).
    #[must_use]
    pub const fn mcs_mask(&self) -> u8 {
        self.mcs_policy.mask()
    }

    /// Returns `true` if `mcs` is permitted by this config's MCS policy.
    #[must_use]
    pub const fn mcs_allows(&self, mcs: Mcs) -> bool {
        self.mcs_policy.allows(mcs)
    }

    /// Returns `(min_mcs, max_mcs)` anchor and ceiling bounds for this config.
    #[must_use]
    pub const fn mcs_bounds(&self) -> (Mcs, Mcs) {
        self.mcs_policy.bounds()
    }
}
