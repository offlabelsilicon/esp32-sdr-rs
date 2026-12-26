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
    /// Negotiated adaptive rate ladder within `[min, max]`.
    Auto {
        /// Anchor / recovery MCS (`min <= max`).
        min: Mcs,
        /// Highest permitted MCS (up to `Mcs::Ofdm64Qam`).
        max: Mcs,
    },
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
            mcs_policy: McsPolicy::Auto {
                min: Mcs::CssSf8,
                max: Mcs::Ofdm64Qam,
            },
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
            mcs_policy: McsPolicy::Auto {
                min: Mcs::CssSf8,
                max: Mcs::Msk4m,
            },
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

    /// Returns `(min_mcs, max_mcs)` bounds for this config.
    #[must_use]
    pub const fn mcs_bounds(&self) -> (Mcs, Mcs) {
        match self.mcs_policy {
            McsPolicy::Fixed(m) => (m, m),
            McsPolicy::Auto { min, max } => {
                if (min as u8) <= (max as u8) {
                    (min, max)
                } else {
                    (max, min)
                }
            }
        }
    }
}
