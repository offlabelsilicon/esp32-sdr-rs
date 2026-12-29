//! Unified `sdr-link` wire frame format (all multi-byte fields Little-Endian),
//! MCS definitions (`MCS 0..=7`), optional CSA/epoch extensions, [`LinkKey`],
//! and `net_id`-seeded PN9 whitening.
//!
//! ## Wire Layout
//! Every frame across CSS, MSK, and OFDM shares one byte layout:
//! ```text
//! [base header: 12 B][optional CSA: 2 B][optional epoch: 4 B][payload: 0..=995 B][optional MIC: 8 B][CRC-16: 2 B]
//! ```
//! The protocol ceiling is `1,023` wire bytes (`10`-bit PHY length field carried in OFDM
//! `SIG` and 2-byte MSK air headers; CSS tiers cap at `254 B`). The 10-bit `payload_len`
//! fits inside the existing 12-byte base header (low 8 bits in byte 11, high 2 bits in
//! `mcs_ctrl` byte 3 bits `1..0`). Higher layers control active per-MCS frame sizes via
//! compile-time capacity and runtime air-time budgets ([`Mcs::max_payload_for_budget`]).
//! When `FrameFlags::ENC` is set, the entire cleartext header (including any CSA and epoch
//! extensions) is authenticated as RFC 3610 AES-128-CCM Additional Authenticated Data (AAD),
//! while the payload is encrypted in place and protected by an 8-byte MIC.

use sdr_core::dsp::crc16_ccitt_bytes;
use sdr_core::{DspAccel, ScalarDsp};

/// Protocol version encoded in `ver_flags` bits `7..6` (`0b01`).
pub const WIRE_VERSION: u8 = 0b01;

/// Base cleartext header size in bytes (without optional CSA/epoch extensions).
pub const BASE_HDR_LEN: usize = 12;

/// Optional AES-128-CCM MIC length in bytes (64-bit forgery resistance).
pub const MIC_LEN: usize = 8;

/// Trailing CRC-16-CCITT length in bytes (Little-Endian).
pub const CRC_LEN: usize = 2;

/// Maximum serialized wire frame length (`10`-bit PHY ceiling = `1,023 B`).
pub const MAX_WIRE_LEN: usize = 1_023;

/// Maximum user payload length in bytes per frame (`1,023 - (12 base + 2 CSA + 4 epoch + 8 MIC + 2 CRC) = 995 B`).
pub const MAX_PAYLOAD: usize = MAX_WIRE_LEN - (BASE_HDR_LEN + 2 + 4 + MIC_LEN + CRC_LEN);

const _: () = assert!(
    MAX_WIRE_LEN < (1 << 10),
    "MAX_WIRE_LEN must fit in 10-bit PHY length headers"
);

/// Broadcast destination address (`0xFFFF`).
pub const BROADCAST_ADDR: u16 = 0xFFFF;

/// Root / coordinator default address (`0x0000`).
pub const ROOT_ADDR: u16 = 0x0000;

/// Sentinel `rx_snr_db` indicating unknown peer SNR (`0x7F`).
pub const SNR_UNKNOWN: i8 = i8::MAX;

/// 128-bit pre-shared AES-128-CCM link key with redacted [`core::fmt::Debug`] formatting.
///
/// Wrapping the raw 16-byte array prevents accidental key disclosure when logging
/// link configurations or PHY profiles.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct LinkKey([u8; 16]);

impl LinkKey {
    /// Creates a new [`LinkKey`] from raw 128-bit key bytes.
    #[must_use]
    #[inline]
    pub const fn new(bytes: [u8; 16]) -> Self {
        Self(bytes)
    }

    /// Returns a reference to the underlying 16-byte key material.
    #[must_use]
    #[inline]
    pub const fn as_bytes(&self) -> &[u8; 16] {
        &self.0
    }
}

impl From<[u8; 16]> for LinkKey {
    #[inline]
    fn from(bytes: [u8; 16]) -> Self {
        Self(bytes)
    }
}

impl core::fmt::Debug for LinkKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("LinkKey([REDACTED])")
    }
}

/// Modulation & Coding Scheme (`MCS 0..=7`) spanning sub-noise CSS, MSK, and 64-pt OFDM.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Mcs {
    /// `MCS 0`: CSS SF8 (`1 MHz` BW, `256` chips/sym, `-10 dB` sub-noise floor, ~25 kbps).
    CssSf8 = 0,
    /// `MCS 1`: CSS SF7 (`1 MHz` BW, `128` chips/sym, `-7 dB` sub-noise floor, ~50 kbps).
    CssSf7 = 1,
    /// `MCS 2`: `1 Mbps` MSK + `K=7` R1/2 soft Viterbi (`500 kbps` net, `+4 dB` SNR).
    Msk1mFec = 2,
    /// `MCS 3`: `2 Mbps` `±500 kHz` MSK (`2.0 Mbps`, `+9 dB` SNR, `< 1 ms` RTT).
    Msk2m = 3,
    /// `MCS 4`: `4 Mbps` `±1.0 MHz` MSK (`4.0 Mbps`, `+13 dB` SNR).
    Msk4m = 4,
    /// `MCS 5`: 64-pt OFDM QPSK R1/2 (`4.8 Mbps` PHY).
    OfdmQpsk = 5,
    /// `MCS 6`: 64-pt OFDM 16-QAM R1/2 (`9.6 Mbps` PHY).
    Ofdm16Qam = 6,
    /// `MCS 7`: 64-pt OFDM 64-QAM R2/3 (`14.4 Mbps` PHY).
    Ofdm64Qam = 7,
}

impl Mcs {
    /// Bitmask enabling all 8 MCS tiers (`MCS 0..=7`).
    pub const MASK_ALL: u8 = 0xFF;

    /// Default packet-radio bitmask (`MCS 2,3,5,6,7`: `MSK-1M-FEC`, `MSK-2M`, and
    /// coded `OFDM QPSK/16QAM/64QAM`, skipping uncoded `MSK-4M`).
    pub const MASK_PACKET_DEFAULT: u8 = Self::Msk1mFec.bit()
        | Self::Msk2m.bit()
        | Self::OfdmQpsk.bit()
        | Self::Ofdm16Qam.bit()
        | Self::Ofdm64Qam.bit();

    /// Low-latency constant-envelope MSK bitmask (`MCS 2,3,4`: tops out at `MSK-4M`).
    pub const MASK_LOW_LATENCY_MSK: u8 =
        Self::Msk1mFec.bit() | Self::Msk2m.bit() | Self::Msk4m.bit();

    /// Decodes a 3-bit wire MCS index (`0..=7`).
    #[must_use]
    pub const fn from_u8(v: u8) -> Self {
        match v & 7 {
            0 => Self::CssSf8,
            1 => Self::CssSf7,
            2 => Self::Msk1mFec,
            3 => Self::Msk2m,
            4 => Self::Msk4m,
            5 => Self::OfdmQpsk,
            6 => Self::Ofdm16Qam,
            _ => Self::Ofdm64Qam,
        }
    }

    /// Returns the wire index (`0..=7`).
    #[must_use]
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    /// Returns the single-bit mask (`1 << (self as u8)`) for this MCS tier.
    #[must_use]
    pub const fn bit(self) -> u8 {
        1u8 << (self as u8)
    }

    /// Returns an inclusive bitmask covering all tiers in `min..=max` (swapping if `min > max`).
    #[must_use]
    pub const fn mask_range(min: Self, max: Self) -> u8 {
        let (lo, hi) = if (min as u8) <= (max as u8) {
            (min as u8, max as u8)
        } else {
            (max as u8, min as u8)
        };
        (((1u16 << (hi - lo + 1)) - 1) as u8) << lo
    }

    /// Lowest enabled MCS tier in `mask`, or `None` if `mask == 0`.
    #[must_use]
    pub const fn min_in_mask(mask: u8) -> Option<Self> {
        if mask == 0 {
            None
        } else {
            Some(Self::from_u8(mask.trailing_zeros() as u8))
        }
    }

    /// Highest enabled MCS tier in `mask`, or `None` if `mask == 0`.
    #[must_use]
    pub const fn max_in_mask(mask: u8) -> Option<Self> {
        if mask == 0 {
            None
        } else {
            Some(Self::from_u8(7 - mask.leading_zeros() as u8))
        }
    }

    /// Next lower enabled MCS tier in `mask`, if any.
    #[must_use]
    pub const fn step_down_in_mask(self, mask: u8) -> Option<Self> {
        let cur = self as u8;
        if cur == 0 {
            return None;
        }
        let below = mask & ((1u8 << cur) - 1);
        Self::max_in_mask(below)
    }

    /// Next higher enabled MCS tier in `mask`, if any.
    #[must_use]
    pub const fn step_up_in_mask(self, mask: u8) -> Option<Self> {
        let cur = self as u8;
        if cur >= 7 {
            return None;
        }
        let above = mask & !((1u8 << (cur + 1)) - 1);
        Self::min_in_mask(above)
    }

    /// Clamps `self` to a tier permitted by `mask`: returns `self` if enabled, else the
    /// highest enabled tier below `self`, else the lowest enabled tier in `mask`.
    #[must_use]
    pub const fn clamp_to_mask(self, mask: u8) -> Self {
        if (mask & self.bit()) != 0 {
            self
        } else if let Some(lower) = self.step_down_in_mask(mask) {
            lower
        } else if let Some(min) = Self::min_in_mask(mask) {
            min
        } else {
            self
        }
    }

    /// Returns `true` for sub-noise CSS tiers (`MCS 0` / `MCS 1`).
    #[must_use]
    pub const fn is_css(self) -> bool {
        matches!(self, Self::CssSf8 | Self::CssSf7)
    }

    /// Returns `true` for constant-envelope MSK tiers (`MCS 2..=4`).
    #[must_use]
    pub const fn is_msk(self) -> bool {
        matches!(self, Self::Msk1mFec | Self::Msk2m | Self::Msk4m)
    }

    /// Returns `true` for 64-pt OFDM tiers (`MCS 5..=7`).
    #[must_use]
    pub const fn is_ofdm(self) -> bool {
        matches!(self, Self::OfdmQpsk | Self::Ofdm16Qam | Self::Ofdm64Qam)
    }

    /// Minimum operational SNR in whole dB for reliable decode at this MCS.
    #[must_use]
    pub const fn min_snr_db(self) -> i8 {
        match self {
            Self::CssSf8 => -10,
            Self::CssSf7 => -7,
            Self::Msk1mFec => 4,
            Self::Msk2m => 9,
            Self::Msk4m => 14,
            Self::OfdmQpsk => 12,
            Self::Ofdm16Qam => 16,
            Self::Ofdm64Qam => 18,
        }
    }

    /// Next lower MCS step within `[min, max]`, if any.
    #[must_use]
    pub const fn step_down(self, min: Self) -> Option<Self> {
        let cur = self as u8;
        let lo = min as u8;
        if cur > lo {
            Some(Self::from_u8(cur - 1))
        } else {
            None
        }
    }

    /// Next higher MCS step within `[min, max]`, if any.
    #[must_use]
    pub const fn step_up(self, max: Self) -> Option<Self> {
        let cur = self as u8;
        let hi = max as u8;
        if cur < hi {
            Some(Self::from_u8(cur + 1))
        } else {
            None
        }
    }

    /// Short human-readable label for telemetry output.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::CssSf8 => "CSS-SF8",
            Self::CssSf7 => "CSS-SF7",
            Self::Msk1mFec => "MSK-1M-FEC",
            Self::Msk2m => "MSK-2M",
            Self::Msk4m => "MSK-4M",
            Self::OfdmQpsk => "OFDM-QPSK",
            Self::Ofdm16Qam => "OFDM-16QAM",
            Self::Ofdm64Qam => "OFDM-64QAM",
        }
    }

    /// Approximate physical on-air duration in microseconds for a serialized wire frame
    /// of `wire_len` bytes (including preamble, sync/SFD, and FEC tail).
    #[must_use]
    pub const fn frame_airtime_us(self, wire_len: usize) -> u32 {
        match self {
            // 8 preamble + 2 SFD + (2 hdr + wire_len) symbols @ 256 us/sym (1 MS/s).
            Self::CssSf8 => ((10 + wire_len + 2) * 256) as u32,
            // 8 preamble + 2 SFD + ceil((wire_len + 2) * 8 / 7) symbols @ 128 us/sym.
            Self::CssSf7 => ((10 + ((wire_len + 2) * 8).div_ceil(7)) * 128) as u32,
            // 10 B preamble/sync/len + K=7 R1/2 coded wire + tail @ 8 us/byte (1 Mbps).
            Self::Msk1mFec => ((10 + wire_len * 2 + 2) * 8) as u32,
            // 10 B preamble/sync/len + wire @ 4 us/byte (2 Mbps).
            Self::Msk2m => ((10 + wire_len) * 4) as u32,
            // 10 B preamble/sync/len + wire @ 2 us/byte (4 Mbps).
            Self::Msk4m => ((10 + wire_len) * 2) as u32,
            // 70 us (2 STF + 4 LTF + 1 SIG) + 10 us/data sym @ 8 MS/s (48 / 96 / 192 data bits/sym).
            Self::OfdmQpsk => (70 + (wire_len * 8 + 22).div_ceil(48) * 10) as u32,
            Self::Ofdm16Qam => (70 + (wire_len * 8 + 22).div_ceil(96) * 10) as u32,
            Self::Ofdm64Qam => (70 + (wire_len * 8 + 22).div_ceil(192) * 10) as u32,
        }
    }

    /// Physical round-trip ACK timeout in milliseconds for an encrypted frame carrying
    /// `payload_len` bytes, derived from TX/ACK air times plus single-core demod/encode
    /// turnaround and a 2x margin.
    #[must_use]
    pub const fn ack_timeout_ms(self, payload_len: usize) -> u32 {
        let data_wire = BASE_HDR_LEN + 6 + payload_len + MIC_LEN + CRC_LEN;
        let ack_wire = BASE_HDR_LEN + 4 + 2 + MIC_LEN + CRC_LEN;
        let air_us = self.frame_airtime_us(data_wire) + self.frame_airtime_us(ack_wire);
        // Demod + Viterbi + AES-CCM + ACK modulate turnaround budget scaled by payload length.
        let p = payload_len as u32;
        let turn_us: u32 = match self {
            Self::CssSf8 => 6_000 + p.saturating_mul(16),
            Self::CssSf7 => 4_000 + p.saturating_mul(12),
            Self::Msk1mFec => 3_500 + p.saturating_mul(18),
            Self::OfdmQpsk | Self::Ofdm16Qam | Self::Ofdm64Qam => 4_500 + p.saturating_mul(12),
            Self::Msk2m => 2_500 + p.saturating_mul(12),
            Self::Msk4m => 2_000 + p.saturating_mul(6),
        };
        let total_ms = (air_us + turn_us).saturating_mul(2).div_ceil(1_000);
        if total_ms < 6 { 6 } else { total_ms }
    }

    /// Minimum inter-frame gap in microseconds needed by a single-core receiver to
    /// demodulate and decrypt one burst of `payload_len` bytes before the next burst
    /// arrives during a back-to-back SACK window.
    #[must_use]
    pub const fn single_core_ifg_us(self, payload_len: usize) -> u32 {
        let wire = BASE_HDR_LEN + 4 + payload_len + MIC_LEN + CRC_LEN;
        let air = self.frame_airtime_us(wire);
        match self {
            Self::OfdmQpsk | Self::Ofdm16Qam | Self::Ofdm64Qam => 2_200 + air,
            Self::Msk1mFec => 1_800 + air,
            Self::Msk2m | Self::Msk4m => 500 + air,
            Self::CssSf7 | Self::CssSf8 => 1_000,
        }
    }

    /// Physical SACK wait timeout in milliseconds after transmitting the final frame of a
    /// burst window (derived from `ack_timeout_ms` plus burst-tail settle).
    #[must_use]
    pub const fn sack_timeout_ms(self, payload_len: usize) -> u32 {
        self.ack_timeout_ms(payload_len).saturating_mul(2)
    }

    /// Native RX decimation ratio from `16.0 MS/s` baseband for this MCS tier.
    #[must_use]
    #[inline]
    pub const fn rx_decim(self) -> usize {
        match self {
            Self::CssSf8 | Self::CssSf7 => 16,
            Self::Msk1mFec => 4,
            Self::Msk2m | Self::OfdmQpsk | Self::Ofdm16Qam | Self::Ofdm64Qam => 2,
            Self::Msk4m => 1,
        }
    }

    /// Maximum wire frame length (in bytes) whose physical on-air duration fits within
    /// `max_airtime_us` microseconds (exact inverse of [`Self::frame_airtime_us`], bounded
    /// by the PHY's wire ceiling).
    #[must_use]
    pub const fn max_wire_for_airtime(self, max_airtime_us: u32) -> usize {
        let phy_cap = if self.is_css() { 254 } else { MAX_WIRE_LEN };
        let raw = match self {
            Self::CssSf8 => {
                let syms = (max_airtime_us / 256) as usize;
                syms.saturating_sub(12)
            }
            Self::CssSf7 => {
                let syms = (max_airtime_us / 128) as usize;
                let data_syms = syms.saturating_sub(10);
                ((data_syms * 7) / 8).saturating_sub(2)
            }
            Self::Msk1mFec => {
                let air_bytes = (max_airtime_us / 8) as usize;
                air_bytes.saturating_sub(16) / 2
            }
            Self::Msk2m => {
                let air_bytes = (max_airtime_us / 4) as usize;
                air_bytes.saturating_sub(11)
            }
            Self::Msk4m => {
                let air_bytes = (max_airtime_us / 2) as usize;
                air_bytes.saturating_sub(11)
            }
            Self::OfdmQpsk => {
                let data_syms = (max_airtime_us.saturating_sub(70) / 10) as usize;
                (data_syms * 48).saturating_sub(22) / 8
            }
            Self::Ofdm16Qam => {
                let data_syms = (max_airtime_us.saturating_sub(70) / 10) as usize;
                (data_syms * 96).saturating_sub(22) / 8
            }
            Self::Ofdm64Qam => {
                let data_syms = (max_airtime_us.saturating_sub(70) / 10) as usize;
                (data_syms * 192).saturating_sub(22) / 8
            }
        };
        if raw > phy_cap { phy_cap } else { raw }
    }

    /// Derives the maximum safe user payload length (bytes) for this MCS given a runtime
    /// `max_airtime_us` budget (`0` = uncapped by airtime), a static/caller `max_wire_cap`,
    /// and header/crypto flags (`encrypted`, `with_csa`).
    #[must_use]
    pub const fn max_payload_for_budget(
        self,
        max_airtime_us: u32,
        max_wire_cap: usize,
        encrypted: bool,
        with_csa: bool,
    ) -> usize {
        let phy_cap = if self.is_css() { 254 } else { MAX_WIRE_LEN };
        let cap = if max_wire_cap < phy_cap {
            max_wire_cap
        } else {
            phy_cap
        };
        let wire_lim = if max_airtime_us == 0 {
            cap
        } else {
            let by_air = self.max_wire_for_airtime(max_airtime_us);
            if by_air < cap { by_air } else { cap }
        };
        let overhead = BASE_HDR_LEN
            + if with_csa { 2 } else { 0 }
            + if encrypted { 4 + MIC_LEN } else { 0 }
            + CRC_LEN;
        wire_lim.saturating_sub(overhead)
    }
}

/// Bitflags carried in `ver_flags` bits `5..0`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FrameFlags(pub u8);

impl FrameFlags {
    /// Immediate ACK frame (`payload_len == 2`, `payload = acked_seq: u16 LE`).
    pub const ACK: u8 = 1 << 5;
    /// Selective ACK frame (`payload_len == 4`, `payload = [base_seq: u16 LE, bitmap: u16 LE]`).
    pub const SACK: u8 = 1 << 4;
    /// Encrypted + authenticated via RFC 3610 AES-128-CCM (`epoch: u32 LE` + 8-byte MIC).
    pub const ENC: u8 = 1 << 3;
    /// Channel Switch Announcement (`[ch_next: u8, csa_count: u8]` header extension).
    pub const CSA: u8 = 1 << 2;
    /// Commits a negotiated MCS switch to `peer_mcs_hint`.
    pub const MCS_COMMIT: u8 = 1 << 1;
    /// On DATA frames: more fragments follow in a SACK window burst.
    pub const FRAG: u8 = 1 << 0;
    /// On ACK / SACK frames: Reverse Direction Grant (`MORE_DATA`) signaling that the
    /// responder has queued reverse DATA to transmit immediately after this reply so the
    /// peer yields for one bounded reverse TXOP instead of colliding half-duplex.
    pub const MORE_DATA: u8 = 1 << 0;

    /// Returns `true` if all bits in `mask` are set.
    #[must_use]
    #[inline]
    pub const fn has(self, mask: u8) -> bool {
        (self.0 & mask) == mask
    }

    /// Returns the RFC 3610 CCM `frame_type` nonce discriminator (`0=DATA, 1=ACK, 2=SACK`).
    #[must_use]
    #[inline]
    pub const fn ccm_frame_type(self) -> u8 {
        if self.has(Self::SACK) {
            2
        } else if self.has(Self::ACK) {
            1
        } else {
            0
        }
    }
}

/// Optional 2-byte Channel Switch Announcement header extension (`flags.CSA == 1`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CsaExt {
    /// Target 1 MHz ISM channel index (`0..=82` -> `2400..=2482 MHz`).
    pub ch_next: u8,
    /// Countdown in frames until both peers retune to `ch_next`.
    pub csa_count: u8,
}

/// Decoded cleartext `sdr-link` header (base 12 bytes + optional CSA & epoch).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkHeader {
    /// 16-bit network isolation identifier (also seeds PN9 whitening).
    pub net_id: u16,
    /// Protocol flags (`ACK`, `SACK`, `ENC`, `CSA`, `MCS_COMMIT`, `FRAG`).
    pub flags: FrameFlags,
    /// MCS used to transmit this frame.
    pub current_mcs: Mcs,
    /// Sender's recommended/requested MCS for the peer.
    pub peer_mcs_hint: Mcs,
    /// 16-bit source node address.
    pub src_addr: u16,
    /// 16-bit destination node address.
    pub dst_addr: u16,
    /// Sender's own strictly monotonic TX sequence number (never echoes peer's seq).
    pub seq: u16,
    /// Sender's last measured SNR from peer in dB (`SNR_UNKNOWN` if unavailable).
    pub rx_snr_db: i8,
    /// Payload length in bytes (`0..=MAX_PAYLOAD`, excluding extensions, MIC, and CRC).
    pub payload_len: u16,
    /// Optional 2-byte CSA extension (`Some` iff `flags.CSA` is set).
    pub csa: Option<CsaExt>,
    /// Optional 4-byte monotonic session/reboot epoch (`Some` iff `flags.ENC` is set).
    pub epoch: Option<u32>,
}

impl LinkHeader {
    /// Serialized cleartext header length (`12`, `14`, `16`, or `18` bytes; also CCM AAD length).
    ///
    /// Matches [`encode_frame_with`] and [`decode_frame_with`]: the 4-byte epoch extension
    /// is only serialized when both `FrameFlags::ENC` and `self.epoch` are present.
    #[must_use]
    pub const fn aad_len(&self) -> usize {
        BASE_HDR_LEN
            + if self.csa.is_some() { 2 } else { 0 }
            + if self.flags.has(FrameFlags::ENC) && self.epoch.is_some() {
                4
            } else {
                0
            }
    }

    /// Builds the 13-byte RFC 3610 AES-128-CCM nonce (`L = 2`):
    /// `[net_id:u16][src_addr:u16][dst_addr:u16][epoch:u32][seq:u16][frame_type:u8]`.
    #[must_use]
    pub fn ccm_nonce(&self) -> [u8; 13] {
        let mut nonce = [0u8; 13];
        nonce[0..2].copy_from_slice(&self.net_id.to_le_bytes());
        nonce[2..4].copy_from_slice(&self.src_addr.to_le_bytes());
        nonce[4..6].copy_from_slice(&self.dst_addr.to_le_bytes());
        nonce[6..10].copy_from_slice(&self.epoch.unwrap_or(0).to_le_bytes());
        nonce[10..12].copy_from_slice(&self.seq.to_le_bytes());
        nonce[12] = self.flags.ccm_frame_type();
        nonce
    }
}

/// Decoded `sdr-link` frame with fixed-size inline payload storage (zero heap).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkFrame {
    /// Decoded frame header.
    pub hdr: LinkHeader,
    /// Plaintext payload buffer (valid slice is `&payload[..hdr.payload_len as usize]`).
    pub payload: [u8; MAX_PAYLOAD],
}

impl LinkFrame {
    /// Creates a zero-initialized placeholder frame suitable for in-place decoding
    /// via [`decode_frame_into_with`] without returning a `1 KiB` frame by value.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            hdr: LinkHeader {
                net_id: 0,
                flags: FrameFlags(0),
                current_mcs: Mcs::CssSf8,
                peer_mcs_hint: Mcs::CssSf8,
                src_addr: 0,
                dst_addr: 0,
                seq: 0,
                rx_snr_db: SNR_UNKNOWN,
                payload_len: 0,
                csa: None,
                epoch: None,
            },
            payload: [0; MAX_PAYLOAD],
        }
    }

    /// Returns the valid payload slice.
    #[must_use]
    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.hdr.payload_len)]
    }

    /// Parses an immediate ACK's `acked_seq` (`flags.ACK && !flags.SACK && payload_len == 2`).
    #[must_use]
    pub fn acked_seq(&self) -> Option<u16> {
        if self.hdr.flags.has(FrameFlags::ACK)
            && !self.hdr.flags.has(FrameFlags::SACK)
            && self.hdr.payload_len == 2
        {
            Some(u16::from_le_bytes([self.payload[0], self.payload[1]]))
        } else {
            None
        }
    }

    /// Parses a SACK frame's `(base_seq, bitmap)` (`flags.SACK && payload_len == 4`).
    #[must_use]
    pub fn sack_window(&self) -> Option<(u16, u16)> {
        if self.hdr.flags.has(FrameFlags::SACK) && self.hdr.payload_len == 4 {
            let base = u16::from_le_bytes([self.payload[0], self.payload[1]]);
            let bmp = u16::from_le_bytes([self.payload[2], self.payload[3]]);
            Some((base, bmp))
        } else {
            None
        }
    }
}

/// Errors returned during frame serialization or parsing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    /// Payload exceeds [`MAX_PAYLOAD`] or destination buffer is too small.
    BufferTooSmall,
    /// Wire frame too short or inconsistent length.
    Truncated,
    /// Unsupported protocol version in `ver_flags` bits `7..6`.
    BadVersion,
    /// Trailing CRC-16-CCITT mismatch.
    BadCrc,
    /// Frame has `ENC=1` but no key / `crypto-ccm` feature enabled, or MIC failed.
    AuthFailed,
}

/// Applies a `net_id`-seeded PN9 whitening stream (`x^9 + x^5 + 1`) in place.
///
/// Whitening XORs the frame with a pseudo-random sequence so long runs of zeros or
/// ones cannot bias DC tracking or clock recovery on MSK/CSS, while seeding the LFSR
/// with `net_id` isolates co-located networks.
pub fn pn9_xor_seeded(net_id: u16, data: &mut [u8]) {
    let mut lfsr: u16 = ((net_id ^ 0x01FF) & 0x01FF).max(1);
    for byte in data.iter_mut() {
        *byte ^= (lfsr & 0xFF) as u8;
        let lo4 = (lfsr ^ (lfsr >> 5)) & 0x0F;
        let hi4 = ((lfsr >> 4) ^ lo4) & 0x0F;
        lfsr = (lfsr >> 8) | (lo4 << 1) | (hi4 << 5);
    }
}

/// Serializes `hdr` and `payload` into `out` using hardware-accelerated AES-128-CCM via `accel`.
///
/// # Errors
/// Returns [`FrameError::BufferTooSmall`] if `payload` exceeds [`MAX_PAYLOAD`] or `out`
/// is too small, or [`FrameError::AuthFailed`] if encryption is requested without a key,
/// epoch, or `crypto-ccm` support.
pub fn encode_frame_with<A: DspAccel>(
    accel: A,
    hdr: &LinkHeader,
    payload: &[u8],
    key: Option<&LinkKey>,
    out: &mut [u8],
) -> Result<usize, FrameError> {
    if payload.len() > MAX_PAYLOAD {
        return Err(FrameError::BufferTooSmall);
    }
    let has_csa = hdr.csa.is_some();
    let has_enc = hdr.flags.has(FrameFlags::ENC);
    if has_enc && (hdr.epoch.is_none() || key.is_none()) {
        return Err(FrameError::AuthFailed);
    }

    let mut flags = hdr.flags.0 & 0x3F;
    if has_csa {
        flags |= FrameFlags::CSA;
    } else {
        flags &= !FrameFlags::CSA;
    }

    let aad_len = BASE_HDR_LEN + if has_csa { 2 } else { 0 } + if has_enc { 4 } else { 0 };
    let total_len = aad_len + payload.len() + if has_enc { MIC_LEN } else { 0 } + CRC_LEN;
    if out.len() < total_len {
        return Err(FrameError::BufferTooSmall);
    }

    let plen_u16 = payload.len() as u16;
    out[0..2].copy_from_slice(&hdr.net_id.to_le_bytes());
    out[2] = (WIRE_VERSION << 6) | flags;
    out[3] = ((hdr.current_mcs.as_u8() & 7) << 5)
        | ((hdr.peer_mcs_hint.as_u8() & 7) << 2)
        | (((plen_u16 >> 8) as u8) & 0x03);
    out[4..6].copy_from_slice(&hdr.src_addr.to_le_bytes());
    out[6..8].copy_from_slice(&hdr.dst_addr.to_le_bytes());
    out[8..10].copy_from_slice(&hdr.seq.to_le_bytes());
    out[10] = hdr.rx_snr_db as u8;
    out[11] = (plen_u16 & 0xFF) as u8;

    let mut pos = BASE_HDR_LEN;
    if let Some(csa) = hdr.csa {
        out[pos] = csa.ch_next;
        out[pos + 1] = csa.csa_count;
        pos += 2;
    }
    if has_enc {
        out[pos..pos + 4].copy_from_slice(&hdr.epoch.unwrap_or(0).to_le_bytes());
        pos += 4;
    }
    debug_assert_eq!(pos, aad_len);

    out[pos..pos + payload.len()].copy_from_slice(payload);
    if has_enc {
        #[cfg(feature = "crypto-ccm")]
        {
            let k = key.ok_or(FrameError::AuthFailed)?;
            let mut hdr_copy = *hdr;
            hdr_copy.flags = FrameFlags(flags);
            hdr_copy.payload_len = plen_u16;
            let nonce = hdr_copy.ccm_nonce();
            let (aad_slice, body_and_mic) = out[..total_len - CRC_LEN].split_at_mut(aad_len);
            let (ct, mic) = body_and_mic.split_at_mut(payload.len());
            let tag = crate::crypto::ccm_encrypt_in_place_with(
                accel,
                k.as_bytes(),
                &nonce,
                aad_slice,
                ct,
            )
            .ok_or(FrameError::AuthFailed)?;
            mic.copy_from_slice(&tag);
        }
        #[cfg(not(feature = "crypto-ccm"))]
        {
            let _ = (accel, key);
            return Err(FrameError::AuthFailed);
        }
    }

    let crc_off = total_len - CRC_LEN;
    let crc = crc16_ccitt_bytes(&out[..crc_off]);
    out[crc_off..total_len].copy_from_slice(&crc.to_le_bytes());
    Ok(total_len)
}

/// Serializes `hdr` and `payload` into `out` (with optional AES-128-CCM sealing
/// when `hdr.flags.has(FrameFlags::ENC)` and feature `crypto-ccm` is enabled)
/// plus the trailing Little-Endian CRC-16-CCITT. Returns total wire byte length.
///
/// # Errors
/// Returns [`FrameError::BufferTooSmall`] if `payload` exceeds [`MAX_PAYLOAD`]
/// or `out` cannot hold the frame, or [`FrameError::AuthFailed`] if `ENC=1` is
/// requested without a valid key or `crypto-ccm` feature.
#[inline]
pub fn encode_frame(
    hdr: &LinkHeader,
    payload: &[u8],
    key: Option<&LinkKey>,
    out: &mut [u8],
) -> Result<usize, FrameError> {
    encode_frame_with(ScalarDsp, hdr, payload, key, out)
}

/// Zero-copy wire frame parser writing decrypted plaintext directly into `payload_out`.
///
/// Preferred on tight-stack embedded targets so callers can size their own receive
/// buffers without allocating a full [`MAX_PAYLOAD`]-byte [`LinkFrame`] on the stack.
///
/// # Errors
/// Returns [`FrameError`] on truncation, buffer overflow, CRC mismatch, bad version,
/// or CCM auth failure.
pub fn decode_frame_into_with<A: DspAccel>(
    accel: A,
    wire: &[u8],
    key: Option<&LinkKey>,
    payload_out: &mut [u8],
) -> Result<(LinkHeader, usize), FrameError> {
    if wire.len() < BASE_HDR_LEN + CRC_LEN || wire.len() > MAX_WIRE_LEN {
        return Err(FrameError::Truncated);
    }

    let crc_off = wire.len() - CRC_LEN;
    let got_crc = u16::from_le_bytes([wire[crc_off], wire[crc_off + 1]]);
    let calc_crc = crc16_ccitt_bytes(&wire[..crc_off]);
    if got_crc != calc_crc {
        return Err(FrameError::BadCrc);
    }

    let ver = wire[2] >> 6;
    if ver != WIRE_VERSION {
        return Err(FrameError::BadVersion);
    }
    let flags = FrameFlags(wire[2] & 0x3F);
    let mcs_ctrl = wire[3];
    let payload_len = (u16::from(mcs_ctrl & 0x03) << 8) | u16::from(wire[11]);
    let plen = usize::from(payload_len);
    if plen > MAX_PAYLOAD {
        return Err(FrameError::Truncated);
    }
    if plen > payload_out.len() {
        return Err(FrameError::BufferTooSmall);
    }

    let has_csa = flags.has(FrameFlags::CSA);
    let has_enc = flags.has(FrameFlags::ENC);
    let aad_len = BASE_HDR_LEN + if has_csa { 2 } else { 0 } + if has_enc { 4 } else { 0 };
    let expected_len = aad_len + plen + if has_enc { MIC_LEN } else { 0 } + CRC_LEN;
    if wire.len() != expected_len {
        return Err(FrameError::Truncated);
    }

    let mut pos = BASE_HDR_LEN;
    let csa = if has_csa {
        let ext = CsaExt {
            ch_next: wire[pos],
            csa_count: wire[pos + 1],
        };
        pos += 2;
        Some(ext)
    } else {
        None
    };
    let epoch = if has_enc {
        let ep = u32::from_le_bytes([wire[pos], wire[pos + 1], wire[pos + 2], wire[pos + 3]]);
        pos += 4;
        Some(ep)
    } else {
        None
    };

    let hdr = LinkHeader {
        net_id: u16::from_le_bytes([wire[0], wire[1]]),
        flags,
        current_mcs: Mcs::from_u8(mcs_ctrl >> 5),
        peer_mcs_hint: Mcs::from_u8(mcs_ctrl >> 2),
        src_addr: u16::from_le_bytes([wire[4], wire[5]]),
        dst_addr: u16::from_le_bytes([wire[6], wire[7]]),
        seq: u16::from_le_bytes([wire[8], wire[9]]),
        rx_snr_db: wire[10] as i8,
        payload_len,
        csa,
        epoch,
    };

    payload_out[..plen].copy_from_slice(&wire[pos..pos + plen]);

    if has_enc {
        #[cfg(feature = "crypto-ccm")]
        {
            let k = key.ok_or(FrameError::AuthFailed)?;
            let nonce = hdr.ccm_nonce();
            let mic_slice = &wire[pos + plen..pos + plen + MIC_LEN];
            let mut tag = [0u8; MIC_LEN];
            tag.copy_from_slice(mic_slice);
            if !crate::crypto::ccm_decrypt_in_place_with(
                accel,
                k.as_bytes(),
                &nonce,
                &wire[..aad_len],
                &mut payload_out[..plen],
                &tag,
            ) {
                return Err(FrameError::AuthFailed);
            }
        }
        #[cfg(not(feature = "crypto-ccm"))]
        {
            let _ = (accel, key);
            return Err(FrameError::AuthFailed);
        }
    }

    Ok((hdr, plen))
}

/// Parses and validates a raw wire frame using hardware-accelerated AES-128-CCM via `accel`.
///
/// # Errors
/// Returns [`FrameError`] on truncation, CRC mismatch, bad version, or CCM auth failure.
pub fn decode_frame_with<A: DspAccel>(
    accel: A,
    wire: &[u8],
    key: Option<&LinkKey>,
) -> Result<LinkFrame, FrameError> {
    let mut payload = [0u8; MAX_PAYLOAD];
    let (hdr, _) = decode_frame_into_with(accel, wire, key, &mut payload)?;
    Ok(LinkFrame { hdr, payload })
}

/// Parses and validates a raw wire frame (verifying CRC-16-CCITT and, when
/// `ENC=1`, RFC 3610 AES-128-CCM MIC + AAD).
///
/// # Errors
/// Returns [`FrameError`] on truncation, CRC mismatch, bad version, or CCM auth failure.
#[inline]
pub fn decode_frame(wire: &[u8], key: Option<&LinkKey>) -> Result<LinkFrame, FrameError> {
    decode_frame_with(ScalarDsp, wire, key)
}

#[cfg(test)]
mod tests {
    extern crate alloc;
    use alloc::format;

    use super::*;

    #[test]
    fn link_key_debug_is_redacted() {
        let k = LinkKey::from([0xABu8; 16]);
        assert_eq!(format!("{k:?}"), "LinkKey([REDACTED])");
        assert_eq!(k.as_bytes(), &[0xABu8; 16]);
    }

    #[test]
    fn max_payload_wire_len_fits_10bit_and_aad_len_matches_encoder() {
        assert_eq!(MAX_PAYLOAD, 995);
        assert_eq!(MAX_WIRE_LEN, 1_023);

        // `epoch = Some(_)` without `FrameFlags::ENC` must NOT count epoch in `aad_len`.
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(0),
            current_mcs: Mcs::Msk2m,
            peer_mcs_hint: Mcs::Msk2m,
            src_addr: 1,
            dst_addr: 2,
            seq: 3,
            rx_snr_db: 12,
            payload_len: 4,
            csa: None,
            epoch: Some(99),
        };
        assert_eq!(hdr.aad_len(), BASE_HDR_LEN);
        let mut wire = [0u8; MAX_WIRE_LEN];
        let n = encode_frame(&hdr, b"TEST", None, &mut wire).expect("enc");
        assert_eq!(n, hdr.aad_len() + 4 + CRC_LEN);

        // With `ENC` and `CSA` and `epoch = Some(_)`, `aad_len` is 18 bytes.
        let hdr_enc = LinkHeader {
            flags: FrameFlags(FrameFlags::ENC | FrameFlags::CSA),
            csa: Some(CsaExt {
                ch_next: 75,
                csa_count: 2,
            }),
            epoch: Some(7),
            ..hdr
        };
        assert_eq!(hdr_enc.aad_len(), BASE_HDR_LEN + 2 + 4);
    }

    #[test]
    fn cleartext_frame_and_csa_extension_roundtrip() {
        let hdr = LinkHeader {
            net_id: 0x1337,
            flags: FrameFlags(FrameFlags::CSA | FrameFlags::MCS_COMMIT),
            current_mcs: Mcs::Msk2m,
            peer_mcs_hint: Mcs::Msk4m,
            src_addr: 0x0012,
            dst_addr: ROOT_ADDR,
            seq: 42_001,
            rx_snr_db: 18,
            payload_len: 11,
            csa: Some(CsaExt {
                ch_next: 75,
                csa_count: 3,
            }),
            epoch: None,
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let n = encode_frame(&hdr, b"temp=22.40C", None, &mut wire).expect("encode");
        assert_eq!(n, BASE_HDR_LEN + 2 + 11 + CRC_LEN);

        let dec = decode_frame(&wire[..n], None).expect("decode");
        assert_eq!(dec.hdr, hdr);
        assert_eq!(dec.payload_bytes(), b"temp=22.40C");
    }

    #[test]
    fn ack_and_sack_payload_helpers() {
        let ack_hdr = LinkHeader {
            net_id: 0xBEEF,
            flags: FrameFlags(FrameFlags::ACK),
            current_mcs: Mcs::Msk2m,
            peer_mcs_hint: Mcs::Msk2m,
            src_addr: 0x0000,
            dst_addr: 0x0012,
            seq: 99,
            rx_snr_db: 21,
            payload_len: 2,
            csa: None,
            epoch: None,
        };
        let mut wire = [0u8; MAX_WIRE_LEN];
        let n = encode_frame(&ack_hdr, &1234u16.to_le_bytes(), None, &mut wire).expect("ack");
        let dec = decode_frame(&wire[..n], None).expect("decode ack");
        assert_eq!(dec.acked_seq(), Some(1234));
        assert_eq!(dec.hdr.seq, 99);

        let sack_hdr = LinkHeader {
            flags: FrameFlags(FrameFlags::ACK | FrameFlags::SACK),
            payload_len: 4,
            ..ack_hdr
        };
        let mut sack_pay = [0u8; 4];
        sack_pay[0..2].copy_from_slice(&500u16.to_le_bytes());
        sack_pay[2..4].copy_from_slice(&0xF0FFu16.to_le_bytes());
        let n2 = encode_frame(&sack_hdr, &sack_pay, None, &mut wire).expect("sack");
        let dec2 = decode_frame(&wire[..n2], None).expect("decode sack");
        assert_eq!(dec2.sack_window(), Some((500, 0xF0FF)));
    }

    #[test]
    fn pn9_seeded_isolates_networks_and_is_self_inverse() {
        let orig = *b"sdr-link whitening test";
        let mut a = orig;
        let mut b = orig;
        pn9_xor_seeded(0x1337, &mut a);
        pn9_xor_seeded(0x1338, &mut b);
        assert_ne!(a, b);
        pn9_xor_seeded(0x1337, &mut a);
        assert_eq!(a, orig);

        // Verify bit-for-bit equality against reference bit-serial LFSR over all 511 seeds.
        for seed in 1u16..=0x01FF {
            let net_id = seed ^ 0x01FF;
            let mut fast = [0u8; 32];
            pn9_xor_seeded(net_id, &mut fast);
            let mut lfsr = seed;
            let mut ref_buf = [0u8; 32];
            for byte in &mut ref_buf {
                *byte ^= (lfsr & 0xFF) as u8;
                for _ in 0..8 {
                    let fb = ((lfsr >> 5) ^ lfsr) & 1;
                    lfsr = (lfsr >> 1) | (fb << 8);
                }
            }
            assert_eq!(fast, ref_buf);
        }
    }

    #[test]
    fn mcs_airtime_and_timeouts_scale_monotonically_with_phy_rate() {
        assert!(Mcs::CssSf8.frame_airtime_us(34) > Mcs::CssSf7.frame_airtime_us(34));
        assert!(Mcs::CssSf7.frame_airtime_us(34) > Mcs::Msk1mFec.frame_airtime_us(34));
        assert!(Mcs::Msk1mFec.frame_airtime_us(34) > Mcs::Msk2m.frame_airtime_us(34));
        assert!(Mcs::Msk2m.frame_airtime_us(34) > Mcs::Msk4m.frame_airtime_us(34));
        assert!(Mcs::OfdmQpsk.frame_airtime_us(90) > Mcs::Ofdm16Qam.frame_airtime_us(90));
        assert!(Mcs::Ofdm16Qam.frame_airtime_us(90) > Mcs::Ofdm64Qam.frame_airtime_us(90));
        for idx in 0..=7u8 {
            let mcs = Mcs::from_u8(idx);
            assert!(mcs.ack_timeout_ms(64) >= 6);
            assert!(mcs.sack_timeout_ms(64) >= mcs.ack_timeout_ms(64));
            assert!(mcs.single_core_ifg_us(64) >= 500);
        }
    }
}
