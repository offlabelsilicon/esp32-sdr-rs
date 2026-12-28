//! Full-duplex, credit-based packet-radio NIC framing protocol (`#![no_std]`, zero-heap)
//! carried inside `sdr-bridge` COBS + CRC-16 frames (`[COBS(msg || crc16)][0x00]`).
//!
//! Designed for dedicated packet-radio modem firmware (`link_modem`) talking to a host
//! TUN/IP daemon (`sdr-tun`):
//! - **Host -> Modem:** [`ModemHostMsg::Configure`], [`ModemHostMsg::TxFrame`],
//!   [`ModemHostMsg::PollTelemetry`], [`ModemHostMsg::ReserveEpoch`], [`ModemHostMsg::ScheduleCsa`].
//! - **Modem -> Host:** [`ModemDevMsg::ConfigAck`], [`ModemDevMsg::RxFrame`] (unsolicited push
//!   piggybacking `tx_credits` + `active_max_payload`), [`ModemDevMsg::Telemetry`],
//!   [`ModemDevMsg::Error`].

use crate::cobs::{CobsError, decode_framed_packet, encode_framed_packet, max_encoded_len};

/// Maximum decoded modem message bytes (`10`-bit `sdr-link` payload + 16 B header).
pub const MAX_MODEM_RAW_MSG: usize = 1_024;

/// Maximum COBS + CRC-16 + `0x00` encoded frame size for [`MAX_MODEM_RAW_MSG`].
pub const MAX_MODEM_WIRE_FRAME: usize = max_encoded_len(MAX_MODEM_RAW_MSG + 2) + 1;

/// Wire message type discriminant (first byte inside each COBS frame).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ModemMsgKind {
    /// Host -> Modem: configure link parameters, key, epoch, and airtime policy.
    Configure = 0x01,
    /// Host -> Modem: enqueue one user radio payload for reliable TX.
    TxFrame = 0x02,
    /// Host -> Modem: request an immediate [`Self::Telemetry`] snapshot.
    PollTelemetry = 0x03,
    /// Host -> Modem: acknowledge durable reservation of `next_epoch` for AES-CCM nonce safety.
    ReserveEpoch = 0x04,
    /// Host -> Modem: schedule a coordinated CSA channel switch.
    ScheduleCsa = 0x05,

    /// Modem -> Host: confirms [`Self::Configure`] with live radio/buffer capacities.
    ConfigAck = 0x81,
    /// Modem -> Host: unsolicited received radio payload with piggybacked flow-control credits.
    RxFrame = 0x82,
    /// Modem -> Host: periodic or on-demand link telemetry & flow-control credit update.
    Telemetry = 0x83,
    /// Modem -> Host: asynchronous error notification.
    Error = 0x84,
}

impl ModemMsgKind {
    /// Parses a raw message type byte.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0x01 => Some(Self::Configure),
            0x02 => Some(Self::TxFrame),
            0x03 => Some(Self::PollTelemetry),
            0x04 => Some(Self::ReserveEpoch),
            0x05 => Some(Self::ScheduleCsa),
            0x81 => Some(Self::ConfigAck),
            0x82 => Some(Self::RxFrame),
            0x83 => Some(Self::Telemetry),
            0x84 => Some(Self::Error),
            _ => None,
        }
    }
}

/// Modem error codes carried in [`ModemMsgKind::Error`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ModemErrCode {
    /// Malformed or unsupported host frame.
    Malformed = 1,
    /// TX queue full (host exceeded advertised `tx_credits`).
    QueueFull = 2,
    /// Payload exceeds current `active_max_payload`.
    PayloadTooLarge = 3,
    /// Configuration rejected (out-of-range frequency, MCS, or unsupported feature).
    BadConfig = 4,
    /// Encrypted link requires durable `ReserveEpoch` before continuing TX.
    NonceEpochRequired = 5,
    /// Modem is not configured yet (send `Configure` first).
    NotConfigured = 6,
}

impl ModemErrCode {
    /// Parses a wire error code.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Malformed),
            2 => Some(Self::QueueFull),
            3 => Some(Self::PayloadTooLarge),
            4 => Some(Self::BadConfig),
            5 => Some(Self::NonceEpochRequired),
            6 => Some(Self::NotConfigured),
            _ => None,
        }
    }
}

/// Compact 47-byte link configuration pushed by the host on startup (or live reconfig).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModemConfig {
    /// 16-bit network isolation identifier.
    pub net_id: u16,
    /// Local 16-bit node address.
    pub node_addr: u16,
    /// Remote peer 16-bit node address.
    pub peer_addr: u16,
    /// LO frequency in kHz (`2_400_000..=2_482_000`).
    pub freq_khz: u32,
    /// Minimum / anchor MCS (`0..=7`).
    pub min_mcs: u8,
    /// Maximum MCS (`0..=7`, `>= min_mcs`; equal to `min_mcs` for `Fixed` policy).
    pub max_mcs: u8,
    /// Initial MCS (`min_mcs..=max_mcs`).
    pub initial_mcs: u8,
    /// ACK mode (`0 = None, 1 = Immediate, 2..=16 = SackWindow(n)`).
    pub ack_mode: u8,
    /// Maximum TX retries before bilateral anchor fallback (`1..=15`).
    pub max_retries: u8,
    /// Consecutive clean ACKs before stepping up MCS (`1..=32`).
    pub up_streak: u8,
    /// RX gain percentage (`0..=100`, `0xFF` = AGC).
    pub rx_gain: u8,
    /// Constant-envelope MSK TX amplitude (`1..=240`).
    pub msk_tx_amp: u8,
    /// High-PAPR OFDM TX amplitude (`1..=511`, clamped by DAC).
    pub ofdm_tx_amp: u16,
    /// Caller-chosen per-frame airtime budget in microseconds (`0` = uncapped by airtime).
    pub max_airtime_us: u32,
    /// Maximum frames coalesced per SACK TXOP burst (`1..=16`).
    pub tx_burst_max: u8,
    /// Home ISM channel (`0..=82`) for `ChannelPolicy::Adaptive`, or `0xFF` for `Fixed(freq_khz)`.
    pub csa_home_ch: u8,
    /// Monotonic AES-128-CCM session/reboot epoch pushed by the host.
    pub initial_epoch: u32,
    /// `1` to enable hardware AES-128-CCM with `key`, `0` for cleartext PHY (e.g. host-crypto A/B).
    pub key_present: u8,
    /// 128-bit pre-shared key (ignored when `key_present == 0`).
    pub key: [u8; 16],
}

impl ModemConfig {
    /// Encoded payload length (excluding the 1-byte `ModemMsgKind`).
    pub const WIRE_LEN: usize = 47;

    /// Encodes into `out[..Self::WIRE_LEN]`.
    pub fn encode_into(self, out: &mut [u8]) -> bool {
        if out.len() < Self::WIRE_LEN {
            return false;
        }
        out[0..2].copy_from_slice(&self.net_id.to_le_bytes());
        out[2..4].copy_from_slice(&self.node_addr.to_le_bytes());
        out[4..6].copy_from_slice(&self.peer_addr.to_le_bytes());
        out[6..10].copy_from_slice(&self.freq_khz.to_le_bytes());
        out[10] = self.min_mcs & 7;
        out[11] = self.max_mcs & 7;
        out[12] = self.initial_mcs & 7;
        out[13] = self.ack_mode;
        out[14] = self.max_retries;
        out[15] = self.up_streak;
        out[16] = self.rx_gain;
        out[17] = self.msk_tx_amp;
        out[18..20].copy_from_slice(&self.ofdm_tx_amp.to_le_bytes());
        out[20..24].copy_from_slice(&self.max_airtime_us.to_le_bytes());
        out[24] = self.tx_burst_max;
        out[25] = self.csa_home_ch;
        out[26..30].copy_from_slice(&self.initial_epoch.to_le_bytes());
        out[30] = u8::from(self.key_present != 0);
        out[31..47].copy_from_slice(&self.key);
        true
    }

    /// Decodes from `b[..Self::WIRE_LEN]`.
    #[must_use]
    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::WIRE_LEN {
            return None;
        }
        let mut key = [0u8; 16];
        key.copy_from_slice(&b[31..47]);
        Some(Self {
            net_id: u16::from_le_bytes([b[0], b[1]]),
            node_addr: u16::from_le_bytes([b[2], b[3]]),
            peer_addr: u16::from_le_bytes([b[4], b[5]]),
            freq_khz: u32::from_le_bytes([b[6], b[7], b[8], b[9]]),
            min_mcs: b[10] & 7,
            max_mcs: b[11] & 7,
            initial_mcs: b[12] & 7,
            ack_mode: b[13],
            max_retries: b[14],
            up_streak: b[15],
            rx_gain: b[16],
            msk_tx_amp: b[17],
            ofdm_tx_amp: u16::from_le_bytes([b[18], b[19]]),
            max_airtime_us: u32::from_le_bytes([b[20], b[21], b[22], b[23]]),
            tx_burst_max: b[24],
            csa_home_ch: b[25],
            initial_epoch: u32::from_le_bytes([b[26], b[27], b[28], b[29]]),
            key_present: b[30],
            key,
        })
    }
}

/// Modem configuration acknowledgement carrying live static & dynamic capacities (`12 B`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModemStatus {
    /// Active LO frequency in kHz.
    pub freq_khz: u32,
    /// Current MCS (`0..=7`).
    pub current_mcs: u8,
    /// Available TX queue credits (`0..=TX_SLOTS`).
    pub tx_credits: u8,
    /// Current maximum user payload bytes for `current_mcs`.
    pub active_max_payload: u16,
    /// Static compile-time maximum wire frame capacity on this firmware.
    pub max_wire_cap: u16,
    /// Capability flags (`bit 0 = hw_aes_ccm`, `bit 1 = dual_core`, `bit 2 = usb_jtag`, `bit 3 = usb_otg`).
    pub caps_flags: u16,
}

impl ModemStatus {
    /// Encoded payload length (excluding the 1-byte `ModemMsgKind`).
    pub const WIRE_LEN: usize = 12;

    /// Encodes into `out[..Self::WIRE_LEN]`.
    pub fn encode_into(self, out: &mut [u8]) -> bool {
        if out.len() < Self::WIRE_LEN {
            return false;
        }
        out[0..4].copy_from_slice(&self.freq_khz.to_le_bytes());
        out[4] = self.current_mcs & 7;
        out[5] = self.tx_credits;
        out[6..8].copy_from_slice(&self.active_max_payload.to_le_bytes());
        out[8..10].copy_from_slice(&self.max_wire_cap.to_le_bytes());
        out[10..12].copy_from_slice(&self.caps_flags.to_le_bytes());
        true
    }

    /// Decodes from `b[..Self::WIRE_LEN]`.
    #[must_use]
    pub const fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::WIRE_LEN {
            return None;
        }
        Some(Self {
            freq_khz: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            current_mcs: b[4] & 7,
            tx_credits: b[5],
            active_max_payload: u16::from_le_bytes([b[6], b[7]]),
            max_wire_cap: u16::from_le_bytes([b[8], b[9]]),
            caps_flags: u16::from_le_bytes([b[10], b[11]]),
        })
    }
}

/// Live modem telemetry + credit update (`63 B`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModemTelemetry {
    /// Active MCS (`0..=7`).
    pub current_mcs: u8,
    /// Active 1 MHz ISM channel index (`0..=82`).
    pub active_ch: u8,
    /// Last local RX SNR in whole dB (`127` = unknown).
    pub local_snr_db: i8,
    /// Last peer-reported SNR in whole dB (`127` = unknown).
    pub peer_snr_db: i8,
    /// Available TX queue credits.
    pub tx_credits: u8,
    /// Active maximum user payload bytes for `current_mcs`.
    pub active_max_payload: u16,
    /// Active LO frequency in kHz.
    pub active_freq_khz: u32,
    /// Cumulative acknowledged TX frames.
    pub tx_ok: u32,
    /// Cumulative TX retries.
    pub tx_retries: u32,
    /// Cumulative failed/dropped TX frames.
    pub tx_fail: u32,
    /// Cumulative valid RX frames.
    pub rx_ok: u32,
    /// Last measured radio RTT in microseconds.
    pub last_rtt_us: u32,
    /// Count of committed MCS transitions.
    pub mcs_shifts: u32,
    /// Count of bilateral anchor/home-channel fallbacks.
    pub anchor_fallbacks: u32,
    /// Count of CSMA channel-busy TX deferrals.
    pub csma_defers: u32,
    /// Cumulative RF DMA RX overruns on Core 0.
    pub rx_overruns: u32,
    /// Cumulative `BurstRing` queue drops (`q_drops`) on Core 0.
    pub rx_ring_drops: u32,
    /// Cumulative Chase-Combining HARQ recoveries on Core 1.
    pub harq_combines: u32,
    /// Cumulative host `TxFrame` messages received and accepted by Core 1 (for credit resync).
    pub host_tx_accepted: u32,
    /// Cumulative host serial/USB RX drops (FIFO/ring overflows + COBS/CRC errors).
    pub serial_rx_drops: u32,
}

impl ModemTelemetry {
    /// Encoded payload length (excluding the 1-byte `ModemMsgKind`).
    pub const WIRE_LEN: usize = 63;

    /// Encodes into `out[..Self::WIRE_LEN]`.
    pub fn encode_into(self, out: &mut [u8]) -> bool {
        if out.len() < Self::WIRE_LEN {
            return false;
        }
        out[0] = self.current_mcs & 7;
        out[1] = self.active_ch;
        out[2] = self.local_snr_db as u8;
        out[3] = self.peer_snr_db as u8;
        out[4] = self.tx_credits;
        out[5..7].copy_from_slice(&self.active_max_payload.to_le_bytes());
        out[7..11].copy_from_slice(&self.active_freq_khz.to_le_bytes());
        out[11..15].copy_from_slice(&self.tx_ok.to_le_bytes());
        out[15..19].copy_from_slice(&self.tx_retries.to_le_bytes());
        out[19..23].copy_from_slice(&self.tx_fail.to_le_bytes());
        out[23..27].copy_from_slice(&self.rx_ok.to_le_bytes());
        out[27..31].copy_from_slice(&self.last_rtt_us.to_le_bytes());
        out[31..35].copy_from_slice(&self.mcs_shifts.to_le_bytes());
        out[35..39].copy_from_slice(&self.anchor_fallbacks.to_le_bytes());
        out[39..43].copy_from_slice(&self.csma_defers.to_le_bytes());
        out[43..47].copy_from_slice(&self.rx_overruns.to_le_bytes());
        out[47..51].copy_from_slice(&self.rx_ring_drops.to_le_bytes());
        out[51..55].copy_from_slice(&self.harq_combines.to_le_bytes());
        out[55..59].copy_from_slice(&self.host_tx_accepted.to_le_bytes());
        out[59..63].copy_from_slice(&self.serial_rx_drops.to_le_bytes());
        true
    }

    /// Decodes from `b[..Self::WIRE_LEN]`.
    #[must_use]
    pub const fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::WIRE_LEN {
            return None;
        }
        Some(Self {
            current_mcs: b[0] & 7,
            active_ch: b[1],
            local_snr_db: b[2] as i8,
            peer_snr_db: b[3] as i8,
            tx_credits: b[4],
            active_max_payload: u16::from_le_bytes([b[5], b[6]]),
            active_freq_khz: u32::from_le_bytes([b[7], b[8], b[9], b[10]]),
            tx_ok: u32::from_le_bytes([b[11], b[12], b[13], b[14]]),
            tx_retries: u32::from_le_bytes([b[15], b[16], b[17], b[18]]),
            tx_fail: u32::from_le_bytes([b[19], b[20], b[21], b[22]]),
            rx_ok: u32::from_le_bytes([b[23], b[24], b[25], b[26]]),
            last_rtt_us: u32::from_le_bytes([b[27], b[28], b[29], b[30]]),
            mcs_shifts: u32::from_le_bytes([b[31], b[32], b[33], b[34]]),
            anchor_fallbacks: u32::from_le_bytes([b[35], b[36], b[37], b[38]]),
            csma_defers: u32::from_le_bytes([b[39], b[40], b[41], b[42]]),
            rx_overruns: u32::from_le_bytes([b[43], b[44], b[45], b[46]]),
            rx_ring_drops: u32::from_le_bytes([b[47], b[48], b[49], b[50]]),
            harq_combines: u32::from_le_bytes([b[51], b[52], b[53], b[54]]),
            host_tx_accepted: u32::from_le_bytes([b[55], b[56], b[57], b[58]]),
            serial_rx_drops: u32::from_le_bytes([b[59], b[60], b[61], b[62]]),
        })
    }
}

/// Decoded Host -> Modem message borrowing `payload` from the caller's decode buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModemHostMsg<'a> {
    /// Apply radio/link/crypto configuration.
    Configure(ModemConfig),
    /// Enqueue one radio payload for reliable TX.
    TxFrame(&'a [u8]),
    /// Request an immediate [`ModemDevMsg::Telemetry`] snapshot.
    PollTelemetry,
    /// Acknowledge durable epoch reservation.
    ReserveEpoch(u32),
    /// Schedule coordinated CSA channel switch.
    ScheduleCsa {
        /// Target 1 MHz ISM channel (`0..=82`).
        ch_next: u8,
        /// Countdown in frames (`>= 1`).
        count: u8,
    },
}

/// Decoded Modem -> Host message borrowing `payload` from the caller's decode buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModemDevMsg<'a> {
    /// Configuration acknowledged with live capacities.
    ConfigAck(ModemStatus),
    /// Unsolicited received radio payload with piggybacked flow-control metadata.
    RxFrame {
        /// Measured SNR in Q4 (`1/16 dB`) units.
        snr_db_q4: i16,
        /// Measured CFO in kHz.
        cfo_khz: i16,
        /// Current active MCS (`0..=7`).
        mcs: u8,
        /// Currently free TX queue credits on the modem.
        tx_credits: u8,
        /// Current active maximum user payload bytes for `mcs`.
        active_max_payload: u16,
        /// Decrypted user payload bytes.
        payload: &'a [u8],
    },
    /// Periodic or requested telemetry snapshot.
    Telemetry(ModemTelemetry),
    /// Asynchronous error code.
    Error(ModemErrCode),
}

/// Encodes a [`ModemHostMsg`] into a COBS + CRC-16 + `0x00` framed packet in `wire_out`.
///
/// # Errors
/// Returns [`CobsError::BufferTooSmall`] if the message exceeds [`MAX_MODEM_RAW_MSG`] or `wire_out`.
pub fn encode_host_msg(msg: ModemHostMsg<'_>, wire_out: &mut [u8]) -> Result<usize, CobsError> {
    let mut raw = [0u8; MAX_MODEM_RAW_MSG];
    let n = match msg {
        ModemHostMsg::Configure(cfg) => {
            raw[0] = ModemMsgKind::Configure as u8;
            cfg.encode_into(&mut raw[1..]);
            1 + ModemConfig::WIRE_LEN
        }
        ModemHostMsg::TxFrame(payload) => {
            if 1 + payload.len() > raw.len() {
                return Err(CobsError::BufferTooSmall);
            }
            raw[0] = ModemMsgKind::TxFrame as u8;
            raw[1..=payload.len()].copy_from_slice(payload);
            1 + payload.len()
        }
        ModemHostMsg::PollTelemetry => {
            raw[0] = ModemMsgKind::PollTelemetry as u8;
            1
        }
        ModemHostMsg::ReserveEpoch(epoch) => {
            raw[0] = ModemMsgKind::ReserveEpoch as u8;
            raw[1..5].copy_from_slice(&epoch.to_le_bytes());
            5
        }
        ModemHostMsg::ScheduleCsa { ch_next, count } => {
            raw[0] = ModemMsgKind::ScheduleCsa as u8;
            raw[1] = ch_next;
            raw[2] = count;
            3
        }
    };
    encode_framed_packet(&raw[..n], wire_out)
}

/// Decodes a Host -> Modem message from a raw decoded COBS+CRC payload slice `raw`.
#[must_use]
pub fn decode_host_msg(raw: &[u8]) -> Option<ModemHostMsg<'_>> {
    let kind = ModemMsgKind::from_u8(*raw.first()?)?;
    let body = &raw[1..];
    match kind {
        ModemMsgKind::Configure => Some(ModemHostMsg::Configure(ModemConfig::from_bytes(body)?)),
        ModemMsgKind::TxFrame => Some(ModemHostMsg::TxFrame(body)),
        ModemMsgKind::PollTelemetry => Some(ModemHostMsg::PollTelemetry),
        ModemMsgKind::ReserveEpoch => {
            if body.len() < 4 {
                return None;
            }
            Some(ModemHostMsg::ReserveEpoch(u32::from_le_bytes([
                body[0], body[1], body[2], body[3],
            ])))
        }
        ModemMsgKind::ScheduleCsa => {
            if body.len() < 2 {
                return None;
            }
            Some(ModemHostMsg::ScheduleCsa {
                ch_next: body[0],
                count: body[1],
            })
        }
        _ => None,
    }
}

/// Encodes a [`ModemDevMsg`] into a COBS + CRC-16 + `0x00` framed packet in `wire_out`.
///
/// # Errors
/// Returns [`CobsError::BufferTooSmall`] if the message exceeds [`MAX_MODEM_RAW_MSG`] or `wire_out`.
pub fn encode_dev_msg(msg: ModemDevMsg<'_>, wire_out: &mut [u8]) -> Result<usize, CobsError> {
    let mut raw = [0u8; MAX_MODEM_RAW_MSG];
    let n = match msg {
        ModemDevMsg::ConfigAck(st) => {
            raw[0] = ModemMsgKind::ConfigAck as u8;
            st.encode_into(&mut raw[1..]);
            1 + ModemStatus::WIRE_LEN
        }
        ModemDevMsg::RxFrame {
            snr_db_q4,
            cfo_khz,
            mcs,
            tx_credits,
            active_max_payload,
            payload,
        } => {
            if 9 + payload.len() > raw.len() {
                return Err(CobsError::BufferTooSmall);
            }
            raw[0] = ModemMsgKind::RxFrame as u8;
            raw[1..3].copy_from_slice(&snr_db_q4.to_le_bytes());
            raw[3..5].copy_from_slice(&cfo_khz.to_le_bytes());
            raw[5] = mcs & 7;
            raw[6] = tx_credits;
            raw[7..9].copy_from_slice(&active_max_payload.to_le_bytes());
            raw[9..9 + payload.len()].copy_from_slice(payload);
            9 + payload.len()
        }
        ModemDevMsg::Telemetry(tel) => {
            raw[0] = ModemMsgKind::Telemetry as u8;
            tel.encode_into(&mut raw[1..]);
            1 + ModemTelemetry::WIRE_LEN
        }
        ModemDevMsg::Error(code) => {
            raw[0] = ModemMsgKind::Error as u8;
            raw[1] = code as u8;
            2
        }
    };
    encode_framed_packet(&raw[..n], wire_out)
}

/// Decodes a Modem -> Host message from a raw decoded COBS+CRC payload slice `raw`.
#[must_use]
pub fn decode_dev_msg(raw: &[u8]) -> Option<ModemDevMsg<'_>> {
    let kind = ModemMsgKind::from_u8(*raw.first()?)?;
    let body = &raw[1..];
    match kind {
        ModemMsgKind::ConfigAck => Some(ModemDevMsg::ConfigAck(ModemStatus::from_bytes(body)?)),
        ModemMsgKind::RxFrame => {
            if body.len() < 8 {
                return None;
            }
            Some(ModemDevMsg::RxFrame {
                snr_db_q4: i16::from_le_bytes([body[0], body[1]]),
                cfo_khz: i16::from_le_bytes([body[2], body[3]]),
                mcs: body[4] & 7,
                tx_credits: body[5],
                active_max_payload: u16::from_le_bytes([body[6], body[7]]),
                payload: &body[8..],
            })
        }
        ModemMsgKind::Telemetry => Some(ModemDevMsg::Telemetry(ModemTelemetry::from_bytes(body)?)),
        ModemMsgKind::Error => Some(ModemDevMsg::Error(ModemErrCode::from_u8(*body.first()?)?)),
        _ => None,
    }
}

/// Convenience helper: decodes a complete COBS+CRC frame (`framed_no_delim`, without trailing
/// `0x00`) into `raw_buf` and returns the parsed [`ModemDevMsg`].
///
/// # Errors
/// Returns [`CobsError`] if COBS framing or CRC-16 fails, or [`CobsError::Malformed`] if
/// the message payload is invalid.
pub fn decode_framed_dev_msg<'a>(
    framed_no_delim: &[u8],
    raw_buf: &'a mut [u8],
) -> Result<ModemDevMsg<'a>, CobsError> {
    let n = decode_framed_packet(framed_no_delim, raw_buf)?;
    decode_dev_msg(&raw_buf[..n]).ok_or(CobsError::Malformed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_and_dev_modem_messages_roundtrip_cobs_crc16() {
        let cfg = ModemConfig {
            net_id: 0x1337,
            node_addr: 0x0012,
            peer_addr: 0x0000,
            freq_khz: 2_475_000,
            min_mcs: 2,
            max_mcs: 7,
            initial_mcs: 2,
            ack_mode: 4,
            max_retries: 3,
            up_streak: 4,
            rx_gain: 37,
            msk_tx_amp: 184,
            ofdm_tx_amp: 340,
            max_airtime_us: 1_600,
            tx_burst_max: 4,
            csa_home_ch: 75,
            initial_epoch: 9,
            key_present: 1,
            key: [0x5A; 16],
        };
        let mut wire = [0u8; MAX_MODEM_WIRE_FRAME];
        let mut raw = [0u8; MAX_MODEM_RAW_MSG];

        let n = encode_host_msg(ModemHostMsg::Configure(cfg), &mut wire).expect("enc cfg");
        assert_eq!(wire[n - 1], 0x00);
        let rn = decode_framed_packet(&wire[..n - 1], &mut raw).expect("dec cfg");
        assert_eq!(
            decode_host_msg(&raw[..rn]),
            Some(ModemHostMsg::Configure(cfg))
        );

        let mut pay = [0u8; 646];
        for (i, b) in pay.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(31);
        }
        let n2 = encode_dev_msg(
            ModemDevMsg::RxFrame {
                snr_db_q4: 352,
                cfo_khz: -7,
                mcs: 7,
                tx_credits: 6,
                active_max_payload: 646,
                payload: &pay,
            },
            &mut wire,
        )
        .expect("enc rx");
        let dev = decode_framed_dev_msg(&wire[..n2 - 1], &mut raw).expect("dec rx");
        match dev {
            ModemDevMsg::RxFrame {
                snr_db_q4,
                cfo_khz,
                mcs,
                tx_credits,
                active_max_payload,
                payload,
            } => {
                assert_eq!(snr_db_q4, 352);
                assert_eq!(cfo_khz, -7);
                assert_eq!(mcs, 7);
                assert_eq!(tx_credits, 6);
                assert_eq!(active_max_payload, 646);
                assert_eq!(payload, &pay);
            }
            other => panic!("unexpected dev msg: {other:?}"),
        }

        let tel = ModemTelemetry {
            current_mcs: 7,
            active_ch: 75,
            local_snr_db: 24,
            peer_snr_db: 23,
            tx_credits: 8,
            active_max_payload: 646,
            active_freq_khz: 2_475_000,
            tx_ok: 1_234,
            tx_retries: 12,
            tx_fail: 1,
            rx_ok: 1_200,
            last_rtt_us: 3_400,
            mcs_shifts: 5,
            anchor_fallbacks: 0,
            csma_defers: 3,
            rx_overruns: 0,
            rx_ring_drops: 2,
            harq_combines: 4,
            host_tx_accepted: 1_235,
            serial_rx_drops: 0,
        };
        let n3 = encode_dev_msg(ModemDevMsg::Telemetry(tel), &mut wire).expect("enc tel");
        assert_eq!(
            decode_framed_dev_msg(&wire[..n3 - 1], &mut raw).expect("dec tel"),
            ModemDevMsg::Telemetry(tel)
        );
    }
}
