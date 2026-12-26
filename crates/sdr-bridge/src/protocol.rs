//! Compact little-endian binary RPC v1 schema for `sdr-bridge`.
//!
//! Frame layout (inside COBS+CRC16 or 2-phase SPI framing):
//! ```text
//! Byte 0 : opcode  (u8)
//! Byte 1 : port_id (u8; 0 = Port A, 1 = Port B, 0xFF = radio/global)
//! Byte 2 : seq     (u8; host request tag echoed in response)
//! Bytes 3.. : payload (0..=MAX_RPC_PAYLOAD bytes, all multi-byte integers LE)
//! ```

use sdr_core::{ISM_BINS, LinkStats, RadioCaps, RxMeta, TxReport};

/// RPC header length in bytes (`[opcode, port_id, seq]`).
pub const RPC_HDR_LEN: usize = 3;

/// Maximum RPC payload bytes (`<= 240 B`, comfortably holds `192 B` user data + addr/meta
/// or `83 * 2 = 166 B` full-band spectrum scan).
pub const MAX_RPC_PAYLOAD: usize = 240;

/// Maximum unencoded RPC frame length (`RPC_HDR_LEN + MAX_RPC_PAYLOAD`).
pub const MAX_RPC_FRAME: usize = RPC_HDR_LEN + MAX_RPC_PAYLOAD;

/// Global (radio-level) `port_id` used for `Ping`, `Caps`, `Tune`, `ScanSpectrum`.
pub const GLOBAL_PORT: u8 = 0xFF;

/// RPC command and response/event opcodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Opcode {
    // --- Host -> Radio Requests ---
    /// Liveness check (`payload` echoed verbatim in `Ok`).
    Ping = 0x01,
    /// Query static [`RadioCaps`] and active port count.
    Caps = 0x02,
    /// Tune LO frequency (`[freq_khz: u32 LE]`).
    Tune = 0x03,
    /// Set RX gain (`[gain_pct: u8]`, `0xFF` = AGC).
    SetGain = 0x04,
    /// Transmit packet on `port_id` (`[dst_len: u8][dst_bytes][payload...]`).
    Send = 0x10,
    /// Poll RX on `port_id` for up to `budget_us` (`[budget_us: u32 LE]`).
    PollRx = 0x11,
    /// Query [`LinkStats`] for `port_id`.
    GetStats = 0x12,
    /// Apply typed protocol config (`[proto_id: u8][cfg_bytes...]`).
    SetProtoConfig = 0x20,
    /// Query active protocol config on `port_id`.
    GetProtoConfig = 0x21,
    /// Run full 83-bin (`2400..=2482 MHz`) 2.4 GHz ISM spectrum scan.
    ScanSpectrum = 0x30,

    // --- Radio -> Host Responses & Events ---
    /// Generic success response.
    Ok = 0x80,
    /// Error response (`[status: u8]`).
    Err = 0x81,
    /// Response to `Caps`.
    CapsResp = 0x82,
    /// Response to `Send` (`[acked: u8, retries: u8, rtt_us: u32 LE, peer_snr_q4: i16 LE]`).
    SendResp = 0x90,
    /// Decoded packet event (`[src_len: u8][src][rssi: i8][snr_q4: i16 LE][cfo_khz: i16 LE][pay...]`).
    RxEvent = 0x91,
    /// Response to `GetStats`.
    StatsResp = 0x92,
    /// Response to `GetProtoConfig` (`[proto_id: u8][cfg_bytes...]`).
    ProtoConfigResp = 0xA1,
    /// Response to `ScanSpectrum` (`83` × `i16 LE` Q4 dB power bins).
    SpectrumResp = 0xB0,
}

impl Opcode {
    /// Decodes a wire opcode byte.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            0x01 => Some(Self::Ping),
            0x02 => Some(Self::Caps),
            0x03 => Some(Self::Tune),
            0x04 => Some(Self::SetGain),
            0x10 => Some(Self::Send),
            0x11 => Some(Self::PollRx),
            0x12 => Some(Self::GetStats),
            0x20 => Some(Self::SetProtoConfig),
            0x21 => Some(Self::GetProtoConfig),
            0x30 => Some(Self::ScanSpectrum),
            0x80 => Some(Self::Ok),
            0x81 => Some(Self::Err),
            0x82 => Some(Self::CapsResp),
            0x90 => Some(Self::SendResp),
            0x91 => Some(Self::RxEvent),
            0x92 => Some(Self::StatsResp),
            0xA1 => Some(Self::ProtoConfigResp),
            0xB0 => Some(Self::SpectrumResp),
            _ => None,
        }
    }
}

/// Protocol identifier carried in `SetProtoConfig` / `GetProtoConfig`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ProtoId {
    /// TI CC2510 / RF4 packet radio (`250k`, `500k`, `TURBO-1M/2M/4M/10M/20M`).
    Cc2510 = 1,
    /// Nordic Enhanced `ShockBurst` (`nRF24L01+` / `BK2425`).
    Esb = 2,
    /// Unified `sdr-link` adaptive stack (`MCS 0..7` + AES-128-CCM).
    SdrLink = 3,
    /// IEEE 802.15.4 / Zigbee (`250 kbps` O-QPSK DSSS).
    Zigbee = 4,
}

impl ProtoId {
    /// Decodes a wire protocol ID.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Cc2510),
            2 => Some(Self::Esb),
            3 => Some(Self::SdrLink),
            4 => Some(Self::Zigbee),
            _ => None,
        }
    }
}

/// Error status code returned inside [`Opcode::Err`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BridgeStatus {
    /// Unknown or unsupported opcode.
    UnsupportedOpcode = 1,
    /// Unknown `port_id`.
    BadPort = 2,
    /// Malformed or truncated request payload.
    BadPayload = 3,
    /// Hardware radio error (out-of-range frequency, TX disabled, capture timeout).
    RadioError = 4,
    /// Protocol configuration mismatch (`ProtoId` does not match port).
    WrongProto = 5,
    /// Buffer too small to encode response.
    BufferTooSmall = 6,
    /// Link-layer transmission failed (e.g. retries exhausted / no ACK).
    LinkFailed = 7,
}

/// Decoded 3-byte RPC header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RpcHeader {
    /// Command or response opcode.
    pub opcode: Opcode,
    /// Target port (`0`, `1`, ... or `GLOBAL_PORT = 0xFF`).
    pub port_id: u8,
    /// Host request sequence tag echoed verbatim in responses.
    pub seq: u8,
}

/// Parses an RPC header and returns `(header, payload_slice)`.
#[must_use]
pub fn decode_rpc_header(frame: &[u8]) -> Option<(RpcHeader, &[u8])> {
    if frame.len() < RPC_HDR_LEN {
        return None;
    }
    let opcode = Opcode::from_u8(frame[0])?;
    Some((
        RpcHeader {
            opcode,
            port_id: frame[1],
            seq: frame[2],
        },
        &frame[RPC_HDR_LEN..],
    ))
}

/// Compact 8-byte wire config for `ProtoId::Cc2510` (`SetProtoConfig` / `GetProtoConfig`).
///
/// Layout: `[channel: u8][profile_id: u8][sync16: u16 LE][net_id: u16 LE][rx_gain: u8][tx_amp: u8]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cc2510WireCfg {
    /// 1 MHz channel index (`0..=81` -> `2400..=2481 MHz`).
    pub channel: u8,
    /// Profile (`0=250k, 1=500k, 2=Turbo1M, 3=Turbo2M, 4=Turbo4M, 5=Turbo10M, 6=Turbo20M`).
    pub profile_id: u8,
    /// 16-bit sync word (default `0xD391`).
    pub sync16: u16,
    /// 16-bit network ID.
    pub net_id: u16,
    /// RX gain percentage (`0..=100`, `0xFF` = AGC).
    pub rx_gain: u8,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: u8,
}

impl Cc2510WireCfg {
    /// Encoded wire size in bytes.
    pub const WIRE_LEN: usize = 8;

    /// Encodes to 8 LE bytes.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; Self::WIRE_LEN] {
        let s = self.sync16.to_le_bytes();
        let n = self.net_id.to_le_bytes();
        [
            self.channel,
            self.profile_id,
            s[0],
            s[1],
            n[0],
            n[1],
            self.rx_gain,
            self.tx_amp,
        ]
    }

    /// Decodes from an 8-byte slice.
    #[must_use]
    pub const fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::WIRE_LEN {
            return None;
        }
        Some(Self {
            channel: b[0],
            profile_id: b[1],
            sync16: u16::from_le_bytes([b[2], b[3]]),
            net_id: u16::from_le_bytes([b[4], b[5]]),
            rx_gain: b[6],
            tx_amp: b[7],
        })
    }
}

/// Compact 12-byte wire config for `ProtoId::SdrLink` (`SetProtoConfig` / `GetProtoConfig`).
///
/// Layout: `[freq_khz: u32 LE][net_id: u16 LE][node_addr: u16 LE][mcs: u8][ack_mode: u8][rx_gain: u8][tx_amp: u8]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdrLinkWireCfg {
    /// LO frequency in kHz (`2_400_000..=2_483_000`).
    pub freq_khz: u32,
    /// 16-bit network isolation identifier.
    pub net_id: u16,
    /// Local 16-bit node address.
    pub node_addr: u16,
    /// Active MCS (`0..=7`).
    pub mcs: u8,
    /// ACK mode (`0 = None, 1 = Immediate, 2..=16 = SackWindow`).
    pub ack_mode: u8,
    /// RX gain percentage (`0..=100`, `0xFF` = AGC).
    pub rx_gain: u8,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: u8,
}

impl SdrLinkWireCfg {
    /// Encoded wire size in bytes.
    pub const WIRE_LEN: usize = 12;

    /// Encodes to 12 LE bytes.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; Self::WIRE_LEN] {
        let f = self.freq_khz.to_le_bytes();
        let net = self.net_id.to_le_bytes();
        let addr = self.node_addr.to_le_bytes();
        [
            f[0],
            f[1],
            f[2],
            f[3],
            net[0],
            net[1],
            addr[0],
            addr[1],
            self.mcs & 7,
            self.ack_mode,
            self.rx_gain,
            self.tx_amp,
        ]
    }

    /// Decodes from a 12-byte slice.
    #[must_use]
    pub const fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::WIRE_LEN {
            return None;
        }
        Some(Self {
            freq_khz: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            net_id: u16::from_le_bytes([b[4], b[5]]),
            node_addr: u16::from_le_bytes([b[6], b[7]]),
            mcs: b[8] & 7,
            ack_mode: b[9],
            rx_gain: b[10],
            tx_amp: b[11],
        })
    }
}

/// Compact 8-byte wire config for `ProtoId::Zigbee` (`SetProtoConfig` / `GetProtoConfig`).
///
/// Layout: `[channel: u8][pan_id: u16 LE][short_addr: u16 LE][auto_ack: u8][rx_gain: u8][tx_amp: u8]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZigbeeWireCfg {
    /// IEEE 802.15.4 channel (`11..=26` -> `2405..=2480 MHz`).
    pub channel: u8,
    /// 16-bit PAN ID.
    pub pan_id: u16,
    /// Local 16-bit short address.
    pub short_addr: u16,
    /// Non-zero to enable standard 5-byte Immediate-ACK handshake.
    pub auto_ack: u8,
    /// RX gain percentage (`0..=100`, `0xFF` = AGC).
    pub rx_gain: u8,
    /// TX DAC amplitude (`1..=240`).
    pub tx_amp: u8,
}

impl ZigbeeWireCfg {
    /// Encoded wire size in bytes.
    pub const WIRE_LEN: usize = 8;

    /// Encodes to 8 LE bytes.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; Self::WIRE_LEN] {
        let p = self.pan_id.to_le_bytes();
        let a = self.short_addr.to_le_bytes();
        [
            self.channel,
            p[0],
            p[1],
            a[0],
            a[1],
            self.auto_ack,
            self.rx_gain,
            self.tx_amp,
        ]
    }

    /// Decodes from an 8-byte slice.
    #[must_use]
    pub const fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::WIRE_LEN {
            return None;
        }
        Some(Self {
            channel: b[0],
            pan_id: u16::from_le_bytes([b[1], b[2]]),
            short_addr: u16::from_le_bytes([b[3], b[4]]),
            auto_ack: b[5],
            rx_gain: b[6],
            tx_amp: b[7],
        })
    }
}

/// Encodes an [`Opcode::Ok`] response with optional payload bytes.
#[must_use]
pub fn encode_ok_resp(port_id: u8, seq: u8, payload: &[u8], out: &mut [u8]) -> usize {
    let total = RPC_HDR_LEN + payload.len();
    if out.len() < total {
        return 0;
    }
    out[0] = Opcode::Ok as u8;
    out[1] = port_id;
    out[2] = seq;
    out[RPC_HDR_LEN..total].copy_from_slice(payload);
    total
}

/// Encodes an [`Opcode::Err`] response with `status`.
#[must_use]
pub fn encode_err_resp(port_id: u8, seq: u8, status: BridgeStatus, out: &mut [u8]) -> usize {
    if out.len() < RPC_HDR_LEN + 1 {
        return 0;
    }
    out[0] = Opcode::Err as u8;
    out[1] = port_id;
    out[2] = seq;
    out[3] = status as u8;
    4
}

/// Encodes an [`Opcode::CapsResp`] frame (`[has_tx: u8][ports: u8][freq_min: u32][freq_max: u32][rx_hz: u32][tx_hz: u32][target_utf8...]`).
#[must_use]
pub fn encode_caps_resp(seq: u8, caps: RadioCaps, num_ports: u8, out: &mut [u8]) -> usize {
    let name = caps.target.as_bytes();
    let total = RPC_HDR_LEN + 18 + name.len();
    if out.len() < total {
        return 0;
    }
    out[0] = Opcode::CapsResp as u8;
    out[1] = GLOBAL_PORT;
    out[2] = seq;
    out[3] = u8::from(caps.has_tx);
    out[4] = num_ports;
    out[5..9].copy_from_slice(&caps.freq_min_khz.to_le_bytes());
    out[9..13].copy_from_slice(&caps.freq_max_khz.to_le_bytes());
    out[13..17].copy_from_slice(&caps.rx_rate_hz.to_le_bytes());
    out[17..21].copy_from_slice(&caps.tx_rate_hz.to_le_bytes());
    out[21..total].copy_from_slice(name);
    total
}

/// Encodes an [`Opcode::SendResp`] frame (`8`-byte payload).
#[must_use]
pub fn encode_send_resp(port_id: u8, seq: u8, rep: TxReport, out: &mut [u8]) -> usize {
    let total = RPC_HDR_LEN + 8;
    if out.len() < total {
        return 0;
    }
    out[0] = Opcode::SendResp as u8;
    out[1] = port_id;
    out[2] = seq;
    out[3] = u8::from(rep.acked);
    out[4] = rep.retries;
    out[5..9].copy_from_slice(&rep.rtt_us.to_le_bytes());
    let snr = rep.peer_snr_db_q4.unwrap_or(i16::MIN);
    out[9..11].copy_from_slice(&snr.to_le_bytes());
    total
}

/// Encodes an [`Opcode::RxEvent`] frame carrying `src_bytes`, [`RxMeta`], and `payload`.
#[must_use]
pub fn encode_rx_event(
    port_id: u8,
    seq: u8,
    src_bytes: &[u8],
    meta: RxMeta,
    payload: &[u8],
    out: &mut [u8],
) -> usize {
    let total = RPC_HDR_LEN + 1 + src_bytes.len() + 5 + payload.len();
    if out.len() < total || src_bytes.len() > 16 {
        return 0;
    }
    out[0] = Opcode::RxEvent as u8;
    out[1] = port_id;
    out[2] = seq;
    out[3] = src_bytes.len() as u8;
    let mut pos = 4;
    out[pos..pos + src_bytes.len()].copy_from_slice(src_bytes);
    pos += src_bytes.len();
    out[pos] = meta.rssi_dbm as u8;
    pos += 1;
    out[pos..pos + 2].copy_from_slice(&meta.snr_db_q4.to_le_bytes());
    pos += 2;
    out[pos..pos + 2].copy_from_slice(&meta.cfo_khz.to_le_bytes());
    pos += 2;
    out[pos..pos + payload.len()].copy_from_slice(payload);
    total
}

/// Encodes an [`Opcode::StatsResp`] frame (`29`-byte payload).
#[must_use]
pub fn encode_stats_resp(port_id: u8, seq: u8, stats: LinkStats, out: &mut [u8]) -> usize {
    let total = RPC_HDR_LEN + 29;
    if out.len() < total {
        return 0;
    }
    out[0] = Opcode::StatsResp as u8;
    out[1] = port_id;
    out[2] = seq;
    out[3..7].copy_from_slice(&stats.tx_ok.to_le_bytes());
    out[7..11].copy_from_slice(&stats.tx_retries.to_le_bytes());
    out[11..15].copy_from_slice(&stats.tx_fail.to_le_bytes());
    out[15..19].copy_from_slice(&stats.rx_ok.to_le_bytes());
    out[19..23].copy_from_slice(&stats.rx_crc_err.to_le_bytes());
    out[23..27].copy_from_slice(&stats.last_rtt_us.to_le_bytes());
    out[27] = stats.last_meta.rssi_dbm as u8;
    out[28..30].copy_from_slice(&stats.last_meta.snr_db_q4.to_le_bytes());
    out[30..32].copy_from_slice(&stats.last_meta.cfo_khz.to_le_bytes());
    total
}

/// Encodes an [`Opcode::SpectrumResp`] frame (`83` × `i16 LE` = `166` payload bytes).
#[must_use]
pub fn encode_spectrum_resp(seq: u8, bins_q4: &[i16; ISM_BINS], out: &mut [u8]) -> usize {
    let total = RPC_HDR_LEN + ISM_BINS * 2;
    if out.len() < total {
        return 0;
    }
    out[0] = Opcode::SpectrumResp as u8;
    out[1] = GLOBAL_PORT;
    out[2] = seq;
    for (i, &val) in bins_q4.iter().enumerate() {
        let off = RPC_HDR_LEN + i * 2;
        out[off..off + 2].copy_from_slice(&val.to_le_bytes());
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_configs_and_responses_roundtrip() {
        let cc = Cc2510WireCfg {
            channel: 75,
            profile_id: 2,
            sync16: 0xD391,
            net_id: 0x1337,
            rx_gain: 50,
            tx_amp: 192,
        };
        assert_eq!(Cc2510WireCfg::from_bytes(&cc.to_bytes()), Some(cc));

        let sl = SdrLinkWireCfg {
            freq_khz: 2_475_000,
            net_id: 0x1337,
            node_addr: 0x0012,
            mcs: 6,
            ack_mode: 1,
            rx_gain: 50,
            tx_amp: 176,
        };
        assert_eq!(SdrLinkWireCfg::from_bytes(&sl.to_bytes()), Some(sl));

        let zb = ZigbeeWireCfg {
            channel: 26,
            pan_id: 0x1A2B,
            short_addr: 0x0001,
            auto_ack: 1,
            rx_gain: 50,
            tx_amp: 192,
        };
        assert_eq!(ZigbeeWireCfg::from_bytes(&zb.to_bytes()), Some(zb));

        let mut buf = [0u8; MAX_RPC_FRAME];
        let bins = [-800i16; ISM_BINS];
        let n = encode_spectrum_resp(9, &bins, &mut buf);
        assert_eq!(n, RPC_HDR_LEN + 166);
        let (hdr, pay) = decode_rpc_header(&buf[..n]).expect("hdr");
        assert_eq!(hdr.opcode, Opcode::SpectrumResp);
        assert_eq!(hdr.seq, 9);
        assert_eq!(pay.len(), 166);
    }
}
