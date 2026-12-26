//! IEEE 802.15.4-2015 MAC frame builder, parser, and CRC-16-CCITT Kermit (`0x8408`) FCS.

/// Maximum IEEE 802.15.4 PSDU length in bytes (including 2-byte FCS).
pub const MAX_PSDU: usize = 127;

/// Maximum user payload inside a short-addressed PAN-compressed Data frame (`127 - 9 hdr - 2 fcs`).
pub const MAX_MAC_PAYLOAD: usize = 116;

/// Standard IEEE 802.15.4 broadcast short address (`0xFFFF`).
pub const BROADCAST_ADDR: u16 = 0xFFFF;

/// Standard IEEE 802.15.4 broadcast PAN ID (`0xFFFF`).
pub const BROADCAST_PAN: u16 = 0xFFFF;

/// IEEE 802.15.4 MAC frame type (`FCF` bits `2..0`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FrameType {
    /// Beacon frame (`0b000`).
    Beacon = 0,
    /// Data frame (`0b001`).
    Data = 1,
    /// Immediate Acknowledgement (`0b010`, 5-byte PSDU).
    Ack = 2,
    /// MAC Command (`0b011`).
    MacCmd = 3,
}

impl FrameType {
    /// Decodes a 3-bit FCF frame type.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v & 0x07 {
            0 => Some(Self::Beacon),
            1 => Some(Self::Data),
            2 => Some(Self::Ack),
            3 => Some(Self::MacCmd),
            _ => None,
        }
    }
}

/// Decoded IEEE 802.15.4 MAC header (supports short-addressed Data, Beacon, and Imm-ACK frames).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MacHeader {
    /// Frame type (`Beacon`, `Data`, `Ack`, `MacCmd`).
    pub frame_type: FrameType,
    /// Raw 16-bit Little-Endian Frame Control Field.
    pub fcf: u16,
    /// 8-bit MAC sequence number.
    pub seq: u8,
    /// Destination PAN ID (when present).
    pub dst_pan: Option<u16>,
    /// Destination 16-bit short address (when present).
    pub dst_short: Option<u16>,
    /// Source 16-bit short address (when present).
    pub src_short: Option<u16>,
    /// `true` if the `Ack Request` bit (`FCF` bit 5) is set.
    pub ack_request: bool,
}

/// Decoded, FCS-verified IEEE 802.15.4 frame (zero heap).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MacFrame {
    /// Parsed MAC header.
    pub hdr: MacHeader,
    /// Verified 16-bit IEEE 802.15.4 FCS.
    pub fcs: u16,
    /// Total PSDU length including 2-byte FCS (`5..=127`).
    pub psdu_len: u8,
    /// Valid MAC payload length (`<= MAX_PSDU - 2`).
    pub payload_len: u8,
    /// Inline MAC payload bytes (`&payload[..payload_len as usize]`).
    pub payload: [u8; MAX_PSDU],
}

impl MacFrame {
    /// Returns the valid MAC payload slice.
    #[must_use]
    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.payload_len)]
    }
}

/// Computes the exact IEEE 802.15.4-2015 16-bit FCS (`x^16 + x^12 + x^5 + 1`,
/// reflected `0x8408`, init `0x0000`, LSB-first).
#[must_use]
pub fn crc16_ieee802154(data: &[u8]) -> u16 {
    let mut crc = 0x0000u16;
    for &b in data {
        crc ^= u16::from(b);
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
        }
    }
    crc
}

/// Builds a standard 5-byte IEEE 802.15.4 Immediate-ACK PSDU (`[FCF=0x0002][seq][FCS]`).
#[must_use]
pub fn build_ack_frame(seq: u8) -> [u8; 5] {
    let mut out = [0x02, 0x00, seq, 0, 0];
    let fcs = crc16_ieee802154(&out[..3]).to_le_bytes();
    out[3] = fcs[0];
    out[4] = fcs[1];
    out
}

/// Builds a PAN-ID-compressed short-addressed IEEE 802.15.4 Data PSDU into `out`
/// (`[FCF(2)][seq(1)][dst_pan(2)][dst_short(2)][src_short(2)][payload][FCS(2)]`).
/// Returns total PSDU byte length (`0` if `payload` or `out` is invalid).
#[must_use]
pub fn build_data_frame(
    seq: u8,
    pan_id: u16,
    dst_short: u16,
    src_short: u16,
    ack_request: bool,
    payload: &[u8],
    out: &mut [u8],
) -> usize {
    let total = 9 + payload.len() + 2;
    if payload.len() > MAX_MAC_PAYLOAD || total > MAX_PSDU || out.len() < total {
        return 0;
    }
    // FCF: Data (1) | PanIdComp (1<<6) | AckReq (if set, 1<<5) | DstShort (2<<10) | SrcShort (2<<14).
    let fcf: u16 = 0x0001 | (1 << 6) | if ack_request { 1 << 5 } else { 0 } | (2 << 10) | (2 << 14);
    out[0..2].copy_from_slice(&fcf.to_le_bytes());
    out[2] = seq;
    out[3..5].copy_from_slice(&pan_id.to_le_bytes());
    out[5..7].copy_from_slice(&dst_short.to_le_bytes());
    out[7..9].copy_from_slice(&src_short.to_le_bytes());
    out[9..9 + payload.len()].copy_from_slice(payload);
    let fcs = crc16_ieee802154(&out[..9 + payload.len()]);
    out[9 + payload.len()..total].copy_from_slice(&fcs.to_le_bytes());
    total
}

/// Verifies the trailing 2-byte IEEE 802.15.4 FCS and parses `psdu` into [`MacFrame`].
/// Handles Imm-ACK, short-addressed Data/Beacon/MacCmd, and extended-address frames gracefully.
#[must_use]
pub fn decode_mac_frame(psdu: &[u8]) -> Option<MacFrame> {
    if psdu.len() < 5 || psdu.len() > MAX_PSDU {
        return None;
    }
    let body_len = psdu.len() - 2;
    let got_fcs = u16::from_le_bytes([psdu[body_len], psdu[body_len + 1]]);
    if got_fcs != crc16_ieee802154(&psdu[..body_len]) {
        return None;
    }

    let fcf = u16::from_le_bytes([psdu[0], psdu[1]]);
    let frame_type = FrameType::from_u8((fcf & 0x07) as u8)?;
    let ack_request = (fcf & (1 << 5)) != 0;
    let pan_comp = (fcf & (1 << 6)) != 0;
    let dst_mode = (fcf >> 10) & 0x03;
    let src_mode = (fcf >> 14) & 0x03;
    let seq = psdu[2];

    let mut pos = 3usize;
    let mut dst_pan = None;
    let mut dst_short = None;
    let mut src_short = None;

    if dst_mode == 2 {
        if pos + 4 > body_len {
            return None;
        }
        dst_pan = Some(u16::from_le_bytes([psdu[pos], psdu[pos + 1]]));
        dst_short = Some(u16::from_le_bytes([psdu[pos + 2], psdu[pos + 3]]));
        pos += 4;
    } else if dst_mode == 3 {
        if pos + 10 > body_len {
            return None;
        }
        dst_pan = Some(u16::from_le_bytes([psdu[pos], psdu[pos + 1]]));
        pos += 10;
    }

    if src_mode == 2 {
        if !pan_comp {
            if pos + 2 > body_len {
                return None;
            }
            if dst_pan.is_none() {
                dst_pan = Some(u16::from_le_bytes([psdu[pos], psdu[pos + 1]]));
            }
            pos += 2;
        }
        if pos + 2 > body_len {
            return None;
        }
        src_short = Some(u16::from_le_bytes([psdu[pos], psdu[pos + 1]]));
        pos += 2;
    } else if src_mode == 3 {
        let skip = if pan_comp { 8 } else { 10 };
        if pos + skip > body_len {
            return None;
        }
        pos += skip;
    }

    let pay_len = body_len.saturating_sub(pos);
    let mut payload = [0u8; MAX_PSDU];
    payload[..pay_len].copy_from_slice(&psdu[pos..pos + pay_len]);

    Some(MacFrame {
        hdr: MacHeader {
            frame_type,
            fcf,
            seq,
            dst_pan,
            dst_short,
            src_short,
            ack_request,
        },
        fcs: got_fcs,
        psdu_len: psdu.len() as u8,
        payload_len: pay_len as u8,
        payload,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ieee802154_known_ack_fcs_and_data_roundtrip() {
        // Known IEEE 802.15.4 Imm-ACK vector (seq = 0x55): [0x02, 0x00, 0x55] -> FCS verified.
        let ack = build_ack_frame(0x55);
        let dec_ack = decode_mac_frame(&ack).expect("decode ack");
        assert_eq!(dec_ack.hdr.frame_type, FrameType::Ack);
        assert_eq!(dec_ack.hdr.seq, 0x55);
        assert_eq!(dec_ack.payload_len, 0);

        let mut buf = [0u8; MAX_PSDU];
        let n = build_data_frame(42, 0x1A2B, 0x0001, 0x1234, true, b"ZIGBEE-OK!", &mut buf);
        assert_eq!(n, 9 + 10 + 2);
        let dec = decode_mac_frame(&buf[..n]).expect("decode data");
        assert_eq!(dec.hdr.frame_type, FrameType::Data);
        assert_eq!(dec.hdr.seq, 42);
        assert_eq!(dec.hdr.dst_pan, Some(0x1A2B));
        assert_eq!(dec.hdr.dst_short, Some(0x0001));
        assert_eq!(dec.hdr.src_short, Some(0x1234));
        assert!(dec.hdr.ack_request);
        assert_eq!(dec.payload_bytes(), b"ZIGBEE-OK!");

        // Flip 1 bit -> FCS must reject.
        buf[10] ^= 0x01;
        assert!(decode_mac_frame(&buf[..n]).is_none());
    }
}
