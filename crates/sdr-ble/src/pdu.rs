//! Bluetooth Core Spec Vol 6 Part B BLE whitening (`x^7 + x^4 + 1`), 24-bit CRC
//! (`0x00065B`), and zero-heap Advertising Channel PDU builder/parser.

/// Standard BLE Advertising Channel Access Address (`0x8E89_BED6`, transmitted LSB-first).
pub const ADV_ACCESS_ADDR: u32 = 0x8E89_BED6;

/// Standard BLE Advertising Channel 24-bit CRC initialization value (`0x555555`).
pub const ADV_CRC_INIT: u32 = 0x0055_5555;

/// Maximum BLE PDU payload bytes supported inline (covers all legacy `<= 37 B` Adv PDUs
/// plus compact BLE 5 extended/data PDUs up to `64 B`).
pub const MAX_BLE_PDU_PAYLOAD: usize = 64;

/// BLE Advertising Channel PDU type (`Header[0]` bits `3..0`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AdvPduType {
    /// Connectable undirected advertising (`0x0`).
    AdvInd = 0x0,
    /// Connectable directed advertising (`0x1`).
    AdvDirectInd = 0x1,
    /// Non-connectable undirected advertising (`0x2`).
    AdvNonconnInd = 0x2,
    /// Scan request (`0x3`).
    ScanReq = 0x3,
    /// Scan response (`0x4`).
    ScanRsp = 0x4,
    /// Connection indication (`0x5`).
    ConnectInd = 0x5,
    /// Scannable undirected advertising (`0x6`).
    AdvScanInd = 0x6,
    /// Extended advertising (`0x7`).
    AdvExtInd = 0x7,
}

impl AdvPduType {
    /// Decodes the 4-bit PDU type from header byte 0.
    #[must_use]
    pub const fn from_u8(v: u8) -> Option<Self> {
        match v & 0x0F {
            0x0 => Some(Self::AdvInd),
            0x1 => Some(Self::AdvDirectInd),
            0x2 => Some(Self::AdvNonconnInd),
            0x3 => Some(Self::ScanReq),
            0x4 => Some(Self::ScanRsp),
            0x5 => Some(Self::ConnectInd),
            0x6 => Some(Self::AdvScanInd),
            0x7 => Some(Self::AdvExtInd),
            _ => None,
        }
    }

    /// Short human-readable label.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::AdvInd => "ADV_IND",
            Self::AdvDirectInd => "ADV_DIRECT",
            Self::AdvNonconnInd => "ADV_NONCONN",
            Self::ScanReq => "SCAN_REQ",
            Self::ScanRsp => "SCAN_RSP",
            Self::ConnectInd => "CONNECT_IND",
            Self::AdvScanInd => "ADV_SCAN",
            Self::AdvExtInd => "ADV_EXT",
        }
    }
}

/// Decoded and 24-bit CRC-verified BLE packet (zero heap).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlePacket {
    /// BLE channel index (`0..=39`) on which the packet was received.
    pub channel: u8,
    /// Matched 32-bit Access Address.
    pub access_addr: u32,
    /// Raw PDU header byte 0 (`type | ChSel | TxAdd | RxAdd`).
    pub hdr0: u8,
    /// Raw PDU header byte 1 (`length`).
    pub hdr1: u8,
    /// Verified 24-bit CRC value.
    pub crc24: u32,
    /// Valid PDU payload byte count (`<= MAX_BLE_PDU_PAYLOAD`).
    pub payload_len: u8,
    /// Inline PDU payload bytes (`&payload[..payload_len as usize]`).
    pub payload: [u8; MAX_BLE_PDU_PAYLOAD],
}

impl BlePacket {
    /// Returns the decoded [`AdvPduType`] (for advertising-channel packets).
    #[must_use]
    pub const fn adv_type(&self) -> Option<AdvPduType> {
        AdvPduType::from_u8(self.hdr0)
    }

    /// Returns `true` if `TxAdd` bit (random advertiser address) is set.
    #[must_use]
    pub const fn tx_addr_random(&self) -> bool {
        (self.hdr0 & (1 << 6)) != 0
    }

    /// Returns the valid PDU payload slice (`[AdvA(6), AdvData...]` for `ADV_*`).
    #[must_use]
    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.payload_len)]
    }

    /// Extracts the 6-byte advertiser MAC address in standard display order (`MSB..LSB`,
    /// reversed from on-air little-endian `AdvA`) when present.
    #[must_use]
    pub fn adv_mac(&self) -> Option<[u8; 6]> {
        if usize::from(self.payload_len) < 6 {
            return None;
        }
        let p = &self.payload;
        Some([p[5], p[4], p[3], p[2], p[1], p[0]])
    }

    /// Returns the `AdvData` slice after the 6-byte `AdvA` MAC address.
    #[must_use]
    pub fn adv_data(&self) -> &[u8] {
        let n = usize::from(self.payload_len);
        if n > 6 { &self.payload[6..n] } else { &[] }
    }

    /// Extracts the Complete (`0x09`) or Shortened (`0x08`) Local Name AD structure if present.
    #[must_use]
    pub fn local_name(&self) -> Option<&str> {
        let data = self.adv_data();
        let mut i = 0usize;
        while i < data.len() {
            let len = usize::from(data[i]);
            if len == 0 || i + 1 + len > data.len() {
                break;
            }
            let ad_type = data[i + 1];
            if ad_type == 0x08 || ad_type == 0x09 {
                return core::str::from_utf8(&data[i + 2..i + 1 + len]).ok();
            }
            i += 1 + len;
        }
        None
    }

    /// Extracts the 16-bit Bluetooth SIG Company ID from a Manufacturer Specific Data
    /// (`0xFF`) AD structure if present (e.g. `0x004C` = Apple, `0x00E0` = Google,
    /// `0x0006` = Microsoft, `0x0075` = Samsung).
    #[must_use]
    pub fn manufacturer_id(&self) -> Option<u16> {
        let data = self.adv_data();
        let mut i = 0usize;
        while i < data.len() {
            let len = usize::from(data[i]);
            if len == 0 || i + 1 + len > data.len() {
                break;
            }
            if data[i + 1] == 0xFF && len >= 3 {
                return Some(u16::from_le_bytes([data[i + 2], data[i + 3]]));
            }
            i += 1 + len;
        }
        None
    }
}

/// Applies Bluetooth Core Spec Vol 6 Part B §3.2 7-bit LFSR whitening (`x^7 + x^4 + 1`)
/// in place to `data` (PDU + 3-byte CRC) for BLE channel index `channel` (`0..=39`).
///
/// Self-inverse: calling `ble_whiten_inplace` twice restores the original bytes.
pub fn ble_whiten_inplace(channel: u8, data: &mut [u8]) {
    // State bit `k` holds LFSR position `k` (`pos0 = 1`, `pos1..6 = ch bits 5..0`).
    let mut lfsr = 0x01u8;
    for bit_pos in 0..6u8 {
        if ((channel >> (5 - bit_pos)) & 1) != 0 {
            lfsr |= 1u8 << (bit_pos + 1);
        }
    }

    for byte in data.iter_mut() {
        let mut mask = 0u8;
        for b in 0..8u8 {
            let fb = (lfsr >> 6) & 1;
            if fb != 0 {
                mask |= 1u8 << b;
                lfsr = ((lfsr << 1) & 0x7F) ^ 0x11;
            } else {
                lfsr = (lfsr << 1) & 0x7F;
            }
        }
        *byte ^= mask;
    }
}

/// Computes the exact 24-bit BLE CRC (`x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1`,
/// poly `0x00065B`) over `pdu` (LSB-first per byte) starting from `crc_init`
/// (`ADV_CRC_INIT = 0x555555` on advertising channels).
#[must_use]
pub fn ble_crc24(pdu: &[u8], crc_init: u32) -> u32 {
    let mut crc = crc_init & 0x00FF_FFFF;
    for &byte in pdu {
        for bit in 0..8u8 {
            let in_bit = u32::from((byte >> bit) & 1);
            let fb = ((crc >> 23) ^ in_bit) & 1;
            crc = (crc << 1) & 0x00FF_FFFF;
            if fb != 0 {
                crc ^= 0x0000_065B;
            }
        }
    }
    crc
}

/// Encodes a 24-bit BLE CRC into its 3 on-air bytes (MSB `pos23` transmitted first).
#[must_use]
pub const fn crc24_to_wire_bytes(crc: u32) -> [u8; 3] {
    [
        ((crc >> 16) as u8).reverse_bits(),
        ((crc >> 8) as u8).reverse_bits(),
        (crc as u8).reverse_bits(),
    ]
}

/// Decodes 3 on-air BLE CRC bytes back into the 24-bit shift-register value.
#[must_use]
pub const fn wire_bytes_to_crc24(b: [u8; 3]) -> u32 {
    ((b[0].reverse_bits() as u32) << 16)
        | ((b[1].reverse_bits() as u32) << 8)
        | (b[2].reverse_bits() as u32)
}

/// Builds a complete de-whitened `[hdr0, hdr1, payload..., crc(3)]` BLE PDU into `out`.
/// Returns total PDU+CRC length (`5 + payload.len()`), or `0` on invalid input.
#[must_use]
pub fn build_adv_pdu(
    pdu_type: AdvPduType,
    tx_random: bool,
    payload: &[u8],
    crc_init: u32,
    out: &mut [u8],
) -> usize {
    let total = 2 + payload.len() + 3;
    if payload.len() > MAX_BLE_PDU_PAYLOAD || out.len() < total {
        return 0;
    }
    out[0] = (pdu_type as u8) | if tx_random { 1 << 6 } else { 0 };
    out[1] = payload.len() as u8;
    out[2..2 + payload.len()].copy_from_slice(payload);
    let crc = ble_crc24(&out[..2 + payload.len()], crc_init);
    out[2 + payload.len()..total].copy_from_slice(&crc24_to_wire_bytes(crc));
    total
}

/// Convenience builder for a standard `ADV_NONCONN_IND` beacon advertising `mac`
/// (standard display order `MSB..LSB`), `name` (Complete Local Name AD `0x09`), and
/// optional `custom_data` (Manufacturer Specific Data AD `0xFF`, company ID `0xFFFF`).
///
/// Writes `[hdr0, hdr1, AdvA(6), AdvData..., crc(3)]` into `out` and returns total bytes.
#[must_use]
pub fn build_adv_nonconn_pdu(
    mac: [u8; 6],
    name: &str,
    custom_data: &[u8],
    out: &mut [u8],
) -> usize {
    let mut pay = [0u8; 37];
    // On-air AdvA is little-endian (reversed from display MAC).
    for i in 0..6 {
        pay[i] = mac[5 - i];
    }
    let mut pos = 6usize;
    // Flags AD structure: General Discoverable + BR/EDR Not Supported (`0x06`).
    pay[pos] = 2;
    pay[pos + 1] = 0x01;
    pay[pos + 2] = 0x06;
    pos += 3;

    // Complete Local Name (`0x09`).
    let nb = name.as_bytes();
    if !nb.is_empty() && pos + 2 + nb.len() <= 37 {
        pay[pos] = (1 + nb.len()) as u8;
        pay[pos + 1] = 0x09;
        pay[pos + 2..pos + 2 + nb.len()].copy_from_slice(nb);
        pos += 2 + nb.len();
    }

    // Optional Manufacturer Specific Data (`0xFF`, test company ID `0xFFFF`).
    if !custom_data.is_empty() && pos + 4 + custom_data.len() <= 37 {
        pay[pos] = (3 + custom_data.len()) as u8;
        pay[pos + 1] = 0xFF;
        pay[pos + 2] = 0xFF;
        pay[pos + 3] = 0xFF;
        pay[pos + 4..pos + 4 + custom_data.len()].copy_from_slice(custom_data);
        pos += 4 + custom_data.len();
    }

    build_adv_pdu(
        AdvPduType::AdvNonconnInd,
        true,
        &pay[..pos],
        ADV_CRC_INIT,
        out,
    )
}

/// Verifies the 24-bit BLE CRC and parses a de-whitened `[hdr0, hdr1, payload..., crc(3)]`
/// buffer into [`BlePacket`].
#[must_use]
pub fn decode_ble_pdu(
    channel: u8,
    access_addr: u32,
    crc_init: u32,
    pdu_with_crc: &[u8],
) -> Option<BlePacket> {
    if pdu_with_crc.len() < 5 {
        return None;
    }
    let hdr0 = pdu_with_crc[0];
    let hdr1 = pdu_with_crc[1];
    let pay_len = usize::from(hdr1 & 0x3F);
    if pay_len > MAX_BLE_PDU_PAYLOAD || pdu_with_crc.len() < 2 + pay_len + 3 {
        return None;
    }
    let pdu_end = 2 + pay_len;
    let expected = ble_crc24(&pdu_with_crc[..pdu_end], crc_init);
    let got = wire_bytes_to_crc24([
        pdu_with_crc[pdu_end],
        pdu_with_crc[pdu_end + 1],
        pdu_with_crc[pdu_end + 2],
    ]);
    if got != expected {
        return None;
    }
    let mut payload = [0u8; MAX_BLE_PDU_PAYLOAD];
    payload[..pay_len].copy_from_slice(&pdu_with_crc[2..pdu_end]);
    Some(BlePacket {
        channel,
        access_addr,
        hdr0,
        hdr1,
        crc24: got,
        payload_len: pay_len as u8,
        payload,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ble_ch37_whitening_matches_core_spec_and_is_self_inverse() {
        // Known Bluetooth Core Spec Vol 6 Part B §3.2 ch 37 whitening sequence starts: 0x8D, 0xD2, 0x57, 0xA1, 0x3D.
        let mut z = [0u8; 5];
        ble_whiten_inplace(37, &mut z);
        assert_eq!(z, [0x8D, 0xD2, 0x57, 0xA1, 0x3D]);
        ble_whiten_inplace(37, &mut z);
        assert_eq!(z, [0u8; 5]);
    }

    #[test]
    fn ble_adv_beacon_crc24_and_ad_parser_roundtrip() {
        let mac = [0xDE, 0xAD, 0xBE, 0xEF, 0x13, 0x37];
        let mut pdu = [0u8; 64];
        let n = build_adv_nonconn_pdu(mac, "ESP32-SDR-RS", b"OK!", &mut pdu);
        assert!(n > 20);

        ble_whiten_inplace(37, &mut pdu[..n]);
        ble_whiten_inplace(37, &mut pdu[..n]);
        let pkt = decode_ble_pdu(37, ADV_ACCESS_ADDR, ADV_CRC_INIT, &pdu[..n]).expect("decode");
        assert_eq!(pkt.adv_type(), Some(AdvPduType::AdvNonconnInd));
        assert!(pkt.tx_addr_random());
        assert_eq!(pkt.adv_mac(), Some(mac));
        assert_eq!(pkt.local_name(), Some("ESP32-SDR-RS"));
        assert_eq!(pkt.manufacturer_id(), Some(0xFFFF));

        // Flip 1 bit -> 24-bit CRC must reject.
        pdu[7] ^= 0x04;
        assert!(decode_ble_pdu(37, ADV_ACCESS_ADDR, ADV_CRC_INIT, &pdu[..n]).is_none());
    }
}
