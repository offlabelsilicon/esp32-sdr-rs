//! `#![no_std]`, zero-heap USB CDC-NCM 1.0 NTB-16 framing and point-to-point L2↔L3
//! Ethernet-to-IP shim for driverless OS networking over native USB-OTG.
//!
//! Keeps raw IPv4/IPv6 packets on the RF air (zero 14-byte Ethernet headers and zero
//! ARP/ND broadcast traffic over radio) while presenting a standard USB CDC-NCM
//! Ethernet interface (`cdc_ncm` on Linux, native CDC-NCM on macOS/Windows):
//! - **NTB-16 codec ([`Ntb16Params`], [`Ntb16Builder`], [`Ntb16Decoder`]):** Spec-compliant
//!   USB CDC-NCM 1.0 framing (`NTH16` + `NDP16` `NCM0`) with 4-byte alignment and
//!   multi-datagram coalescing inside a caller-owned `<= 2,048 B` buffer.
//! - **Point-to-point L2↔L3 shim ([`EthL3Shim`]):** Answers IPv4 ARP requests and
//!   `ICMPv6` Neighbor Solicitations locally with a synthetic peer MAC, filters noisy L2
//!   multicast/broadcast, strips Ethernet headers and 60-byte Ethernet padding on TX,
//!   and wraps received IPv4/IPv6 packets with Ethernet headers on RX.

/// Ethernet header length in bytes (`dst_mac: 6`, `src_mac: 6`, `ethertype: 2`).
pub const ETH_HDR_LEN: usize = 14;

/// Default L3 IP MTU advertised through CDC-NCM (`1,280 B` IPv6 minimum MTU).
pub const NCM_IP_MTU: u16 = 1_280;

/// Maximum Ethernet frame size (`wMaxSegmentSize = 1,280 + 14 = 1,294 B`).
pub const NCM_ETH_MAX_SEGMENT: u16 = NCM_IP_MTU + ETH_HDR_LEN as u16;

/// Default maximum NTB-16 block size (both IN and OUT) in bytes.
pub const NCM_NTB_MAX_SIZE: usize = 2_048;

/// Maximum datagrams tracked per single NTB-16 build (large enough for a full 15-packet
/// small-ACK `SAR_BATCH` plus a local Proxy-ARP / ND reply without dropping any datagram).
pub const NCM_MAX_DATAGRAMS: usize = 24;

/// `NTH16` signature (`"NCMH"` little-endian `0x484D_434E`).
pub const NTH16_SIG: [u8; 4] = *b"NCMH";
/// `NDP16` signature without CRC-32 (`"NCM0"` little-endian `0x304D_434E`).
pub const NDP16_SIG_NO_CRC: [u8; 4] = *b"NCM0";
/// `NDP16` signature with CRC-32 (`"NCM1"` little-endian `0x314D_434E`).
pub const NDP16_SIG_CRC: [u8; 4] = *b"NCM1";

/// Length of an `NTH16` header in bytes.
pub const NTH16_LEN: usize = 12;
/// Length of an `NDP16` fixed prefix (`dwSignature` + `wLength` + `wNextNdpIndex`).
pub const NDP16_HDR_LEN: usize = 8;
/// Length of the `GET_NTB_PARAMETERS` response (USB CDC-NCM 1.0 Table 6-3).
pub const NTB_PARAMETERS_LEN: usize = 28;

const ETHERTYPE_IPV4: u16 = 0x0800;
const ETHERTYPE_ARP: u16 = 0x0806;
const ETHERTYPE_IPV6: u16 = 0x86DD;

const ARP_FRAME_LEN: usize = ETH_HDR_LEN + 28;
const IPV6_HDR_LEN: usize = 40;
const ICMPV6_NA_LEN: usize = 32;
const NA_FRAME_LEN: usize = ETH_HDR_LEN + IPV6_HDR_LEN + ICMPV6_NA_LEN;

/// USB CDC-NCM 1.0 `GET_NTB_PARAMETERS` descriptor values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ntb16Params {
    /// Maximum IN NTB size in bytes (`dwNtbInMaxSize`, `>= 2048` per NCM 1.0).
    pub ntb_in_max_size: u32,
    /// Maximum OUT NTB size in bytes (`dwNtbOutMaxSize`, `>= 2048` per NCM 1.0).
    pub ntb_out_max_size: u32,
    /// Maximum datagrams per OUT NTB (`wNtbOutMaxDatagrams`).
    pub ntb_out_max_datagrams: u16,
}

impl Default for Ntb16Params {
    fn default() -> Self {
        Self::STANDARD
    }
}

impl Ntb16Params {
    /// Standard 2,048-byte NTB-16 parameters (4-byte alignment, up to 8 datagrams/NTB).
    pub const STANDARD: Self = Self {
        ntb_in_max_size: NCM_NTB_MAX_SIZE as u32,
        ntb_out_max_size: NCM_NTB_MAX_SIZE as u32,
        ntb_out_max_datagrams: NCM_MAX_DATAGRAMS as u16,
    };

    /// Encodes the 28-byte `GET_NTB_PARAMETERS` response payload (USB CDC-NCM 1.0 Table 6-3).
    #[must_use]
    pub const fn encode_response(self) -> [u8; NTB_PARAMETERS_LEN] {
        let in_sz = self.ntb_in_max_size.to_le_bytes();
        let out_sz = self.ntb_out_max_size.to_le_bytes();
        let out_max_dg = self.ntb_out_max_datagrams.to_le_bytes();
        [
            0x1C,
            0x00, // wLength = 28
            0x01,
            0x00, // bmNtbFormatsSupported = NTB-16 only
            in_sz[0],
            in_sz[1],
            in_sz[2],
            in_sz[3], // dwNtbInMaxSize
            0x04,
            0x00, // wNdpInDivisor = 4
            0x00,
            0x00, // wNdpInPayloadRemainder = 0
            0x04,
            0x00, // wNdpInAlignment = 4
            0x00,
            0x00, // wReserved
            out_sz[0],
            out_sz[1],
            out_sz[2],
            out_sz[3], // dwNtbOutMaxSize
            0x04,
            0x00, // wNdpOutDivisor = 4
            0x00,
            0x00, // wNdpOutPayloadRemainder = 0
            0x04,
            0x00, // wNdpOutAlignment = 4
            out_max_dg[0],
            out_max_dg[1], // wNtbOutMaxDatagrams
        ]
    }
}

/// Aligns `v` up to the next multiple of 4.
#[inline]
const fn align4(v: usize) -> usize {
    (v + 3) & !3
}

/// Zero-heap builder for an outgoing USB CDC-NCM 1.0 NTB-16 block (`NCM0`).
///
/// Lays out `NTH16` at offset `0`, 4-byte-aligned Ethernet datagrams starting at offset `12`,
/// and the trailing `NDP16` pointer table after the final datagram.
pub struct Ntb16Builder<'a> {
    buf: &'a mut [u8],
    cap: usize,
    seq: u16,
    data_end: usize,
    count: usize,
    entries: [(u16, u16); NCM_MAX_DATAGRAMS],
}

impl<'a> Ntb16Builder<'a> {
    /// Starts building an NTB-16 inside `buf[..max_size.min(buf.len())]`.
    /// Returns `None` if the buffer cannot hold even an empty header + NDP.
    #[must_use]
    pub fn new(buf: &'a mut [u8], max_size: usize, seq: u16) -> Option<Self> {
        let cap = max_size.min(buf.len()).min(u16::MAX as usize);
        if cap < NTH16_LEN + NDP16_HDR_LEN + 8 {
            return None;
        }
        Some(Self {
            buf,
            cap,
            seq,
            data_end: NTH16_LEN,
            count: 0,
            entries: [(0, 0); NCM_MAX_DATAGRAMS],
        })
    }

    /// Returns the number of Ethernet datagrams currently staged in this NTB.
    #[must_use]
    #[inline]
    pub const fn count(&self) -> usize {
        self.count
    }

    /// Returns the number of datagram table slots still available in this NTB.
    #[must_use]
    #[inline]
    pub const fn remaining_slots(&self) -> usize {
        NCM_MAX_DATAGRAMS - self.count
    }

    /// Returns `true` if a datagram of `len` bytes can still fit along with the NDP16 table.
    #[must_use]
    #[inline]
    pub const fn can_fit(&self, len: usize) -> bool {
        if len == 0 || len > u16::MAX as usize || self.count >= NCM_MAX_DATAGRAMS {
            return false;
        }
        let start = align4(self.data_end);
        let ndp_start = align4(start.saturating_add(len));
        // NDP16 = 8-byte header + (count + 1) datagram entries + 1 zero terminator (4 B each).
        let ndp_len = NDP16_HDR_LEN + (self.count + 2) * 4;
        ndp_start.saturating_add(ndp_len) <= self.cap
    }

    /// Appends one complete Ethernet frame to the NTB. Returns `false` if it does not fit.
    pub fn try_push(&mut self, eth_frame: &[u8]) -> bool {
        if !self.can_fit(eth_frame.len()) {
            return false;
        }
        let start = align4(self.data_end);
        for slot in &mut self.buf[self.data_end..start] {
            *slot = 0;
        }
        let end = start + eth_frame.len();
        self.buf[start..end].copy_from_slice(eth_frame);
        self.entries[self.count] = (start as u16, eth_frame.len() as u16);
        self.count += 1;
        self.data_end = end;
        true
    }

    /// Finalizes `NTH16` and the trailing `NDP16` table, returning total NTB byte length
    /// (`0` if no datagrams were pushed).
    #[must_use]
    pub fn finish(self) -> usize {
        if self.count == 0 {
            return 0;
        }
        let ndp_start = align4(self.data_end);
        for slot in &mut self.buf[self.data_end..ndp_start] {
            *slot = 0;
        }
        let ndp_len = NDP16_HDR_LEN + (self.count + 1) * 4;
        let total_len = ndp_start + ndp_len;

        // Write NTH16 header (12 bytes).
        self.buf[0..4].copy_from_slice(&NTH16_SIG);
        self.buf[4..6].copy_from_slice(&(NTH16_LEN as u16).to_le_bytes());
        self.buf[6..8].copy_from_slice(&self.seq.to_le_bytes());
        self.buf[8..10].copy_from_slice(&(total_len as u16).to_le_bytes());
        self.buf[10..12].copy_from_slice(&(ndp_start as u16).to_le_bytes());

        // Write NDP16 header + pointer table + (0, 0) terminator.
        self.buf[ndp_start..ndp_start + 4].copy_from_slice(&NDP16_SIG_NO_CRC);
        self.buf[ndp_start + 4..ndp_start + 6].copy_from_slice(&(ndp_len as u16).to_le_bytes());
        self.buf[ndp_start + 6..ndp_start + 8].copy_from_slice(&0u16.to_le_bytes());
        let mut p = ndp_start + NDP16_HDR_LEN;
        for &(idx, len) in &self.entries[..self.count] {
            self.buf[p..p + 2].copy_from_slice(&idx.to_le_bytes());
            self.buf[p + 2..p + 4].copy_from_slice(&len.to_le_bytes());
            p += 4;
        }
        self.buf[p..p + 4].fill(0);
        total_len
    }
}

/// Inspects the `NTH16` header of an incoming USB Bulk OUT NTB-16 transfer and returns
/// its declared `wBlockLength` (or `None` if fewer than 12 bytes have arrived or the
/// signature/header length is invalid).
#[must_use]
pub fn peek_ntb16_block_len(buf: &[u8]) -> Option<usize> {
    if buf.len() < NTH16_LEN {
        return None;
    }
    if buf[0..4] != NTH16_SIG {
        return None;
    }
    let hdr_len = u16::from_le_bytes([buf[4], buf[5]]);
    if hdr_len as usize != NTH16_LEN {
        return None;
    }
    Some(usize::from(u16::from_le_bytes([buf[8], buf[9]])))
}

/// Zero-copy, bounded-iteration decoder for an incoming USB CDC-NCM 1.0 NTB-16 block.
///
/// Walks up to 8 chained `NDP16` tables (`NCM0` or `NCM1`) and yields each validated
/// Ethernet datagram slice in order without allocating.
#[derive(Clone, Copy, Debug)]
pub struct Ntb16Decoder<'a> {
    ntb: &'a [u8],
    ndp_off: usize,
    entry_off: usize,
    ndp_end: usize,
    next_ndp: usize,
    has_crc: bool,
    ndps_visited: u8,
}

impl<'a> Ntb16Decoder<'a> {
    /// Parses `NTH16` and positions the cursor on the first `NDP16` table.
    /// Returns `None` if `raw` does not begin with a valid `NTH16` header.
    #[must_use]
    pub fn new(raw: &'a [u8]) -> Option<Self> {
        let declared_len = peek_ntb16_block_len(raw)?;
        let ntb_len = if declared_len == 0 {
            raw.len()
        } else if declared_len <= raw.len() && declared_len >= NTH16_LEN {
            declared_len
        } else {
            return None;
        };
        let ntb = &raw[..ntb_len];
        let first_ndp = usize::from(u16::from_le_bytes([ntb[10], ntb[11]]));
        let mut dec = Self {
            ntb,
            ndp_off: 0,
            entry_off: 0,
            ndp_end: 0,
            next_ndp: first_ndp,
            has_crc: false,
            ndps_visited: 0,
        };
        dec.load_next_ndp();
        Some(dec)
    }

    fn load_next_ndp(&mut self) -> bool {
        let off = self.next_ndp;
        self.next_ndp = 0;
        self.ndp_off = 0;
        self.entry_off = 0;
        self.ndp_end = 0;
        if off < NTH16_LEN || off + NDP16_HDR_LEN > self.ntb.len() || self.ndps_visited >= 8 {
            return false;
        }
        let sig = &self.ntb[off..off + 4];
        let has_crc = if sig == NDP16_SIG_NO_CRC {
            false
        } else if sig == NDP16_SIG_CRC {
            true
        } else {
            return false;
        };
        let ndp_len = usize::from(u16::from_le_bytes([self.ntb[off + 4], self.ntb[off + 5]]));
        if ndp_len < NDP16_HDR_LEN + 4 || off + ndp_len > self.ntb.len() {
            return false;
        }
        let next = usize::from(u16::from_le_bytes([self.ntb[off + 6], self.ntb[off + 7]]));
        self.ndp_off = off;
        self.entry_off = off + NDP16_HDR_LEN;
        self.ndp_end = off + ndp_len;
        self.next_ndp = next;
        self.has_crc = has_crc;
        self.ndps_visited += 1;
        true
    }

    /// Returns the next Ethernet datagram slice contained in this NTB, or `None` when exhausted.
    pub fn next_datagram(&mut self) -> Option<&'a [u8]> {
        loop {
            while self.entry_off + 4 <= self.ndp_end {
                let dg_idx = usize::from(u16::from_le_bytes([
                    self.ntb[self.entry_off],
                    self.ntb[self.entry_off + 1],
                ]));
                let dg_len = usize::from(u16::from_le_bytes([
                    self.ntb[self.entry_off + 2],
                    self.ntb[self.entry_off + 3],
                ]));
                self.entry_off += 4;
                if dg_idx == 0 && dg_len == 0 {
                    break;
                }
                if dg_idx < NTH16_LEN || dg_len == 0 {
                    continue;
                }
                let Some(dg_end) = dg_idx.checked_add(dg_len) else {
                    continue;
                };
                if dg_end > self.ntb.len() {
                    continue;
                }
                let payload_end = if self.has_crc {
                    if dg_len <= 4 {
                        continue;
                    }
                    dg_end - 4
                } else {
                    dg_end
                };
                return Some(&self.ntb[dg_idx..payload_end]);
            }
            if !self.load_next_ndp() {
                return None;
            }
        }
    }
}

/// Result of processing one host-originated Ethernet frame in [`EthL3Shim::handle_tx_eth`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EthL3Action<'a> {
    /// Unicast IPv4/IPv6 packet ready to be sent over the Layer-3 RF link (Ethernet header
    /// and any trailing 60-byte Ethernet padding already stripped).
    ForwardIp(&'a [u8]),
    /// Locally synthesized Ethernet reply (Proxy-ARP or `ICMPv6` Neighbor Advertisement)
    /// written into `reply_buf[..len]` — return directly to the USB host without touching RF.
    LocalReply(usize),
    /// Non-IP, multicast/broadcast chatter, or malformed frame dropped locally.
    Drop,
}

/// Point-to-point Ethernet ↔ Layer-3 IP shim for driverless USB CDC-NCM operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EthL3Shim {
    /// Locally administered unicast MAC presented to the USB host OS.
    pub host_mac: [u8; 6],
    /// Synthetic neighbor MAC used for local Proxy-ARP / `ICMPv6` NA and RX Ethernet headers.
    pub peer_mac: [u8; 6],
}

impl EthL3Shim {
    /// Derives deterministic, locally administered unicast `(host_mac, peer_mac)` from a
    /// 6-byte hardware base MAC (e.g. ESP32-S3 eFuse MAC).
    #[must_use]
    pub const fn from_base_mac(base_mac: [u8; 6]) -> Self {
        let mut host_mac = base_mac;
        // Set Locally Administered bit (bit 1), clear Multicast bit (bit 0).
        host_mac[0] = (host_mac[0] | 0x02) & !0x01;
        let mut peer_mac = host_mac;
        peer_mac[5] ^= 0x01;
        Self { host_mac, peer_mac }
    }

    /// Formats `self.host_mac` as a USB UTF-16LE String Descriptor (26 bytes: 2-byte header +
    /// 12 uppercase ASCII hex characters), as required for CDC Ethernet `iMACAddress`.
    #[must_use]
    pub const fn encode_mac_string_desc(&self) -> [u8; 26] {
        const HEX: &[u8; 16] = b"0123456789ABCDEF";
        let mut out = [0u8; 26];
        out[0] = 26;
        out[1] = 0x03; // STRING descriptor
        let mut i = 0;
        while i < 6 {
            let b = self.host_mac[i];
            out[2 + i * 4] = HEX[(b >> 4) as usize];
            out[4 + i * 4] = HEX[(b & 0x0F) as usize];
            i += 1;
        }
        out
    }

    /// Processes an Ethernet frame received from the USB host.
    pub fn handle_tx_eth<'a>(&self, eth: &'a [u8], reply_buf: &mut [u8]) -> EthL3Action<'a> {
        if eth.len() < ETH_HDR_LEN {
            return EthL3Action::Drop;
        }
        let ethertype = u16::from_be_bytes([eth[12], eth[13]]);
        let body = &eth[ETH_HDR_LEN..];
        match ethertype {
            ETHERTYPE_ARP => self.handle_arp(body, reply_buf),
            ETHERTYPE_IPV4 => {
                // Drop L2 broadcast/multicast (mDNS, SSDP, NetBIOS, IGMP).
                if (eth[0] & 0x01) != 0 || body.len() < 20 || (body[0] >> 4) != 4 {
                    return EthL3Action::Drop;
                }
                let total_len = usize::from(u16::from_be_bytes([body[2], body[3]]));
                if total_len < 20 || total_len > body.len() {
                    return EthL3Action::Drop;
                }
                EthL3Action::ForwardIp(&body[..total_len])
            }
            ETHERTYPE_IPV6 => {
                if body.len() < IPV6_HDR_LEN || (body[0] >> 4) != 6 {
                    return EthL3Action::Drop;
                }
                let pay_len = usize::from(u16::from_be_bytes([body[4], body[5]]));
                let total_len = IPV6_HDR_LEN + pay_len;
                if total_len > body.len() {
                    return EthL3Action::Drop;
                }
                let ip6 = &body[..total_len];
                // Answer `ICMPv6` Neighbor Solicitation (type 135) locally (solicited-node multicast).
                if ip6[6] == 58
                    && ip6[7] == 255
                    && pay_len >= 24
                    && ip6[IPV6_HDR_LEN] == 135
                    && ip6[IPV6_HDR_LEN + 1] == 0
                {
                    return self.synthesize_icmpv6_na(eth, ip6, reply_buf);
                }
                // Drop remaining L2 multicast (mDNS, Router Solicitations, MLD).
                if (eth[0] & 0x01) != 0 {
                    return EthL3Action::Drop;
                }
                EthL3Action::ForwardIp(ip6)
            }
            _ => EthL3Action::Drop,
        }
    }

    /// Wraps a raw IPv4 or IPv6 packet received from the radio into an Ethernet frame addressed
    /// to `self.host_mac` from `self.peer_mac`. Returns total Ethernet frame length.
    #[must_use]
    pub fn wrap_rx_ip(&self, ip: &[u8], eth_out: &mut [u8]) -> Option<usize> {
        let ver = ip.first()? >> 4;
        let ethertype = match ver {
            4 if ip.len() >= 20 => ETHERTYPE_IPV4,
            6 if ip.len() >= IPV6_HDR_LEN => ETHERTYPE_IPV6,
            _ => return None,
        };
        let total = ETH_HDR_LEN + ip.len();
        if total > eth_out.len() {
            return None;
        }
        eth_out[0..6].copy_from_slice(&self.host_mac);
        eth_out[6..12].copy_from_slice(&self.peer_mac);
        eth_out[12..14].copy_from_slice(&ethertype.to_be_bytes());
        eth_out[ETH_HDR_LEN..total].copy_from_slice(ip);
        Some(total)
    }

    /// Synthesizes a 42-byte Proxy-ARP reply for any IPv4 ARP request targeting a non-local IP.
    fn handle_arp<'a>(&self, arp: &[u8], reply_buf: &mut [u8]) -> EthL3Action<'a> {
        if arp.len() < 28 || reply_buf.len() < ARP_FRAME_LEN {
            return EthL3Action::Drop;
        }
        let htype = u16::from_be_bytes([arp[0], arp[1]]);
        let ptype = u16::from_be_bytes([arp[2], arp[3]]);
        let hlen = arp[4];
        let plen = arp[5];
        let oper = u16::from_be_bytes([arp[6], arp[7]]);
        if htype != 1 || ptype != ETHERTYPE_IPV4 || hlen != 6 || plen != 4 || oper != 1 {
            return EthL3Action::Drop;
        }
        let sender_mac = &arp[8..14];
        let sender_ip = &arp[14..18];
        let target_ip = &arp[24..28];
        // Ignore ARP probes (`sender_ip == 0.0.0.0`) and gratuitous/self-ARP (`sender_ip == target_ip`).
        if sender_ip == [0, 0, 0, 0] || sender_ip == target_ip {
            return EthL3Action::Drop;
        }
        reply_buf[0..6].copy_from_slice(sender_mac);
        reply_buf[6..12].copy_from_slice(&self.peer_mac);
        reply_buf[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
        let out = &mut reply_buf[ETH_HDR_LEN..ARP_FRAME_LEN];
        out[0..2].copy_from_slice(&1u16.to_be_bytes());
        out[2..4].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
        out[4] = 6;
        out[5] = 4;
        out[6..8].copy_from_slice(&2u16.to_be_bytes()); // ARP Reply
        out[8..14].copy_from_slice(&self.peer_mac);
        out[14..18].copy_from_slice(target_ip);
        out[18..24].copy_from_slice(sender_mac);
        out[24..28].copy_from_slice(sender_ip);
        EthL3Action::LocalReply(ARP_FRAME_LEN)
    }

    /// Synthesizes an 86-byte `ICMPv6` Neighbor Advertisement (RFC 4861) with `peer_mac`
    /// as the Target Link-Layer Address option so IPv6 works locally without RF ND chatter.
    fn synthesize_icmpv6_na<'a>(
        &self,
        eth: &[u8],
        ip6: &[u8],
        reply_buf: &mut [u8],
    ) -> EthL3Action<'a> {
        if reply_buf.len() < NA_FRAME_LEN {
            return EthL3Action::Drop;
        }
        let req_src_ip = &ip6[8..24];
        let target_ip = &ip6[IPV6_HDR_LEN + 8..IPV6_HDR_LEN + 24];
        // Ignore Duplicate Address Detection (DAD: unspecified source `::`) and multicast targets.
        if req_src_ip == [0u8; 16] || target_ip[0] == 0xFF {
            return EthL3Action::Drop;
        }
        let req_eth_src = &eth[6..12];
        reply_buf[0..6].copy_from_slice(req_eth_src);
        reply_buf[6..12].copy_from_slice(&self.peer_mac);
        reply_buf[12..14].copy_from_slice(&ETHERTYPE_IPV6.to_be_bytes());

        let ip_out = &mut reply_buf[ETH_HDR_LEN..ETH_HDR_LEN + IPV6_HDR_LEN];
        ip_out.fill(0);
        ip_out[0] = 0x60; // IPv6 version 6
        ip_out[4..6].copy_from_slice(&(ICMPV6_NA_LEN as u16).to_be_bytes());
        ip_out[6] = 58; // Next Header = `ICMPv6`
        ip_out[7] = 255; // Hop Limit = 255 (mandatory for ND)
        ip_out[8..24].copy_from_slice(target_ip);
        ip_out[24..40].copy_from_slice(req_src_ip);

        let icmp = &mut reply_buf[ETH_HDR_LEN + IPV6_HDR_LEN..NA_FRAME_LEN];
        icmp.fill(0);
        icmp[0] = 136; // Neighbor Advertisement
        icmp[1] = 0;
        // Flags: Solicited (0x40) | Override (0x20) = 0x60.
        icmp[4] = 0x60;
        icmp[8..24].copy_from_slice(target_ip);
        // Option: Target Link-Layer Address (type = 2, length = 1 unit of 8 bytes).
        icmp[24] = 2;
        icmp[25] = 1;
        icmp[26..32].copy_from_slice(&self.peer_mac);

        let csum = icmpv6_checksum(target_ip, req_src_ip, icmp);
        icmp[2..4].copy_from_slice(&csum.to_be_bytes());
        EthL3Action::LocalReply(NA_FRAME_LEN)
    }
}

/// Accumulates big-endian 16-bit words into a one's-complement checksum accumulator.
fn add_be16_words(sum: &mut u32, bytes: &[u8]) {
    let mut i = 0;
    while i + 1 < bytes.len() {
        *sum += u32::from(u16::from_be_bytes([bytes[i], bytes[i + 1]]));
        i += 2;
    }
    if i < bytes.len() {
        *sum += u32::from(bytes[i]) << 8;
    }
}

/// Computes the RFC 4443 one's-complement `ICMPv6` checksum over the IPv6 pseudo-header + `icmp`.
fn icmpv6_checksum(src_ip: &[u8], dst_ip: &[u8], icmp: &[u8]) -> u16 {
    let mut sum = 0u32;
    add_be16_words(&mut sum, src_ip);
    add_be16_words(&mut sum, dst_ip);
    let len_be = (icmp.len() as u32).to_be_bytes();
    add_be16_words(&mut sum, &len_be);
    sum += 58u32; // Next Header = `ICMPv6`
    add_be16_words(&mut sum, icmp);
    while (sum >> 16) != 0 {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

/// Encodes the 8-byte USB CDC `NETWORK_CONNECTION` (`0x00`) Interrupt IN notification.
#[must_use]
pub const fn encode_network_connection(connected: bool, iface: u16) -> [u8; 8] {
    let idx = iface.to_le_bytes();
    [
        0xA1,
        0x00,
        if connected { 1 } else { 0 },
        0x00,
        idx[0],
        idx[1],
        0x00,
        0x00,
    ]
}

/// Canonical `(version, src_ip, dst_ip, src_port, dst_port)` flow key for an unfragmented
/// IPv4 or IPv6 TCP packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TcpFlowKey {
    /// IP version (`4` or `6`).
    pub version: u8,
    /// Source IP (IPv4 in `[0..4]` zero-padded, IPv6 in `[0..16]`).
    pub src_ip: [u8; 16],
    /// Destination IP (IPv4 in `[0..4]` zero-padded, IPv6 in `[0..16]`).
    pub dst_ip: [u8; 16],
    /// TCP source port.
    pub src_port: u16,
    /// TCP destination port.
    pub dst_port: u16,
}

/// Extracts the canonical [`TcpFlowKey`] for any unfragmented IPv4 or IPv6 TCP packet.
#[must_use]
pub fn tcp_flow_key(ip: &[u8]) -> Option<TcpFlowKey> {
    let ver = (*ip.first()?) >> 4;
    let mut src_ip = [0u8; 16];
    let mut dst_ip = [0u8; 16];
    let tcp_off = match ver {
        4 => {
            if ip.len() < 20 || ip[9] != 6 {
                return None;
            }
            if (u16::from_be_bytes([ip[6], ip[7]]) & 0x3FFF) != 0 {
                return None;
            }
            let ihl = usize::from(ip[0] & 0x0F) * 4;
            if ihl < 20 || ip.len() < ihl + 20 {
                return None;
            }
            src_ip[..4].copy_from_slice(&ip[12..16]);
            dst_ip[..4].copy_from_slice(&ip[16..20]);
            ihl
        }
        6 => {
            if ip.len() < 60 || ip[6] != 6 {
                return None;
            }
            src_ip.copy_from_slice(&ip[8..24]);
            dst_ip.copy_from_slice(&ip[24..40]);
            40
        }
        _ => return None,
    };
    Some(TcpFlowKey {
        version: ver,
        src_ip,
        dst_ip,
        src_port: u16::from_be_bytes([ip[tcp_off], ip[tcp_off + 1]]),
        dst_port: u16::from_be_bytes([ip[tcp_off + 2], ip[tcp_off + 3]]),
    })
}

/// Parsed metadata for a pure (0-payload, no-SACK, ACK-only) IPv4/IPv6 TCP ACK packet.
///
/// Shared by both the host `sdr-tun` scheduler and on-chip `bridge-usb-ncm` TX scheduling to
/// coalesce strictly advancing pure TCP ACKs on the same flow without dropping DUPACKs,
/// SACK blocks, window updates, or control flags (`SYN`/`FIN`/`RST`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PureTcpAck {
    /// Canonical TCP 4-tuple + IP version.
    pub flow: TcpFlowKey,
    /// TCP acknowledgement number.
    pub ack_num: u32,
    /// Advertised TCP receive window.
    pub window: u16,
}

impl PureTcpAck {
    /// Returns `true` if `self` strictly supersedes `older` on the exact same TCP 4-tuple
    /// and receive window (RFC-safe pure-ACK coalescing).
    #[must_use]
    pub fn supersedes(self, older: Self) -> bool {
        if self.flow != older.flow || self.window != older.window {
            return false;
        }
        let delta = self.ack_num.wrapping_sub(older.ack_num);
        delta > 0 && delta < 0x8000_0000
    }
}

/// Parses `ip` as a pure ACK-only TCP segment (no payload, no `SYN`/`FIN`/`RST`/`ECE`/`CWR`,
/// no IPv4 fragmentation, and no TCP SACK options).
#[must_use]
pub fn parse_pure_tcp_ack(ip: &[u8]) -> Option<PureTcpAck> {
    let flow = tcp_flow_key(ip)?;
    let (tcp_off, ip_total) = match flow.version {
        4 => {
            let ihl = usize::from(ip[0] & 0x0F) * 4;
            let total = usize::from(u16::from_be_bytes([ip[2], ip[3]]));
            if total < ihl + 20 || total > ip.len() {
                return None;
            }
            (ihl, total)
        }
        6 => {
            let pay_len = usize::from(u16::from_be_bytes([ip[4], ip[5]]));
            let total = 40 + pay_len;
            if pay_len < 20 || total > ip.len() {
                return None;
            }
            (40, total)
        }
        _ => return None,
    };
    let tcp = &ip[tcp_off..ip_total];
    let data_off = usize::from(tcp[12] >> 4) * 4;
    // Must be a pure zero-payload ACK (flags == 0x10, no SYN/FIN/RST/PSH/URG/ECE/CWR).
    if data_off < 20 || data_off != tcp.len() || tcp[13] != 0x10 {
        return None;
    }
    // Reject TCP SACK options (kind == 5) so selective-ACK recovery is never coalesced away.
    let mut opt = &tcp[20..data_off];
    while !opt.is_empty() {
        match opt[0] {
            0 => break,
            1 => opt = &opt[1..],
            5 => return None,
            _ => {
                if opt.len() < 2 {
                    return None;
                }
                let olen = usize::from(opt[1]);
                if olen < 2 || olen > opt.len() {
                    return None;
                }
                opt = &opt[olen..];
            }
        }
    }
    Some(PureTcpAck {
        flow,
        ack_num: u32::from_be_bytes([tcp[8], tcp[9], tcp[10], tcp[11]]),
        window: u16::from_be_bytes([tcp[14], tcp[15]]),
    })
}

/// Encodes the 16-byte USB CDC `CONNECTION_SPEED_CHANGE` (`0x2A`) Interrupt IN notification.
#[must_use]
pub const fn encode_speed_change(dl_bps: u32, ul_bps: u32, iface: u16) -> [u8; 16] {
    let idx = iface.to_le_bytes();
    let dl = dl_bps.to_le_bytes();
    let ul = ul_bps.to_le_bytes();
    [
        0xA1, 0x2A, 0x00, 0x00, idx[0], idx[1], 0x08, 0x00, dl[0], dl[1], dl[2], dl[3], ul[0],
        ul[1], ul[2], ul[3],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ntb16_roundtrip_multi_datagram_and_alignment() {
        let mut buf = [0xAAu8; NCM_NTB_MAX_SIZE];
        let mut b = Ntb16Builder::new(&mut buf, NCM_NTB_MAX_SIZE, 0x1234).expect("builder");
        let f1 = [0x11u8; 45]; // unaligned length
        let f2 = [0x22u8; 60];
        let f3 = [0x33u8; 1_294];
        assert!(b.try_push(&f1));
        assert!(b.try_push(&f2));
        assert!(b.try_push(&f3));
        assert_eq!(b.count(), 3);
        let ntb_len = b.finish();
        assert!(ntb_len <= NCM_NTB_MAX_SIZE);
        assert_eq!(peek_ntb16_block_len(&buf[..ntb_len]), Some(ntb_len));

        let mut dec = Ntb16Decoder::new(&buf[..ntb_len]).expect("decoder");
        assert_eq!(dec.next_datagram(), Some(&f1[..]));
        assert_eq!(dec.next_datagram(), Some(&f2[..]));
        assert_eq!(dec.next_datagram(), Some(&f3[..]));
        assert_eq!(dec.next_datagram(), None);
    }

    #[test]
    fn ntb16_decoder_handles_ncm1_crc_and_rejects_malformed_or_cyclic_ndp() {
        let mut buf = [0u8; 128];
        // Build a minimal NCM1 (with trailing 4-byte CRC) NTB manually.
        buf[0..4].copy_from_slice(&NTH16_SIG);
        buf[4..6].copy_from_slice(&12u16.to_le_bytes());
        buf[8..10].copy_from_slice(&64u16.to_le_bytes());
        buf[10..12].copy_from_slice(&32u16.to_le_bytes());
        buf[12..24].copy_from_slice(&[0x5Au8; 12]); // 8 B payload + 4 B CRC
        buf[32..36].copy_from_slice(&NDP16_SIG_CRC);
        buf[36..38].copy_from_slice(&16u16.to_le_bytes());
        // Cyclic pointer back to 32 must terminate safely (bounded to 8 NDPs).
        buf[38..40].copy_from_slice(&32u16.to_le_bytes());
        buf[40..42].copy_from_slice(&12u16.to_le_bytes());
        buf[42..44].copy_from_slice(&12u16.to_le_bytes());
        buf[44..48].fill(0);

        let mut dec = Ntb16Decoder::new(&buf[..64]).expect("ncm1 decoder");
        let mut count = 0;
        while let Some(dg) = dec.next_datagram() {
            assert_eq!(dg, &[0x5Au8; 8]);
            count += 1;
            assert!(count <= 8);
        }
        assert_eq!(count, 8);

        // Corrupt signature must return None.
        buf[0] = b'X';
        assert!(Ntb16Decoder::new(&buf[..64]).is_none());
    }

    #[test]
    fn ntb_parameters_and_mac_string_descriptor_match_spec() {
        let p = Ntb16Params::STANDARD.encode_response();
        assert_eq!(p.len(), 28);
        assert_eq!(u16::from_le_bytes([p[0], p[1]]), 28);
        assert_eq!(u16::from_le_bytes([p[2], p[3]]), 1);
        assert_eq!(u32::from_le_bytes([p[4], p[5], p[6], p[7]]), 2048);
        assert_eq!(u32::from_le_bytes([p[16], p[17], p[18], p[19]]), 2048);

        let shim = EthL3Shim::from_base_mac([0x34, 0x85, 0x18, 0xAB, 0xCD, 0xEF]);
        assert_eq!(shim.host_mac, [0x36, 0x85, 0x18, 0xAB, 0xCD, 0xEF]);
        assert_eq!(shim.peer_mac, [0x36, 0x85, 0x18, 0xAB, 0xCD, 0xEE]);
        let desc = shim.encode_mac_string_desc();
        assert_eq!(desc[0], 26);
        assert_eq!(desc[1], 3);
        let mut ascii = [0u8; 12];
        for (i, slot) in ascii.iter_mut().enumerate() {
            *slot = desc[2 + i * 2];
            assert_eq!(desc[3 + i * 2], 0);
        }
        assert_eq!(&ascii, b"368518ABCDEF");
    }

    #[test]
    fn eth_l3_shim_proxy_arp_ipv4_strip_trim_and_wrap() {
        let shim = EthL3Shim::from_base_mac([0x02, 0x53, 0x44, 0x52, 0x00, 0x01]);
        let mut reply = [0u8; 128];

        // 1. ARP request for 10.77.0.2 from 10.77.0.1 -> local Proxy-ARP reply with peer_mac.
        let mut arp_req = [0u8; 60];
        arp_req[0..6].fill(0xFF);
        arp_req[6..12].copy_from_slice(&shim.host_mac);
        arp_req[12..14].copy_from_slice(&ETHERTYPE_ARP.to_be_bytes());
        arp_req[14..16].copy_from_slice(&1u16.to_be_bytes());
        arp_req[16..18].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
        arp_req[18] = 6;
        arp_req[19] = 4;
        arp_req[20..22].copy_from_slice(&1u16.to_be_bytes());
        arp_req[22..28].copy_from_slice(&shim.host_mac);
        arp_req[28..32].copy_from_slice(&[10, 77, 0, 1]);
        arp_req[38..42].copy_from_slice(&[10, 77, 0, 2]);
        assert_eq!(
            shim.handle_tx_eth(&arp_req, &mut reply),
            EthL3Action::LocalReply(ARP_FRAME_LEN)
        );
        assert_eq!(&reply[0..6], &shim.host_mac);
        assert_eq!(&reply[6..12], &shim.peer_mac);
        assert_eq!(&reply[20..22], &2u16.to_be_bytes());
        assert_eq!(&reply[22..28], &shim.peer_mac);
        assert_eq!(&reply[28..32], &[10, 77, 0, 2]);
        assert_eq!(&reply[38..42], &[10, 77, 0, 1]);

        // 2. Padded 60-byte Ethernet frame carrying a 40-byte IPv4 packet trims the 6 B padding.
        let mut eth_ip = [0u8; 60];
        eth_ip[0..6].copy_from_slice(&shim.peer_mac);
        eth_ip[6..12].copy_from_slice(&shim.host_mac);
        eth_ip[12..14].copy_from_slice(&ETHERTYPE_IPV4.to_be_bytes());
        eth_ip[14] = 0x45;
        eth_ip[16..18].copy_from_slice(&40u16.to_be_bytes());
        match shim.handle_tx_eth(&eth_ip, &mut reply) {
            EthL3Action::ForwardIp(ip) => assert_eq!(ip.len(), 40),
            other => panic!("expected ForwardIp(40), got {other:?}"),
        }

        // 3. Multicast IPv4 frame is dropped locally.
        eth_ip[0] = 0x01;
        assert_eq!(shim.handle_tx_eth(&eth_ip, &mut reply), EthL3Action::Drop);

        // 4. RX IPv4 packet is wrapped cleanly.
        let ip_rx = [
            0x45, 0, 0, 20, 0, 0, 0, 0, 64, 17, 0, 0, 10, 77, 0, 2, 10, 77, 0, 1,
        ];
        let mut wrapped = [0u8; 64];
        let wlen = shim.wrap_rx_ip(&ip_rx, &mut wrapped).expect("wrap");
        assert_eq!(wlen, ETH_HDR_LEN + 20);
        assert_eq!(&wrapped[0..6], &shim.host_mac);
        assert_eq!(&wrapped[6..12], &shim.peer_mac);
        assert_eq!(&wrapped[12..14], &ETHERTYPE_IPV4.to_be_bytes());
        assert_eq!(&wrapped[14..34], &ip_rx);
    }

    #[test]
    fn eth_l3_shim_synthesizes_valid_icmpv6_neighbor_advertisement() {
        let shim = EthL3Shim::from_base_mac([0x02, 0x53, 0x44, 0x52, 0x00, 0x02]);
        let src_ip = [0xFD, 0x77, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1];
        let tgt_ip = [0xFD, 0x77, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2];

        let mut ns = [0u8; ETH_HDR_LEN + IPV6_HDR_LEN + 24];
        ns[0..6].copy_from_slice(&[0x33, 0x33, 0xFF, 0x00, 0x00, 0x02]); // solicited-node mcast
        ns[6..12].copy_from_slice(&shim.host_mac);
        ns[12..14].copy_from_slice(&ETHERTYPE_IPV6.to_be_bytes());
        ns[14] = 0x60;
        ns[18..20].copy_from_slice(&24u16.to_be_bytes());
        ns[20] = 58; // `ICMPv6`
        ns[21] = 255;
        ns[22..38].copy_from_slice(&src_ip);
        ns[38..54].copy_from_slice(&tgt_ip);
        ns[54] = 135; // Neighbor Solicitation
        ns[62..78].copy_from_slice(&tgt_ip);

        let mut reply = [0u8; 128];
        assert_eq!(
            shim.handle_tx_eth(&ns, &mut reply),
            EthL3Action::LocalReply(NA_FRAME_LEN)
        );
        assert_eq!(&reply[0..6], &shim.host_mac);
        assert_eq!(&reply[6..12], &shim.peer_mac);
        assert_eq!(reply[54], 136); // Neighbor Advertisement
        assert_eq!(reply[58], 0x60); // S | O
        assert_eq!(&reply[62..78], &tgt_ip);
        assert_eq!(&reply[80..86], &shim.peer_mac);
        // Re-computing the one's-complement checksum over the NA including its checksum field yields 0.
        assert_eq!(
            icmpv6_checksum(&reply[22..38], &reply[38..54], &reply[54..86]),
            0
        );

        // DAD NS (`src_ip == ::`) must be ignored so host doesn't see a duplicate address!
        ns[22..38].fill(0);
        assert_eq!(shim.handle_tx_eth(&ns, &mut reply), EthL3Action::Drop);
    }

    #[test]
    fn pure_tcp_ack_coalescing_preserves_dupacks_sack_and_fragments() {
        let mk_ack = |ack: u32, win: u16, flags: u8, frag: u16, sack: bool| -> [u8; 64] {
            let mut p = [0u8; 64];
            let tcp_len = if sack { 32 } else { 20 };
            let total = 20 + tcp_len;
            p[0] = 0x45;
            p[2..4].copy_from_slice(&(total as u16).to_be_bytes());
            p[6..8].copy_from_slice(&frag.to_be_bytes());
            p[9] = 6;
            p[12..16].copy_from_slice(&[10, 77, 0, 2]);
            p[16..20].copy_from_slice(&[10, 77, 0, 1]);
            p[20..22].copy_from_slice(&5201u16.to_be_bytes());
            p[22..24].copy_from_slice(&44444u16.to_be_bytes());
            p[28..32].copy_from_slice(&ack.to_be_bytes());
            p[32] = ((tcp_len / 4) as u8) << 4;
            p[33] = flags;
            p[34..36].copy_from_slice(&win.to_be_bytes());
            if sack {
                p[40] = 1;
                p[41] = 1;
                p[42] = 5; // SACK option
                p[43] = 10;
            }
            p
        };

        let a1 = parse_pure_tcp_ack(&mk_ack(1000, 4096, 0x10, 0, false)[..40]).expect("ack1");
        let a2 = parse_pure_tcp_ack(&mk_ack(2240, 4096, 0x10, 0, false)[..40]).expect("ack2");
        let dup = parse_pure_tcp_ack(&mk_ack(2240, 4096, 0x10, 0, false)[..40]).expect("dup");
        let win_chg = parse_pure_tcp_ack(&mk_ack(3480, 8192, 0x10, 0, false)[..40]).expect("win");
        assert!(a2.supersedes(a1));
        assert!(!dup.supersedes(a2));
        assert!(!win_chg.supersedes(a2));
        assert!(parse_pure_tcp_ack(&mk_ack(2240, 4096, 0x11, 0, false)[..40]).is_none()); // FIN-ACK
        assert!(parse_pure_tcp_ack(&mk_ack(2240, 4096, 0x10, 0x2000, false)[..40]).is_none()); // MF frag
        assert!(parse_pure_tcp_ack(&mk_ack(2240, 4096, 0x10, 0, true)[..52]).is_none()); // SACK
    }
}
