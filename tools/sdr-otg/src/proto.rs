//! Pure protocol codecs for `otg_sdr` (`rtl_tcp` v0, `cs8 -> cu8`, `80 MHz` RTSA, `ESP32IQ8`
//! burst + `SigMF` metadata).

#![forbid(unsafe_code)]

/// ESP32-S3 continuous gapless baseband sample rate (`16.000 MS/s`).
pub const BASE_IQ_RATE_HZ: u32 = 16_000_000;
/// Safe USB-OTG Full-Speed Bulk ceiling decimation factor (`16 MS/s / 40 = 400 kS/s` = `800 KB/s`).
pub const MIN_SAFE_DECIM: u32 = 40;
/// Maximum firmware decimation factor (`16 MS/s / 512 = 31.25 kS/s`).
pub const MAX_DECIM: u32 = 512;
/// ESP32-S3 `LoMode::Auto` tuning range in Hz (`1,842..=2,790 MHz`).
pub const MIN_FREQ_HZ: u32 = 1_842_000_000;
pub const MAX_FREQ_HZ: u32 = 2_790_000_000;

/// Total bytes of one `otg_sdr` `W` RTSA frame (`8 B` header + `256` bins).
pub const RTSA_FRAME_BYTES: usize = 264;
/// Total bytes of one `otg_sdr` `B` 80 MS/s burst (`16 B` header + `16,383 × 2 B` `cs8`).
pub const BURST_TOTAL_BYTES: usize = 32_782;

/// Encodes the standard 12-byte `rtl_tcp` dongle info header (`RTL0`, R820T tuner type 5, 29 gains).
#[must_use]
pub fn encode_rtl0_header() -> [u8; 12] {
    let mut hdr = [0u8; 12];
    hdr[0..4].copy_from_slice(b"RTL0");
    hdr[4..8].copy_from_slice(&5u32.to_be_bytes());
    hdr[8..12].copy_from_slice(&29u32.to_be_bytes());
    hdr
}

/// Decoded 5-byte `rtl_tcp` client command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RtlTcpCmd {
    /// `0x01`: set center frequency in Hz.
    SetFreq(u32),
    /// `0x02`: set sample rate in Hz.
    SetSampleRate(u32),
    /// `0x03`: gain mode (`0` = auto, `1` = manual).
    SetGainMode(u32),
    /// `0x04`: manual tuner gain in tenths of dB (`0..=500`).
    SetGain(u32),
    /// `0x08`: RTL digital AGC mode (`0` = off, `1` = on).
    SetAgcMode(u32),
    /// Any other `rtl_tcp` opcode (ignored cleanly).
    Other { opcode: u8, param: u32 },
}

impl RtlTcpCmd {
    /// Parses one 5-byte `rtl_tcp` command frame `[opcode: u8, param: be32]`.
    #[must_use]
    pub fn parse(raw: [u8; 5]) -> Self {
        let param = u32::from_be_bytes([raw[1], raw[2], raw[3], raw[4]]);
        match raw[0] {
            0x01 => Self::SetFreq(param),
            0x02 => Self::SetSampleRate(param),
            0x03 => Self::SetGainMode(param),
            0x04 => Self::SetGain(param),
            0x08 => Self::SetAgcMode(param),
            opcode => Self::Other { opcode, param },
        }
    }
}

/// Maps a requested `rtl_tcp` sample rate (Hz) to the nearest `otg_sdr` decimation factor
/// (`decim`, `actual_rate_hz`).
#[must_use]
pub fn decim_for_sample_rate(rate_hz: u32, allow_overdrive: bool) -> (u32, u32) {
    let min_d = if allow_overdrive { 16 } else { MIN_SAFE_DECIM };
    let r = rate_hz.max(1);
    let decim = ((BASE_IQ_RATE_HZ + r / 2) / r).clamp(min_d, MAX_DECIM);
    (decim, BASE_IQ_RATE_HZ / decim)
}

/// Maps `rtl_tcp` tuner gain in tenths of a dB (`0..=500`, e.g. `496` = `49.6 dB`) to
/// ESP32-S3 manual gain percentage (`0..=100`).
#[must_use]
pub fn gain_tenths_db_to_pct(tenths_db: u32) -> u32 {
    ((tenths_db.min(500) * 100) + 250) / 500
}

/// Clamps frequency in Hz to ESP32-S3's supported `1,842..=2,790 MHz` range and converts to kHz.
#[must_use]
pub fn clamp_freq_khz(freq_hz: u32) -> u32 {
    freq_hz.clamp(MIN_FREQ_HZ, MAX_FREQ_HZ) / 1_000
}

/// Converts signed 8-bit IQ (`cs8`: `-128..127`) in place to unsigned 8-bit `rtl_tcp` IQ
/// (`cu8`: `0..255`, centered at `128`).
#[inline]
pub fn cs8_to_cu8_inplace(buf: &mut [u8]) {
    for b in buf {
        *b ^= 0x80;
    }
}

/// One decoded `80 MHz` RTSA waterfall frame (`2401..2481 MHz`, 256 bins × `0.5 dB/LSB`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RtsaFrame {
    pub seq: u16,
    pub drops: u16,
    pub avg: u16,
    pub bins: [u8; 256],
}

/// Streaming frame resynchronizer for `otg_sdr` `W` (`0xAA 0x55`) waterfall packets.
#[derive(Default)]
pub struct RtsaParser {
    buf: Vec<u8>,
}

impl RtsaParser {
    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }

    pub fn next_frame(&mut self, expected_avg: Option<u16>) -> Option<RtsaFrame> {
        loop {
            let sync_pos = self.buf.windows(2).position(|w| w == [0xAA, 0x55]);
            let Some(pos) = sync_pos else {
                if self.buf.len() > 1 {
                    let keep = *self.buf.last().unwrap_or(&0);
                    self.buf.clear();
                    if keep == 0xAA {
                        self.buf.push(keep);
                    }
                }
                return None;
            };
            if pos > 0 {
                self.buf.drain(..pos);
            }
            if self.buf.len() < RTSA_FRAME_BYTES {
                return None;
            }
            let seq = u16::from_le_bytes([self.buf[2], self.buf[3]]);
            let drops = u16::from_le_bytes([self.buf[4], self.buf[5]]);
            let avg = u16::from_le_bytes([self.buf[6], self.buf[7]]);
            if let Some(exp) = expected_avg
                && avg != exp
            {
                self.buf.drain(..1);
                continue;
            }
            let mut bins = [0u8; 256];
            bins.copy_from_slice(&self.buf[8..RTSA_FRAME_BYTES]);
            self.buf.drain(..RTSA_FRAME_BYTES);
            return Some(RtsaFrame {
                seq,
                drops,
                avg,
                bins,
            });
        }
    }
}

/// Decoded `ESP32IQ8` wideband `80 MS/s` burst header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BurstHeader {
    pub freq_khz: u32,
    pub rate_khz: u32,
}

impl BurstHeader {
    #[must_use]
    pub fn parse(hdr: &[u8]) -> Option<Self> {
        if hdr.len() < 16 || &hdr[0..8] != b"ESP32IQ8" {
            return None;
        }
        Some(Self {
            freq_khz: u32::from_le_bytes([hdr[8], hdr[9], hdr[10], hdr[11]]),
            rate_khz: u32::from_le_bytes([hdr[12], hdr[13], hdr[14], hdr[15]]),
        })
    }
}

/// Formats a `SigMF` `.sigmf-meta` JSON document for an `otg_sdr` `cs8` capture (Inspectrum / GNU Radio ready).
#[must_use]
pub fn format_sigmf_meta(freq_hz: u64, sample_rate_hz: u64, description: &str) -> String {
    format!(
        "{{\n  \"global\": {{\n    \"core:datatype\": \"ci8\",\n    \"core:sample_rate\": {sample_rate_hz},\n    \"core:version\": \"1.0.0\",\n    \"core:hw\": \"ESP32-S3 otg_sdr\",\n    \"core:description\": \"{description}\"\n  }},\n  \"captures\": [\n    {{\n      \"core:sample_start\": 0,\n      \"core:frequency\": {freq_hz}\n    }}\n  ],\n  \"annotations\": []\n}}\n"
    )
}

/// Wire header length for `wifi_monitor` `"WMON"` USB-OTG records.
pub const WMON_HDR_LEN: usize = 16;
/// Maximum supported 802.11 MPDU length in a `"WMON"` record.
pub const WMON_MAX_MPDU: usize = 1_560;

/// One decoded 802.11 frame emitted by `wifi_monitor` over USB-OTG.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WifiMonFrame {
    pub channel: u8,
    pub rssi: i8,
    pub sig_mode: u8,
    pub rate: u8,
    pub ts_us: u32,
    pub mpdu: Vec<u8>,
}

/// Streaming resynchronizer for `wifi_monitor` `"WMON"` frames with CRC-16 validation.
#[derive(Default)]
pub struct WifiMonParser {
    buf: Vec<u8>,
}

impl WifiMonParser {
    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }

    pub fn next_frame(&mut self) -> Option<WifiMonFrame> {
        loop {
            let sync_pos = self.buf.windows(4).position(|w| w == b"WMON");
            let Some(pos) = sync_pos else {
                if self.buf.len() > 3 {
                    let keep = self.buf.split_off(self.buf.len() - 3);
                    self.buf = keep;
                }
                return None;
            };
            if pos > 0 {
                self.buf.drain(..pos);
            }
            if self.buf.len() < WMON_HDR_LEN {
                return None;
            }
            let mpdu_len = usize::from(u16::from_le_bytes([self.buf[12], self.buf[13]]));
            if mpdu_len == 0 || mpdu_len > WMON_MAX_MPDU {
                self.buf.drain(..1);
                continue;
            }
            let total = WMON_HDR_LEN + mpdu_len;
            if self.buf.len() < total {
                return None;
            }
            let expected_crc = u16::from_le_bytes([self.buf[14], self.buf[15]]);
            // Firmware zeros bytes [14..16] while computing CRC-16 over [4..total].
            let mut tmp = Vec::with_capacity(total - 4);
            tmp.extend_from_slice(&self.buf[4..14]);
            tmp.extend_from_slice(&[0, 0]);
            tmp.extend_from_slice(&self.buf[16..total]);
            if sdr_core::dsp::crc16_ccitt_bytes(&tmp) != expected_crc {
                self.buf.drain(..1);
                continue;
            }
            let frame = WifiMonFrame {
                channel: self.buf[4],
                rssi: self.buf[5] as i8,
                sig_mode: self.buf[6],
                rate: self.buf[7],
                ts_us: u32::from_le_bytes([self.buf[8], self.buf[9], self.buf[10], self.buf[11]]),
                mpdu: self.buf[WMON_HDR_LEN..total].to_vec(),
            };
            self.buf.drain(..total);
            return Some(frame);
        }
    }
}

/// Maps 2.4 GHz Wi-Fi channel (`1..=13`) to center frequency in MHz (`2412..=2472`).
#[must_use]
pub const fn wifi_channel_mhz(ch: u8) -> u16 {
    if ch >= 1 && ch <= 13 {
        2407 + 5 * (ch as u16)
    } else if ch == 14 {
        2484
    } else {
        2412
    }
}

/// Encodes a standards-compliant IEEE 802.11 Radiotap v0 header + MPDU for `LINKTYPE_IEEE802_11_RADIOTAP (127)`.
#[must_use]
pub fn encode_radiotap_packet(frame: &WifiMonFrame) -> Vec<u8> {
    let is_ht = frame.sig_mode == 1;
    let rt_len: u16 = if is_ht { 18 } else { 15 };
    // Present flags: Flags(1) | Rate(2) | Channel(3) | dBm Antenna Signal(5) [| MCS(19)].
    let present: u32 = if is_ht { 0x0008_002E } else { 0x0000_002E };
    let freq_mhz = wifi_channel_mhz(frame.channel);
    let ch_flags: u16 = 0x00A0; // 2 GHz spectrum + OFDM
    let rate_500k: u8 = if is_ht {
        130
    } else {
        match frame.rate {
            0x0F => 18,  // 9 Mbps
            0x0A => 24,  // 12 Mbps
            0x0E => 36,  // 18 Mbps
            0x09 => 48,  // 24 Mbps
            0x0D => 72,  // 36 Mbps
            0x08 => 96,  // 48 Mbps
            0x0C => 108, // 54 Mbps
            0x00 => 2,   // 1 Mbps CCK
            0x01 => 4,   // 2 Mbps CCK
            0x02 => 11,  // 5.5 Mbps CCK
            0x03 => 22,  // 11 Mbps CCK
            _ => 12,     // 6 Mbps (0x0B) & fallback
        }
    };

    let mut out = Vec::with_capacity(usize::from(rt_len) + frame.mpdu.len());
    out.push(0); // version
    out.push(0); // pad
    out.extend_from_slice(&rt_len.to_le_bytes());
    out.extend_from_slice(&present.to_le_bytes());
    out.push(0x00); // Flags: FCS stripped by HW MAC
    out.push(rate_500k);
    out.extend_from_slice(&freq_mhz.to_le_bytes());
    out.extend_from_slice(&ch_flags.to_le_bytes());
    out.push(frame.rssi as u8);
    if is_ht {
        out.push(0x07); // MCS known: BW | MCS | GI
        out.push(0x00); // 20 MHz, long GI
        out.push(frame.rate & 0x07);
    }
    out.extend_from_slice(&frame.mpdu);
    out
}

/// Encodes PCAPNG Section Header Block (SHB) + Interface Description Block (IDB, `LINKTYPE_IEEE802_11_RADIOTAP = 127`).
#[must_use]
pub fn encode_pcapng_header() -> Vec<u8> {
    let mut out = Vec::with_capacity(48);
    // SHB (28 bytes)
    out.extend_from_slice(&0x0A0D_0D0Au32.to_le_bytes());
    out.extend_from_slice(&28u32.to_le_bytes());
    out.extend_from_slice(&0x1A2B_3C4Du32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0xFFFF_FFFF_FFFF_FFFFu64.to_le_bytes());
    out.extend_from_slice(&28u32.to_le_bytes());
    // IDB (20 bytes, LinkType 127 = Radiotap, SnapLen = 4096)
    out.extend_from_slice(&0x0000_0001u32.to_le_bytes());
    out.extend_from_slice(&20u32.to_le_bytes());
    out.extend_from_slice(&127u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&4096u32.to_le_bytes());
    out.extend_from_slice(&20u32.to_le_bytes());
    out
}

/// Encodes one PCAPNG Enhanced Packet Block (EPB) wrapping `payload` with microsecond timestamp `ts_us`.
#[must_use]
pub fn encode_pcapng_epb(ts_us: u64, payload: &[u8]) -> Vec<u8> {
    let padded_len = (payload.len() + 3) & !3;
    let total_len = (32 + padded_len) as u32;
    let mut out = Vec::with_capacity(total_len as usize);
    out.extend_from_slice(&0x0000_0006u32.to_le_bytes());
    out.extend_from_slice(&total_len.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // interface_id = 0
    out.extend_from_slice(&((ts_us >> 32) as u32).to_le_bytes());
    out.extend_from_slice(&(ts_us as u32).to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
    out.resize(out.len() + (padded_len - payload.len()), 0);
    out.extend_from_slice(&total_len.to_le_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rtl0_header_matches_spec() {
        let h = encode_rtl0_header();
        assert_eq!(&h[0..4], b"RTL0");
        assert_eq!(u32::from_be_bytes([h[4], h[5], h[6], h[7]]), 5);
        assert_eq!(u32::from_be_bytes([h[8], h[9], h[10], h[11]]), 29);
    }

    #[test]
    fn rtl_tcp_cmd_parses_all_controls() {
        assert_eq!(
            RtlTcpCmd::parse([0x01, 0x90, 0x5D, 0x35, 0xC0]),
            RtlTcpCmd::SetFreq(2_422_027_712)
        );
        assert_eq!(
            RtlTcpCmd::parse([0x02, 0x00, 0x06, 0x1A, 0x80]),
            RtlTcpCmd::SetSampleRate(400_000)
        );
        assert_eq!(
            RtlTcpCmd::parse([0x03, 0, 0, 0, 1]),
            RtlTcpCmd::SetGainMode(1)
        );
        assert_eq!(
            RtlTcpCmd::parse([0x04, 0, 0, 0x01, 0x2C]),
            RtlTcpCmd::SetGain(300)
        );
        assert_eq!(
            RtlTcpCmd::parse([0x08, 0, 0, 0, 0]),
            RtlTcpCmd::SetAgcMode(0)
        );
    }

    #[test]
    fn cs8_to_cu8_maps_signed_zero_to_128() {
        let mut buf = [0u8, 127u8, (-128i8) as u8, (-1i8) as u8];
        cs8_to_cu8_inplace(&mut buf);
        assert_eq!(buf, [128, 255, 0, 127]);
    }

    #[test]
    fn sample_rate_clamps_to_safe_usb_ceiling() {
        assert_eq!(decim_for_sample_rate(2_048_000, false), (40, 400_000));
        assert_eq!(decim_for_sample_rate(400_000, false), (40, 400_000));
        assert_eq!(decim_for_sample_rate(250_000, false), (64, 250_000));
        assert_eq!(decim_for_sample_rate(1_000_000, true), (16, 1_000_000));
    }

    #[test]
    fn rtsa_parser_resyncs_past_garbage() {
        let mut frame = vec![0xDE, 0xAD, 0xAA, 0x55, 0x07, 0x00, 0x00, 0x00, 0x08, 0x00];
        frame.extend_from_slice(&[42u8; 256]);
        let mut p = RtsaParser::default();
        p.push(&frame[..100]);
        assert!(p.next_frame(Some(8)).is_none());
        p.push(&frame[100..]);
        let f = p.next_frame(Some(8)).expect("valid RTSA frame");
        assert_eq!(f.seq, 7);
        assert_eq!(f.avg, 8);
        assert_eq!(f.bins[128], 42);
    }

    #[test]
    fn burst_header_parses_and_sigmf_formats() {
        let mut hdr = [0u8; 16];
        hdr[0..8].copy_from_slice(b"ESP32IQ8");
        hdr[8..12].copy_from_slice(&2_422_000u32.to_le_bytes());
        hdr[12..16].copy_from_slice(&80_000u32.to_le_bytes());
        assert_eq!(
            BurstHeader::parse(&hdr),
            Some(BurstHeader {
                freq_khz: 2_422_000,
                rate_khz: 80_000
            })
        );
        let meta = format_sigmf_meta(2_422_000_000, 80_000_000, "test");
        assert!(meta.contains("\"core:datatype\": \"ci8\""));
        assert!(meta.contains("80000000"));
    }

    #[test]
    fn wmon_parser_radiotap_and_pcapng_roundtrip() {
        // Fixed known-answer WMON wire record (independently computed CRC-16-CCITT/FALSE = 0x0BA6,
        // matching firmware `wifi_monitor.rs` byte-for-byte):
        // ch=6 (2437 MHz), rssi=-42 (0xD6), sig_mode=1 (HT), rate=0x17 (MCS7),
        // ts_us=123456 (0x0001E240 LE), mpdu_len=10, crc=0x0BA6 (LE: 0xA6, 0x0B).
        let mpdu = [0x80u8, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
        let wire: [u8; 28] = [
            0xDE, 0xAD, // leading garbage before sync
            b'W', b'M', b'O', b'N', // magic
            0x06, 0xD6, 0x01, 0x17, // ch=6, rssi=-42, sig=HT, rate=MCS7
            0x40, 0xE2, 0x01, 0x00, // ts_us = 123456 LE
            0x0A, 0x00, // mpdu_len = 10 LE
            0xA6, 0x0B, // fixed known-answer CRC-16-CCITT/FALSE = 0x0BA6 LE
            0x80, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
        ];

        let mut parser = WifiMonParser::default();
        parser.push(&wire[..10]);
        assert!(parser.next_frame().is_none());
        parser.push(&wire[10..]);
        let f = parser.next_frame().expect("parsed WMON frame");
        assert_eq!(f.channel, 6);
        assert_eq!(f.rssi, -42);
        assert_eq!(f.sig_mode, 1);
        assert_eq!(f.rate, 0x17);
        assert_eq!(f.ts_us, 123_456);
        assert_eq!(f.mpdu, mpdu);

        let rt = encode_radiotap_packet(&f);
        assert_eq!(u16::from_le_bytes([rt[2], rt[3]]), 18);
        assert_eq!(u16::from_le_bytes([rt[10], rt[11]]), 2437);
        assert_eq!(rt[14] as i8, -42);
        assert_eq!(rt[17], 7); // MCS7
        assert_eq!(&rt[18..], &mpdu);

        let hdr = encode_pcapng_header();
        assert_eq!(hdr.len(), 48);
        assert_eq!(&hdr[0..4], &0x0A0D_0D0Au32.to_le_bytes());
        assert_eq!(u16::from_le_bytes([hdr[36], hdr[37]]), 127);

        let epb = encode_pcapng_epb(u64::from(f.ts_us), &rt);
        assert_eq!(epb.len() % 4, 0);
        assert_eq!(u32::from_le_bytes([epb[0], epb[1], epb[2], epb[3]]), 6);
    }
}
