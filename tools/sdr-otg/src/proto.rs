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
}
