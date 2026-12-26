//! Pure-integer Bluetooth Low Energy (`LE 1M` & `LE 2M`) GFSK PHY:
//! - Exact 40-channel frequency map (`ch 0..=39`, `2402..=2480 MHz`, Adv `37/38/39`)
//! - Exact `40.0 MS/s` streaming GFSK DAC TX ([`BleTxStream`])
//! - Division-free quadrature FM demodulator ([`BleModem`] implementing [`BurstRxModem`] + [`TxModem`])

use sdr_core::dsp::BurstGateConfig;
use sdr_core::{
    BurstRxModem, DspAccel, RxMeta, SIN256_Q15, Sample, ScalarDsp, TxChunk, TxModem, TxStream,
};

use crate::pdu::{
    ADV_ACCESS_ADDR, ADV_CRC_INIT, BlePacket, MAX_BLE_PDU_PAYLOAD, ble_whiten_inplace,
    decode_ble_pdu,
};

/// BLE primary advertising channel 37 (`2402 MHz`).
pub const CH_ADV_37: u8 = 37;
/// BLE primary advertising channel 38 (`2426 MHz`).
pub const CH_ADV_38: u8 = 38;
/// BLE primary advertising channel 39 (`2480 MHz`).
pub const CH_ADV_39: u8 = 39;

/// Default burst buffer capacity (`12,288` words @ `16 MS/s` = `768 µs`, holds up to `96 B` LE 1M).
pub const DEFAULT_BLE_BURST_WORDS: usize = 12_288;

/// Maximum air bytes (`2 pream + 4 AA + 2 hdr + 64 pay + 3 crc + 1 tail = 76 B`).
pub const MAX_BLE_AIR_BYTES: usize = 2 + 4 + 2 + MAX_BLE_PDU_PAYLOAD + 3 + 1;

/// Returns the center LO frequency in kHz for BLE channel index `ch` (`0..=39`).
#[must_use]
#[inline]
pub const fn ble_channel_khz(ch: u8) -> u32 {
    match ch {
        38 => 2_426_000,
        39 => 2_480_000,
        0..=10 => 2_404_000 + (ch as u32) * 2_000,
        11..=36 => 2_428_000 + ((ch - 11) as u32) * 2_000,
        _ => 2_402_000, // ch 37 (and out-of-range fallback)
    }
}

/// BLE GFSK physical layer mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlePhyMode {
    /// Bluetooth 4.x/5.x `LE 1M` (`1.0 Mbps`, `±250 kHz` dev, `h = 0.5`).
    Le1m,
    /// Bluetooth 5.x `LE 2M` (`2.0 Mbps`, `±500 kHz` dev, `h = 0.5`).
    Le2m,
}

impl BlePhyMode {
    /// Returns `(rx_decim, rx_sps, tx_sps_40m, tx_dphi_40m)`.
    #[inline]
    const fn params(self) -> (usize, usize, usize, u32) {
        match self {
            // 2^32 * 250_000 / 40_000_000 = 26_843_546
            Self::Le1m => (4, 4, 40, 26_843_546),
            // 2^32 * 500_000 / 40_000_000 = 53_687_091
            Self::Le2m => (2, 4, 20, 53_687_091),
        }
    }
}

/// Operating profile for [`BleModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BleProfile {
    /// BLE channel index (`0..=39`, sets the 7-bit LFSR whitening seed).
    pub channel: u8,
    /// PHY rate (`LE 1M` or `LE 2M`).
    pub phy: BlePhyMode,
    /// 32-bit Access Address to match (`ADV_ACCESS_ADDR = 0x8E89BED6`).
    pub access_addr: u32,
    /// 24-bit CRC initialization value (`ADV_CRC_INIT = 0x555555`).
    pub crc_init: u32,
    /// Burst gate configuration.
    pub gate: BurstGateConfig,
}

impl BleProfile {
    /// Standard BLE `LE 1M` advertising profile on `channel` (`37`, `38`, or `39`).
    #[must_use]
    pub const fn advertising(channel: u8) -> Self {
        Self {
            channel,
            phy: BlePhyMode::Le1m,
            access_addr: ADV_ACCESS_ADDR,
            crc_init: ADV_CRC_INIT,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        }
    }

    /// BLE `LE 2M` custom/high-rate profile on `channel` (`0..=39`).
    #[must_use]
    pub const fn le2m(channel: u8) -> Self {
        Self {
            channel,
            phy: BlePhyMode::Le2m,
            access_addr: ADV_ACCESS_ADDR,
            crc_init: ADV_CRC_INIT,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        }
    }
}

/// Zero-allocation owned streaming `40.0 MS/s` BLE GFSK DAC generator.
///
/// Prepends preamble (`1 B` for LE 1M, `2 B` for LE 2M) + 4-byte Access Address +
/// whitened PDU+CRC, transmitting every byte LSB-first at exact `h = 0.5` (`±250 kHz`
/// for LE 1M, `±500 kHz` for LE 2M).
pub struct BleTxStream {
    air: [u8; MAX_BLE_AIR_BYTES],
    len: usize,
    tx_sps: usize,
    dphi: u32,
    amp: i32,
    bit_idx: usize,
    sub_idx: usize,
    phase: u32,
    lead_rem: usize,
    tail_rem: usize,
}

impl BleTxStream {
    /// Builds a streaming `40.0 MS/s` BLE GFSK DAC stream from a de-whitened
    /// `pdu_with_crc` (`[hdr0, hdr1, payload..., crc(3)]`).
    #[must_use]
    pub fn new(profile: BleProfile, pdu_with_crc: &[u8], amp: i16) -> Self {
        let (_, _, tx_sps, dphi) = profile.phy.params();
        let pream_len = match profile.phy {
            BlePhyMode::Le1m => 1,
            BlePhyMode::Le2m => 2,
        };
        let mut air = [0u8; MAX_BLE_AIR_BYTES];
        let total = pream_len + 4 + pdu_with_crc.len() + 1;
        let valid = pdu_with_crc.len() >= 5 && total <= MAX_BLE_AIR_BYTES;
        let len = if valid {
            // Core Spec Vol 6 Part B §2.1.1: preamble LSB matches AA LSB (`0 -> 0xAA`, `1 -> 0x55`).
            let pream_byte = if (profile.access_addr & 1) == 0 {
                0xAAu8
            } else {
                0x55u8
            };
            air[..pream_len].fill(pream_byte);
            air[pream_len..pream_len + 4].copy_from_slice(&profile.access_addr.to_le_bytes());
            let pdu_off = pream_len + 4;
            air[pdu_off..pdu_off + pdu_with_crc.len()].copy_from_slice(pdu_with_crc);
            ble_whiten_inplace(
                profile.channel,
                &mut air[pdu_off..pdu_off + pdu_with_crc.len()],
            );
            air[pdu_off + pdu_with_crc.len()] = 0x55;
            total
        } else {
            0
        };
        Self {
            air,
            len,
            tx_sps,
            dphi,
            amp: i32::from(amp.clamp(1, 240)),
            bit_idx: 0,
            sub_idx: 0,
            phase: 0,
            lead_rem: 80,
            tail_rem: 80,
        }
    }
}

impl TxStream for BleTxStream {
    fn sample_rate_hz(&self) -> u32 {
        40_000_000
    }

    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        if self.len == 0 {
            return TxChunk {
                written: 0,
                done: true,
            };
        }
        let total_bits = self.len * 8;
        let zero_dac = Sample::ZERO.to_esp_dac_iq10();
        let mut written = 0usize;

        while written < out.len() {
            if self.lead_rem > 0 {
                let n = self.lead_rem.min(out.len() - written);
                out[written..written + n].fill(zero_dac);
                written += n;
                self.lead_rem -= n;
                continue;
            }
            if self.bit_idx < total_bits {
                let bit = (self.air[self.bit_idx >> 3] >> (self.bit_idx & 7)) & 1;
                let step = if bit != 0 {
                    self.dphi
                } else {
                    self.dphi.wrapping_neg()
                };
                let rem = self.tx_sps - self.sub_idx;
                let n = rem.min(out.len() - written);
                let mut ph = self.phase;
                for slot in &mut out[written..written + n] {
                    let idx = (ph >> 24) as usize;
                    let re = ((i32::from(SIN256_Q15[(idx + 64) & 255]) * self.amp) >> 15) as i16;
                    let im = ((i32::from(SIN256_Q15[idx]) * self.amp) >> 15) as i16;
                    *slot = Sample::new(re, im).to_esp_dac_iq10();
                    ph = ph.wrapping_add(step);
                }
                self.phase = ph;
                written += n;
                self.sub_idx += n;
                if self.sub_idx >= self.tx_sps {
                    self.sub_idx = 0;
                    self.bit_idx += 1;
                }
                continue;
            }
            if self.tail_rem > 0 {
                let n = self.tail_rem.min(out.len() - written);
                out[written..written + n].fill(zero_dac);
                written += n;
                self.tail_rem -= n;
                continue;
            }
            break;
        }

        let done = self.lead_rem == 0 && self.bit_idx >= total_bits && self.tail_rem == 0;
        TxChunk { written, done }
    }
}

/// Caller-owned static demodulation scratch for [`BleModem`].
///
/// Default `MAX_FM = 6,144` (`12 KiB`) supports both `LE 1M` (`12,288 / 4 = 3,072`)
/// and `LE 2M` (`12,288 / 2 = 6,144`).
pub struct BleScratch<const MAX_FM: usize = { DEFAULT_BLE_BURST_WORDS / 2 }> {
    fm: [i16; MAX_FM],
    bits: [u8; 1_600],
}

impl<const MAX_FM: usize> BleScratch<MAX_FM> {
    /// Creates zero-initialized scratch suitable for a `static`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)]
    pub const fn new() -> Self {
        Self {
            fm: [0; MAX_FM],
            bits: [0; 1_600],
        }
    }
}

impl<const MAX_FM: usize> Default for BleScratch<MAX_FM> {
    fn default() -> Self {
        Self::new()
    }
}

/// Reads an LSB-first byte from `bits[bit_off..bit_off + 8]`.
#[inline]
fn read_byte_lsb(bits: &[u8], bit_off: usize) -> u8 {
    let mut b = 0u8;
    for k in 0..8usize {
        b |= (bits[bit_off + k] & 1) << k;
    }
    b
}

/// Zero-sized Layer-4A BLE (`LE 1M` & `LE 2M`) GFSK modem implementing [`BurstRxModem`] + [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct BleModem<const MAX_FM: usize = { DEFAULT_BLE_BURST_WORDS / 2 }>;

impl<const MAX_FM: usize> BleModem<MAX_FM> {
    /// Hardware-accelerated variant of [`BurstRxModem::demod_burst_iq10`] using `accel`
    /// (IRAM ASM `decim=2/4` FM demod + fast IRAM threshold on `ESP32-S3`).
    #[inline(never)]
    pub fn demod_burst_iq10_with<A: DspAccel>(
        &self,
        accel: A,
        profile: BleProfile,
        words: &[u32],
        scratch: &mut BleScratch<MAX_FM>,
        mut on_frame: impl FnMut(&BlePacket, RxMeta),
    ) -> usize {
        let (decim, sps, _, _) = profile.phy.params();
        let fm_n = accel.fm_demod_quad_iq10(words, decim, &mut scratch.fm);
        if fm_n < sps * 72 {
            return 0;
        }
        let fm = &scratch.fm[..fm_n];
        let thr = accel.fm_threshold_q12(fm);
        let mut fm_min = i16::MAX;
        let mut fm_max = i16::MIN;
        for &v in fm.iter().step_by(4) {
            if v < fm_min {
                fm_min = v;
            }
            if v > fm_max {
                fm_max = v;
            }
        }
        let spread = i32::from(fm_max) - i32::from(fm_min);
        if spread < 120 {
            return 0;
        }
        let fs_khz = (16_000 / decim) as i32;
        let cfo_khz = ((i32::from(thr) * (fs_khz / 2)) >> 12) as i16;
        let snr_db_q4 = (((spread / 120).clamp(4, 24)) * 16) as i16;
        let target_aa = profile.access_addr;

        for phase in 0..sps {
            let nbits = ((fm_n - phase) / sps).min(scratch.bits.len());
            if nbits < 72 {
                continue;
            }
            // Average two adjacent samples near the eye center at 4 sps to reduce
            // FM discriminator noise before hard slicing.
            for (i, slot) in scratch.bits.iter_mut().enumerate().take(nbits) {
                let base = phase + i * sps;
                let s = if base + 1 < fm_n {
                    (i32::from(fm[base]) + i32::from(fm[base + 1])) >> 1
                } else {
                    i32::from(fm[base])
                };
                *slot = u8::from(s > i32::from(thr));
            }

            // BLE transmits bits LSB-first (unlike ESB/CC2510 MSB-first), so shift new bits
            // into bit 31 and shift older bits right to match the little-endian Access Address.
            let mut win = 0u32;
            for i in 0..nbits {
                win = (win >> 1) | (u32::from(scratch.bits[i]) << 31);
                if i < 31 {
                    continue;
                }
                let d = win ^ target_aa;
                if (d & d.wrapping_sub(1)) != 0 {
                    continue;
                }
                let pdu_bit_start = i + 1;
                if pdu_bit_start + 5 * 8 > nbits {
                    break;
                }

                let mut raw = [0u8; 2 + MAX_BLE_PDU_PAYLOAD + 3];
                raw[0] = read_byte_lsb(&scratch.bits, pdu_bit_start);
                raw[1] = read_byte_lsb(&scratch.bits, pdu_bit_start + 8);
                let mut hdr_check = [raw[0], raw[1]];
                ble_whiten_inplace(profile.channel, &mut hdr_check);
                let pay_len = usize::from(hdr_check[1] & 0x3F);
                let total_bytes = 2 + pay_len + 3;
                if pay_len > MAX_BLE_PDU_PAYLOAD || pdu_bit_start + total_bytes * 8 > nbits {
                    continue;
                }
                for (k, slot) in raw[2..total_bytes].iter_mut().enumerate() {
                    *slot = read_byte_lsb(&scratch.bits, pdu_bit_start + (k + 2) * 8);
                }
                ble_whiten_inplace(profile.channel, &mut raw[..total_bytes]);
                if let Some(pkt) = decode_ble_pdu(
                    profile.channel,
                    profile.access_addr,
                    profile.crc_init,
                    &raw[..total_bytes],
                ) {
                    on_frame(
                        &pkt,
                        RxMeta {
                            rssi_dbm: 0,
                            snr_db_q4,
                            cfo_khz,
                            timestamp: sdr_core::SampleTime(0),
                        },
                    );
                    return 1;
                }
            }
        }
        0
    }
}

impl<const MAX_FM: usize> BurstRxModem for BleModem<MAX_FM> {
    type Profile = BleProfile;
    type Scratch = BleScratch<MAX_FM>;
    type Frame = BlePacket;

    #[inline]
    fn gate_config(&self, profile: Self::Profile) -> BurstGateConfig {
        profile.gate
    }

    #[inline]
    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        self.demod_burst_iq10_with(ScalarDsp, profile, words, scratch, on_frame)
    }
}

impl<const MAX_FM: usize> TxModem for BleModem<MAX_FM> {
    type Profile = BleProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = BleTxStream;

    fn begin_tx<'a>(&self, profile: Self::Profile, frame: &'a [u8], amp: i16) -> Self::Stream<'a> {
        BleTxStream::new(profile, frame, amp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pdu::{AdvPduType, build_adv_nonconn_pdu};
    use sdr_core::{BurstAdapter, BurstAdapterState, SIN256_Q15, Sample, StreamingRxModem};

    #[test]
    fn ble_le1m_and_le2m_tx_rx_roundtrip_with_cfo_and_noise() {
        let mac = [0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33];
        let mut pdu = [0u8; 64];
        let n_pdu = build_adv_nonconn_pdu(mac, "ESP32-SDR-BLE", b"TEST", &mut pdu);
        let modem: BleModem = BleModem;

        for (prof, cfo_khz, noise_amp) in [
            (BleProfile::advertising(CH_ADV_37), 0i32, 0i32),
            (BleProfile::advertising(CH_ADV_38), 45i32, 24i32),
            (BleProfile::advertising(CH_ADV_39), -55i32, 28i32),
            (BleProfile::le2m(17), 60i32, 24i32),
        ] {
            let mut stream = modem.begin_tx(prof, &pdu[..n_pdu], 192);
            let mut tx = std::vec![0u32; 24_576];
            let mut tx_len = 0usize;
            loop {
                let ch = stream.next_chunk(&mut tx[tx_len..]);
                tx_len += ch.written;
                if ch.done || ch.written == 0 {
                    break;
                }
            }
            assert!(tx_len > 2_000);

            let n_rx = (tx_len * 2) / 5;
            let mut rx = std::vec![Sample::ZERO.to_esp_iq10(); 12_288];
            let cfo_step = (((i64::from(cfo_khz)) << 32) / 16_000) as u32;
            let mut ph = 0x1357_9BDFu32;
            let mut rng = 0xCAFE_BABEu32 ^ (cfo_khz as u32);
            for (i, slot) in rx.iter_mut().enumerate() {
                let (mut re, mut im) = if i >= 512 && i < 512 + n_rx {
                    let k = i - 512;
                    let s = Sample::from_esp_dac_iq10(tx[((k * 5) >> 1).min(tx_len - 1)]);
                    (i32::from(s.re), i32::from(s.im))
                } else {
                    (0, 0)
                };
                let idx = (ph >> 24) as usize;
                let c = i32::from(SIN256_Q15[(idx + 64) & 255]);
                let s = i32::from(SIN256_Q15[idx]);
                ph = ph.wrapping_add(cfo_step);
                let rr = (re * c - im * s + 16_384) >> 15;
                let ri = (re * s + im * c + 16_384) >> 15;
                re = rr;
                im = ri;
                if noise_amp > 0 {
                    rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    re += (((rng >> 24) as i32) - 128) * noise_amp / 128;
                    rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    im += (((rng >> 24) as i32) - 128) * noise_amp / 128;
                }
                *slot = Sample::new(
                    (re + 12).clamp(-511, 511) as i16,
                    (im - 9).clamp(-511, 511) as i16,
                )
                .to_esp_iq10();
            }

            let adapter: BurstAdapter<BleModem, DEFAULT_BLE_BURST_WORDS> = BurstAdapter::new(modem);
            let mut state = std::boxed::Box::new(BurstAdapterState::new(BleScratch::new()));
            let mut got = None;
            for blk in rx.chunks(256) {
                adapter.push_iq10(prof, blk, &mut state, |pkt, meta| {
                    got = Some((*pkt, meta));
                });
            }
            let (pkt, _meta) = got
                .unwrap_or_else(|| panic!("failed BLE decode ch={} cfo={cfo_khz}", prof.channel));
            assert_eq!(pkt.adv_type(), Some(AdvPduType::AdvNonconnInd));
            assert_eq!(pkt.adv_mac(), Some(mac));
            assert_eq!(pkt.local_name(), Some("ESP32-SDR-BLE"));
            assert_eq!(pkt.manufacturer_id(), Some(0xFFFF));
        }
    }
}
