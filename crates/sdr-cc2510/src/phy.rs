//! TI CC2510 / RF4 physical layer: air-frame framing, PN9 whitening, CRC-16
//! (`0x8005`), 2-GFSK/MSK modulation (`40 MS/s` and `80 MS/s`), and
//! quadrature FM demodulation.

use sdr_core::dsp::{
    BurstGateConfig, crc16_cc2510, find_burst_window_iq10, fm_demod_boxcar_samples,
    modulate_2fsk_bytes, pn9_xor,
};
use sdr_core::{BurstRxModem, DspAccel, FskBytesTxStream, RxMeta, Sample, ScalarDsp, TxModem};

/// Default RF4 16-bit sync word (transmitted twice as `0xD391_D391`).
pub const DEFAULT_SYNC16: u16 = 0xD391;
/// Default RF4 1 MHz ISM channel (`2475 MHz`).
pub const DEFAULT_CH: u8 = 75;
/// Maximum `16 MS/s` input samples per demod call (`1.024 ms`).
pub const MAX_INPUT_SAMPLES: usize = 16_384;
/// Maximum session payload bytes supported by this compact `no_std` modem.
pub const MAX_PAYLOAD: usize = 64;
/// Maximum air frame length in bytes (`4 pream + 4 sync + 1 len + 3 hdr + 64 pay + 2 crc + 1 tail`).
pub const MAX_AIR_BYTES: usize = 4 + 4 + 1 + 3 + MAX_PAYLOAD + 2 + 1;

const MAX_FM: usize = MAX_INPUT_SAMPLES / 4; // up to 4 MS/s (1M Turbo)
const MAX_BITS: usize = MAX_FM / 4 + 8;

/// TI CC2510 / RF4 modulation profile (`250 kbps` to `20 Mbps`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cc2510Profile {
    /// 250 kbps 2-GFSK (`±127 kHz` dev, `16 MS/s -> 2 MS/s`, 8 sps).
    Gfsk250k,
    /// 500 kbps MSK (`±125 kHz` dev, `16 MS/s -> 2 MS/s`, 4 sps).
    Msk500k,
    /// 1,000 kbps MSK / TURBO-1M (`±250 kHz` dev, `16 MS/s -> 4 MS/s`, 4 sps).
    Turbo1m,
    /// 2,000 kbps MSK / TURBO-2M (`±500 kHz` dev, `16 MS/s -> 8 MS/s`, 4 sps).
    Turbo2m,
    /// 4,000 kbps MSK / TURBO-4M (`±1.0 MHz` dev, `16 MS/s` raw, 4 sps).
    Turbo4m,
    /// 10,000 kbps wideband MSK / TURBO-10M (`±2.5 MHz` dev, native `40 MS/s` RX & TX, 4 sps).
    Turbo10m,
    /// 20,000 kbps wideband MSK / TURBO-20M (`±5.0 MHz` dev, `80 MS/s` raw, 4 sps).
    Turbo20m,
}

impl Cc2510Profile {
    /// Returns `(rx_decim, rx_sps, tx_sps, tx_dphi)` for the profile's native DAC/ADC rate
    /// (`40 MS/s` TX for `Gfsk250k..=Turbo10m`, `80 MS/s` TX for `Turbo20m`; `16 MS/s` RX for
    /// `Gfsk250k..=Turbo4m`, `40 MS/s` RX for `Turbo10m`, `80 MS/s` RX for `Turbo20m`).
    pub(crate) const fn params(self) -> (usize, usize, usize, u32) {
        match self {
            // 2^32 * 126_953 / 40_000_000 = 13_631_477
            Self::Gfsk250k => (8, 8, 160, 13_631_477),
            // 2^32 * 125_000 / 40_000_000 = 13_421_773
            Self::Msk500k => (8, 4, 80, 13_421_773),
            // 2^32 * 250_000 / 40_000_000 = 26_843_546
            Self::Turbo1m => (4, 4, 40, 26_843_546),
            // 2^32 * 500_000 / 40_000_000 = 53_687_091
            Self::Turbo2m => (2, 4, 20, 53_687_091),
            // 2^32 * 1_000_000 / 40_000_000 = 107_374_182
            Self::Turbo4m => (1, 4, 10, 107_374_182),
            // 2^32 * 2.5M / 40M = 2^32 * 5M / 80M = 268_435_456 (exact quarter-turn at 4 sps)
            Self::Turbo10m | Self::Turbo20m => (1, 4, 4, 0x1000_0000),
        }
    }

    /// Returns `true` when this profile uses the `40.000 MS/s` wideband ADC clock.
    #[must_use]
    pub const fn is_40msps(self) -> bool {
        matches!(self, Self::Turbo10m)
    }

    /// Returns `true` when this profile uses the `80.000 MS/s` wideband ADC/DAC clock.
    #[must_use]
    pub const fn is_80msps(self) -> bool {
        matches!(self, Self::Turbo20m)
    }

    /// Native RX ADC sample rate in Hz (`16_000_000`, `40_000_000`, or `80_000_000`).
    #[must_use]
    pub const fn rx_sample_rate_hz(self) -> u32 {
        match self {
            Self::Turbo20m => 80_000_000,
            Self::Turbo10m => 40_000_000,
            _ => 16_000_000,
        }
    }

    /// Native TX DAC sample rate in Hz (`80_000_000` for `Turbo20m`, `40_000_000` otherwise).
    #[must_use]
    pub const fn tx_sample_rate_hz(self) -> u32 {
        if self.is_80msps() {
            80_000_000
        } else {
            40_000_000
        }
    }

    /// Channel center frequency in kHz (`2400..=2481 MHz`).
    #[must_use]
    pub const fn channel_khz(ch: u8) -> u32 {
        2_400_000 + (ch as u32) * 1_000
    }
}

/// Caller-owned scratch buffers for zero-heap CC2510 demodulation (~9.2 KiB).
pub struct Cc2510Scratch {
    fm: [i16; MAX_FM],
    bits: [u8; MAX_BITS],
}

impl Cc2510Scratch {
    /// Creates zero-initialized scratch memory suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            fm: [0; MAX_FM],
            bits: [0; MAX_BITS],
        }
    }
}

impl Default for Cc2510Scratch {
    fn default() -> Self {
        Self::new()
    }
}

/// Decoded and CRC-16 verified TI CC2510 / RF4 packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cc2510Packet {
    /// 1-byte destination address (`wire[1]`).
    pub addr: u8,
    /// 16-bit little-endian network ID (`wire[2..4]`).
    pub network_id: u16,
    /// Session payload length (`0..=MAX_PAYLOAD`).
    pub len: u8,
    /// Estimated carrier frequency offset in kHz.
    pub cfo_khz: i16,
    /// Verified CC2510 CRC-16 (`0x8005`).
    pub crc: u16,
    /// Decoded session payload (`&payload[..len as usize]`).
    pub payload: [u8; MAX_PAYLOAD],
}

impl Cc2510Packet {
    /// Returns the valid session payload slice.
    #[must_use]
    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }
}

/// Builds a complete on-air CC2510/RF4 byte frame
/// (`4B 0xAA + 4B sync + PN9([len, addr, net, pay, crc16]) + 0x55`).
///
/// Returns the number of bytes written to `out` (`0` if `payload.len() > MAX_PAYLOAD`
/// or `out` is too small).
pub fn build_air_bytes(
    sync16: u16,
    addr: u8,
    network_id: u16,
    payload: &[u8],
    out: &mut [u8],
) -> usize {
    if payload.len() > MAX_PAYLOAD {
        return 0;
    }
    let wire_len = 3 + payload.len();
    let total = 4 + 4 + 1 + wire_len + 2 + 1;
    if out.len() < total {
        return 0;
    }

    let mut pos = 0usize;
    out[pos..pos + 4].fill(0xAA);
    pos += 4;
    let s_hi = (sync16 >> 8) as u8;
    let s_lo = sync16 as u8;
    out[pos] = s_hi;
    out[pos + 1] = s_lo;
    out[pos + 2] = s_hi;
    out[pos + 3] = s_lo;
    pos += 4;

    let wire_start = pos;
    out[pos] = wire_len as u8;
    out[pos + 1] = addr;
    out[pos + 2] = network_id as u8;
    out[pos + 3] = (network_id >> 8) as u8;
    pos += 4;
    out[pos..pos + payload.len()].copy_from_slice(payload);
    pos += payload.len();

    let crc = crc16_cc2510(&out[wire_start..pos]);
    out[pos] = (crc >> 8) as u8;
    out[pos + 1] = crc as u8;
    pos += 2;

    pn9_xor(&mut out[wire_start..pos]);
    out[pos] = 0x55;
    pos + 1
}

/// Modulates `air_bytes` (MSB-first) into baseband I/Q at the profile's native DAC rate
/// (`40 MS/s` for `Gfsk250k..=Turbo4m`, `80 MS/s` for `Turbo10m`/`Turbo20m`).
///
/// Returns the number of samples written to `out`.
pub fn modulate_40msps(
    profile: Cc2510Profile,
    air_bytes: &[u8],
    amp: i16,
    out: &mut [Sample],
) -> usize {
    let (_, _, tx_sps, dphi) = profile.params();
    modulate_2fsk_bytes(air_bytes, tx_sps, dphi, amp.clamp(1, 240), out)
}

/// Modulates `air_bytes` into a pre-packed Espressif 10-bit DAC stream at the profile's
/// native DAC rate (`40 MS/s` or `80 MS/s`) using `accel`.
pub fn modulate_40msps_dac_iq10_with<A: DspAccel>(
    accel: A,
    profile: Cc2510Profile,
    air_bytes: &[u8],
    amp: i16,
    out: &mut [u32],
) -> usize {
    let (_, _, tx_sps, dphi) = profile.params();
    accel.modulate_2fsk_bytes_dac_iq10(air_bytes, tx_sps, dphi, amp.clamp(1, 240), out)
}

/// Modulates `air_bytes` into a pre-packed Espressif 10-bit DAC stream at the profile's
/// native DAC rate (`40 MS/s` or `80 MS/s`).
pub fn modulate_40msps_dac_iq10(
    profile: Cc2510Profile,
    air_bytes: &[u8],
    amp: i16,
    out: &mut [u32],
) -> usize {
    modulate_40msps_dac_iq10_with(ScalarDsp, profile, air_bytes, amp, out)
}

#[inline]
fn read_byte_msb(bits: &[u8], pos: usize) -> u8 {
    let mut v = 0u8;
    for &b in &bits[pos..pos + 8] {
        v = (v << 1) | (b & 1);
    }
    v
}

fn scan_bits_for_cc2510(
    bits: &[u8],
    sync32: u32,
    cfo_khz: i16,
    on_packet: &mut impl FnMut(&Cc2510Packet),
) -> usize {
    if bits.len() < 32 + 48 {
        return 0;
    }
    let inv_sync32 = !sync32;
    let mut sh = 0u32;
    for &b in &bits[..31] {
        sh = (sh << 1) | u32::from(b);
    }
    let mut found = 0usize;
    let mut pos = 0usize;
    while pos + 32 + 48 <= bits.len() {
        sh = (sh << 1) | u32::from(bits[pos + 31]);
        // `d & (d - 1) == 0` tests `popcount(d) <= 1` in 2 ALU ops without a popcnt instruction.
        let d_pos = sh ^ sync32;
        let d_neg = sh ^ inv_sync32;
        let xor_mask = if (d_pos & d_pos.wrapping_sub(1)) == 0 {
            0x00u8
        } else if (d_neg & d_neg.wrapping_sub(1)) == 0 {
            0xFFu8
        } else {
            pos += 1;
            continue;
        };
        // CC2510 PN9 starts with LFSR = 0x01FF, so byte 0 of the whitening keystream is
        // always 0xFF. XORing the first whitened byte with 0xFF recovers wire_len immediately.
        let raw_len = read_byte_msb(bits, pos + 32) ^ xor_mask;
        let wire_len = usize::from(raw_len ^ 0xFF);
        if !(3..=3 + MAX_PAYLOAD).contains(&wire_len) {
            pos += 1;
            continue;
        }
        let wire_bytes = 1 + wire_len + 2;
        if pos + 32 + wire_bytes * 8 > bits.len() {
            pos += 1;
            continue;
        }
        let mut wire = [0u8; 1 + 3 + MAX_PAYLOAD + 2];
        for (i, slot) in wire[..wire_bytes].iter_mut().enumerate() {
            *slot = read_byte_msb(bits, pos + 32 + i * 8) ^ xor_mask;
        }
        pn9_xor(&mut wire[..wire_bytes]);
        let got_crc = u16::from_be_bytes([wire[1 + wire_len], wire[2 + wire_len]]);
        let exp_crc = crc16_cc2510(&wire[..=wire_len]);
        if got_crc != exp_crc {
            pos += 1;
            continue;
        }
        let pay_len = wire_len - 3;
        let mut payload = [0u8; MAX_PAYLOAD];
        payload[..pay_len].copy_from_slice(&wire[4..4 + pay_len]);
        let pkt = Cc2510Packet {
            addr: wire[1],
            network_id: u16::from_le_bytes([wire[2], wire[3]]),
            len: pay_len as u8,
            cfo_khz,
            crc: got_crc,
            payload,
        };
        on_packet(&pkt);
        found += 1;
        pos += 32 + wire_bytes * 8;
        if pos + 32 + 48 <= bits.len() {
            sh = 0;
            for &b in &bits[pos..pos + 31] {
                sh = (sh << 1) | u32::from(b);
            }
        }
    }
    found
}

/// 4-samples-per-symbol slicer using a 3-tap matched filter `[1, 2, 1]` centered
/// on each symbol eye (`fm[i - 1] + 2 * fm[i] + fm[i + 1] > 4 * thr`).
///
/// Averaging the center sample with its two immediate neighbors suppresses
/// high-frequency FM discriminator noise while preserving sharp transitions
/// between adjacent bits, and delegates directly to hardware-accelerated
/// `DspAccel::msk4m_{find_sync,slice_bytes}`.
fn demod_fm_slice_4sps<A: DspAccel>(
    accel: A,
    fm: &[i16],
    sync32: u32,
    thr: i16,
    cfo_khz: i16,
    on_packet: &mut impl FnMut(&Cc2510Packet),
) -> usize {
    let thr4 = i32::from(thr) * 4;
    let mut found = 0usize;
    for ph in [0usize, 2, 1, 3] {
        let max_bits = (fm.len().saturating_sub(1).saturating_sub(ph) >> 2).min(MAX_BITS);
        if max_bits < 32 + 48 {
            continue;
        }
        let mut start_bit = 0usize;
        while let Some((pos, xor_mask)) =
            accel.msk4m_find_sync(fm, ph, start_bit, max_bits, thr4, sync32)
        {
            if pos + 32 + 48 > max_bits {
                break;
            }
            let len_idx = ph + ((pos + 32) << 2);
            let mut raw_len = [0u8; 1];
            accel.msk4m_slice_bytes(fm, len_idx, thr4, xor_mask, &mut raw_len);
            // First PN9 whitening byte is 0xFF (`LFSR init = 0x01FF`), so XOR 0xFF recovers length.
            let wire_len = usize::from(raw_len[0] ^ 0xFF);
            if !(3..=3 + MAX_PAYLOAD).contains(&wire_len) {
                start_bit = pos + 1;
                continue;
            }
            let wire_bytes = 1 + wire_len + 2;
            if pos + 32 + wire_bytes * 8 > max_bits {
                start_bit = pos + 1;
                continue;
            }
            let mut wire = [0u8; 1 + 3 + MAX_PAYLOAD + 2];
            accel.msk4m_slice_bytes(fm, len_idx, thr4, xor_mask, &mut wire[..wire_bytes]);
            pn9_xor(&mut wire[..wire_bytes]);
            let got_crc = u16::from_be_bytes([wire[1 + wire_len], wire[2 + wire_len]]);
            let exp_crc = crc16_cc2510(&wire[..=wire_len]);
            if got_crc != exp_crc {
                start_bit = pos + 1;
                continue;
            }
            let pay_len = wire_len - 3;
            let mut payload = [0u8; MAX_PAYLOAD];
            payload[..pay_len].copy_from_slice(&wire[4..4 + pay_len]);
            let pkt = Cc2510Packet {
                addr: wire[1],
                network_id: u16::from_le_bytes([wire[2], wire[3]]),
                len: pay_len as u8,
                cfo_khz,
                crc: got_crc,
                payload,
            };
            on_packet(&pkt);
            found += 1;
            start_bit = pos + 32 + wire_bytes * 8;
        }
        if found > 0 {
            return found;
        }
    }
    0
}

fn demod_fm_slice_with<A: DspAccel>(
    accel: A,
    profile: Cc2510Profile,
    fm_n: usize,
    sync16: u16,
    scratch: &mut Cc2510Scratch,
    mut on_packet: impl FnMut(&Cc2510Packet),
) -> usize {
    let (decim, sps, _, _) = profile.params();
    if fm_n < 80 * sps {
        return 0;
    }
    let thr = accel.fm_threshold_q12(&scratch.fm[..fm_n]);
    let base_khz = (profile.rx_sample_rate_hz() / 1_000) as usize;
    let fs_khz = (base_khz / decim) as i32;
    let cfo_khz = ((i32::from(thr) * (fs_khz / 2)) / 4096) as i16;
    let sync32 = (u32::from(sync16) << 16) | u32::from(sync16);

    if sps == 4 {
        return demod_fm_slice_4sps(
            accel,
            &scratch.fm[..fm_n],
            sync32,
            thr,
            cfo_khz,
            &mut on_packet,
        );
    }

    // Probe opposite phases first (`0, 4, 2, 6, ...` for sps=8) so clean signals lock
    // on the first or second pass instead of scanning edge phases first.
    let phase_order: &[usize] = &[0, 4, 2, 6, 1, 5, 3, 7];
    for &ph in phase_order.iter().take(sps) {
        let mut nb = 0usize;
        for &v in scratch.fm[ph..fm_n].iter().step_by(sps) {
            if nb >= MAX_BITS {
                break;
            }
            scratch.bits[nb] = u8::from(v > thr);
            nb += 1;
        }
        let found = scan_bits_for_cc2510(&scratch.bits[..nb], sync32, cfo_khz, &mut on_packet);
        if found > 0 {
            return found;
        }
    }
    0
}

/// Hardware-accelerated variant of [`demod_iq10_window`] using `accel`.
pub fn demod_iq10_window_with<A: DspAccel>(
    accel: A,
    profile: Cc2510Profile,
    words: &[u32],
    sync16: u16,
    scratch: &mut Cc2510Scratch,
    on_packet: impl FnMut(&Cc2510Packet),
) -> usize {
    let (decim, _, _, _) = profile.params();
    let fm_n = accel.fm_demod_quad_iq10(words, decim, &mut scratch.fm);
    demod_fm_slice_with(accel, profile, fm_n, sync16, scratch, on_packet)
}

/// Demodulates an already burst-gated slice of packed Espressif 10-bit words
/// using the division-free quadrature cross-product FM discriminator.
pub fn demod_iq10_window(
    profile: Cc2510Profile,
    words: &[u32],
    sync16: u16,
    scratch: &mut Cc2510Scratch,
    on_packet: impl FnMut(&Cc2510Packet),
) -> usize {
    demod_iq10_window_with(ScalarDsp, profile, words, sync16, scratch, on_packet)
}

/// Zero-copy CC2510 demodulator operating directly on packed Espressif 10-bit `16 MS/s` words.
pub fn demod_iq10_16msps(
    profile: Cc2510Profile,
    words: &[u32],
    sync16: u16,
    scratch: &mut Cc2510Scratch,
    on_packet: impl FnMut(&Cc2510Packet),
) -> usize {
    let Some((lo, hi)) = find_burst_window_iq10(words, BurstGateConfig::SENSITIVE) else {
        return 0;
    };
    demod_iq10_window(profile, &words[lo..hi], sync16, scratch, on_packet)
}

/// Demodulates CC2510/RF4 packets from a `16 MS/s` baseband slice.
pub fn demod_16msps(
    profile: Cc2510Profile,
    samples: &[Sample],
    sync16: u16,
    scratch: &mut Cc2510Scratch,
    on_packet: impl FnMut(&Cc2510Packet),
) -> usize {
    let (decim, _, _, _) = profile.params();
    let fm_n = fm_demod_boxcar_samples(samples, decim, &mut scratch.fm);
    demod_fm_slice_with(ScalarDsp, profile, fm_n, sync16, scratch, on_packet)
}

/// Configuration profile for [`Cc2510Modem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cc2510ModemProfile {
    /// Bitrate / modulation profile (`Gfsk250k`, `Msk500k`, `Turbo1m`, ...).
    pub phy: Cc2510Profile,
    /// 16-bit sync word (transmitted twice as 32-bit sync).
    pub sync16: u16,
    /// Burst gate configuration.
    pub gate: BurstGateConfig,
}

/// Zero-sized TI CC2510 / RF4 modem implementing [`BurstRxModem`] and [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct Cc2510Modem;

impl BurstRxModem for Cc2510Modem {
    type Profile = Cc2510ModemProfile;
    type Scratch = Cc2510Scratch;
    type Frame = Cc2510Packet;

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
        mut on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        demod_iq10_window(profile.phy, words, profile.sync16, scratch, |pkt| {
            on_frame(
                pkt,
                RxMeta {
                    cfo_khz: pkt.cfo_khz,
                    ..RxMeta::default()
                },
            );
        })
    }
}

impl TxModem for Cc2510Modem {
    type Profile = Cc2510ModemProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = FskBytesTxStream<'a>;

    fn begin_tx<'a>(
        &'a self,
        profile: Self::Profile,
        air_bytes: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a> {
        let (_, _, tx_sps, dphi) = profile.phy.params();
        FskBytesTxStream::new(
            air_bytes,
            tx_sps,
            dphi,
            amp.clamp(1, 240),
            profile.phy.tx_sample_rate_hz(),
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use sdr_core::TxStream;

    #[test]
    fn tx_rx_roundtrip_all_profiles() {
        let mut air = [0u8; MAX_AIR_BYTES];
        let payload = b"HELLO-CC2510-RS";
        let n_air = build_air_bytes(DEFAULT_SYNC16, 0x42, 0x1337, payload, &mut air);
        assert!(n_air > 20);

        let mut tx = std::vec![Sample::ZERO; 40_000];
        let mut rx = std::vec![Sample::ZERO; MAX_INPUT_SAMPLES];
        let mut scratch = Cc2510Scratch::new();

        for profile in [
            Cc2510Profile::Turbo4m,
            Cc2510Profile::Turbo2m,
            Cc2510Profile::Turbo1m,
            Cc2510Profile::Msk500k,
            Cc2510Profile::Gfsk250k,
        ] {
            let n_tx = modulate_40msps(profile, &air[..n_air], 192, &mut tx);
            rx.fill(Sample::ZERO);
            let n_rx = ((n_tx * 2) / 5).min(MAX_INPUT_SAMPLES - 128);
            for i in 0..n_rx {
                rx[64 + i] = tx[(i * 5) / 2];
            }

            let mut got = None;
            let cnt = demod_16msps(
                profile,
                &rx[..n_rx + 128],
                DEFAULT_SYNC16,
                &mut scratch,
                |p| got = Some(*p),
            );
            assert_eq!(cnt, 1, "failed demod_16msps for {profile:?}");
            let pkt = got.expect("decoded packet");
            assert_eq!(pkt.addr, 0x42);
            assert_eq!(pkt.network_id, 0x1337);
            assert_eq!(pkt.payload_bytes(), payload);
        }

        // Verify 40 MS/s (Turbo10m) and 80 MS/s (Turbo20m) wideband profiles (1:1 TX->RX
        // sample rate via DAC->RX iq10 remap) and confirm native TxModem sample rates.
        let mut dac = std::vec![0u32; 4_096];
        let mut iq10 = std::vec![0u32; 4_096];
        for (profile, expected_rate) in [
            (Cc2510Profile::Turbo10m, 40_000_000u32),
            (Cc2510Profile::Turbo20m, 80_000_000u32),
        ] {
            let prof = Cc2510ModemProfile {
                phy: profile,
                sync16: DEFAULT_SYNC16,
                gate: BurstGateConfig::LOW_LATENCY_ISM,
            };
            let stream = Cc2510Modem.begin_tx(prof, &air[..n_air], 192);
            assert_eq!(stream.sample_rate_hz(), expected_rate);
            assert_eq!(profile.rx_sample_rate_hz(), expected_rate);

            let n_tx = modulate_40msps_dac_iq10(profile, &air[..n_air], 192, &mut dac);
            iq10.fill(Sample::ZERO.to_esp_iq10());
            for i in 0..n_tx {
                iq10[64 + i] = Sample::from_esp_dac_iq10(dac[i]).to_esp_iq10();
            }
            let mut got = None;
            let cnt = demod_iq10_window(
                profile,
                &iq10[..n_tx + 128],
                DEFAULT_SYNC16,
                &mut scratch,
                |p| got = Some(*p),
            );
            assert_eq!(cnt, 1, "failed 80 MS/s demod for {profile:?}");
            let pkt = got.expect("decoded 80 MS/s packet");
            assert_eq!(pkt.addr, 0x42);
            assert_eq!(pkt.network_id, 0x1337);
            assert_eq!(pkt.payload_bytes(), payload);
        }
    }

    #[test]
    fn burst_extractor_recovers_chunk_split_turbo1m_packet() {
        use sdr_core::dsp::{BurstExtractor, BurstGateConfig};

        let mut air = [0u8; MAX_AIR_BYTES];
        let payload = b"SPLIT-SEAM-OK";
        let n_air = build_air_bytes(DEFAULT_SYNC16, 0x42, 0x1337, payload, &mut air);

        let mut tx = std::vec![Sample::ZERO; 16_000];
        let n_tx = modulate_40msps(Cc2510Profile::Turbo1m, &air[..n_air], 192, &mut tx);
        let n_rx = (n_tx * 2) / 5;

        // Place packet starting at sample 3_072 so it straddles the 4_096-sample bank flip.
        let quiet = Sample::new(2, -1).to_esp_iq10();
        let mut stream = std::vec![quiet; 12_288];
        for i in 0..n_rx {
            stream[3_072 + i] = tx[(i * 5) / 2].to_esp_iq10();
        }

        let mut ext = BurstExtractor::<8_192>::new();
        let mut scratch = Cc2510Scratch::new();
        let mut decoded = std::vec::Vec::new();
        for chunk in stream.as_chunks::<4_096>().0 {
            ext.push_chunk(chunk, BurstGateConfig::FAST_ISM, |burst| {
                demod_iq10_window(
                    Cc2510Profile::Turbo1m,
                    burst,
                    DEFAULT_SYNC16,
                    &mut scratch,
                    |pkt| decoded.push(*pkt),
                );
            });
        }
        assert_eq!(
            decoded.len(),
            1,
            "expected 1 stitched packet across bank flip"
        );
        assert_eq!(decoded[0].payload_bytes(), payload);
    }
}
