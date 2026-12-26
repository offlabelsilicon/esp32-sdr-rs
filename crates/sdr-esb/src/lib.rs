//! Nordic nRF24L01+ / Beken BK2425 Enhanced `ShockBurst` (ESB) 1 Mbps 2-GFSK modem.
//!
//! Pure `no_std`, zero-heap, zero-float implementation with explicit static
//! scratch memory (`EsbScratch`, ~10 KB).
#![no_std]

pub mod mx3;

use sdr_core::dsp::{
    BurstGateConfig, crc16_ccitt_bits, find_burst_window_iq10, fm_demod_boxcar_samples,
    fm_demod_quad_iq10, modulate_2fsk_bits, modulate_2fsk_bits_dac_iq10,
};
use sdr_core::{BurstRxModem, DspAccel, FskBitsTxStream, RxMeta, Sample, ScalarDsp, TxModem};

/// Maximum 16 MS/s input samples per demod call (`1.024 ms`).
pub const MAX_INPUT_SAMPLES: usize = 16_384;
/// Boxcar decimation factor (`16 MS/s -> 4 MS/s`, 4 samples/symbol at 1 Mbps).
const DECIM: usize = 4;
const MAX_FM: usize = MAX_INPUT_SAMPLES / DECIM;
const MAX_BITS: usize = MAX_FM / 4 + 4;

/// Maximum ESB payload length in bytes.
pub const MAX_PAYLOAD: usize = 32;
/// Length of an ESB Auto-ACK bitstream (4 lead + 8 preamble + 40 addr + 9 PCF + 16 CRC + 3 tail).
pub const ACK_BITS: usize = 80;
/// Maximum ESB data frame bitstream length (`ACK_BITS + 32 * 8`).
pub const MAX_FRAME_BITS: usize = ACK_BITS + MAX_PAYLOAD * 8;

/// Caller-owned scratch buffers for zero-heap ESB demodulation (~9.2 KB).
pub struct EsbScratch {
    fm: [i16; MAX_FM],
    bits: [u8; MAX_BITS],
}

impl EsbScratch {
    /// Creates zero-initialized scratch memory suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            fm: [0; MAX_FM],
            bits: [0; MAX_BITS],
        }
    }
}

impl Default for EsbScratch {
    fn default() -> Self {
        Self::new()
    }
}

/// Decoded and CRC-16-CCITT verified Enhanced `ShockBurst` packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EsbPacket {
    /// 5-byte ESB target address.
    pub addr: [u8; 5],
    /// 2-bit ESB Packet ID (`0..=3`).
    pub pid: u8,
    /// 1-bit ESB `NO_ACK` flag.
    pub no_ack: bool,
    /// Payload length (`0..=32`).
    pub len: u8,
    /// Estimated carrier frequency offset in kHz.
    pub cfo_khz: i16,
    /// Verified CRC-16-CCITT value.
    pub crc: u16,
    /// Sample offset (in 16 MS/s input samples) of the packet's final bit.
    pub end_sample: usize,
    /// Raw payload bytes (valid slice is `&payload[..len as usize]`).
    pub payload: [u8; MAX_PAYLOAD],
}

impl EsbPacket {
    /// Returns the valid payload slice.
    #[must_use]
    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }
}

#[inline]
fn read_bits_msb(bits: &[u8], pos: usize, count: usize, inv: u8) -> u32 {
    let mut v = 0u32;
    for &b in &bits[pos..pos + count] {
        v = (v << 1) | u32::from((b ^ inv) & 1);
    }
    v
}

const MASK40: u64 = (1u64 << 40) - 1;

#[inline]
fn addr_match(diff: u64, max_addr_err: u8) -> bool {
    if diff == 0 {
        return true;
    }
    if max_addr_err == 1 {
        return (diff & diff.wrapping_sub(1)) == 0;
    }
    max_addr_err > 1 && diff.count_ones() <= u32::from(max_addr_err)
}

/// Matcher parameters grouped for [`scan_bits_for_esb`].
struct EsbScanParams {
    addr: [u8; 5],
    target40: u64,
    max_addr_err: u8,
    cfo_khz: i16,
    ph: usize,
}

/// Scans a hard-sliced 1 Mbps bitstream for ESB frames matching `params.target40`.
///
/// On-air ESB frames are bit-packed rather than byte-aligned because the Packet
/// Control Field (PCF) immediately after the 40-bit address is 9 bits wide:
/// `[len: 6 bits][pid: 2 bits][no_ack: 1 bit]`. That odd 9-bit header shifts every
/// subsequent payload byte and the trailing 16-bit CRC-CCITT by 1 bit relative to
/// the address boundary, so all fields and CRC bits are extracted bit-by-bit.
fn scan_bits_for_esb(
    bits: &[u8],
    params: &EsbScanParams,
    on_packet: &mut impl FnMut(&EsbPacket),
) -> usize {
    if bits.len() < 65 {
        return 0;
    }
    let inv_target40 = (!params.target40) & MASK40;
    let mut sh = 0u64;
    for &b in &bits[..39] {
        sh = (sh << 1) | u64::from(b);
    }
    let mut found = 0usize;
    let mut pos = 0usize;
    while pos + 65 <= bits.len() {
        sh = ((sh << 1) | u64::from(bits[pos + 39])) & MASK40;
        let inv = if addr_match(sh ^ params.target40, params.max_addr_err) {
            0u8
        } else if addr_match(sh ^ inv_target40, params.max_addr_err) {
            1u8
        } else {
            pos += 1;
            continue;
        };
        // 9-bit ESB PCF at pos+40..pos+49: 6-bit payload length, 2-bit PID, 1-bit NO_ACK.
        let plen = read_bits_msb(bits, pos + 40, 6, inv) as u8;
        if usize::from(plen) > MAX_PAYLOAD {
            pos += 1;
            continue;
        }
        // CRC-16-CCITT covers 40 address bits + 9 PCF bits + payload bits (bit-packed).
        let data_bits = 49 + usize::from(plen) * 8;
        if pos + data_bits + 16 > bits.len() {
            pos += 1;
            continue;
        }
        let got_crc = read_bits_msb(bits, pos + data_bits, 16, inv) as u16;
        let calc_crc = if inv == 0 {
            crc16_ccitt_bits(&bits[pos..pos + data_bits])
        } else {
            let mut inv_buf = [0u8; 49 + MAX_PAYLOAD * 8];
            for (dst, &b) in inv_buf[..data_bits]
                .iter_mut()
                .zip(&bits[pos..pos + data_bits])
            {
                *dst = b ^ 1;
            }
            crc16_ccitt_bits(&inv_buf[..data_bits])
        };
        if got_crc != calc_crc {
            pos += 1;
            continue;
        }
        let mut payload = [0u8; MAX_PAYLOAD];
        for (i, slot) in payload[..usize::from(plen)].iter_mut().enumerate() {
            *slot = read_bits_msb(bits, pos + 49 + i * 8, 8, inv) as u8;
        }
        let pkt = EsbPacket {
            addr: params.addr,
            pid: read_bits_msb(bits, pos + 46, 2, inv) as u8,
            no_ack: (bits[pos + 48] ^ inv) != 0,
            len: plen,
            cfo_khz: params.cfo_khz,
            crc: got_crc,
            end_sample: ((pos + data_bits + 16) * 4 + params.ph) * DECIM,
            payload,
        };
        on_packet(&pkt);
        found += 1;
        pos += data_bits + 16;
        if pos + 65 <= bits.len() {
            sh = 0;
            for &b in &bits[pos..pos + 39] {
                sh = (sh << 1) | u64::from(b);
            }
        }
    }
    found
}

fn demod_fm_slice_with<A: DspAccel>(
    accel: A,
    fm_n: usize,
    win_lo: usize,
    addr: [u8; 5],
    max_addr_err: u8,
    scratch: &mut EsbScratch,
    mut on_packet: impl FnMut(&EsbPacket),
) -> usize {
    if fm_n < 120 {
        return 0;
    }

    let thr = accel.fm_threshold_q12(&scratch.fm[..fm_n]);
    let cfo_khz = ((i32::from(thr) * 2000) / 4096) as i16;
    let mut target40 = 0u64;
    for b in addr {
        target40 = (target40 << 8) | u64::from(b);
    }

    for ph in [0usize, 2, 1, 3] {
        let mut nb = 0usize;
        for &v in scratch.fm[ph..fm_n].iter().step_by(4) {
            if nb >= MAX_BITS {
                break;
            }
            scratch.bits[nb] = u8::from(v > thr);
            nb += 1;
        }
        let params = EsbScanParams {
            addr,
            target40,
            max_addr_err,
            cfo_khz,
            ph,
        };
        let found = scan_bits_for_esb(&scratch.bits[..nb], &params, &mut |pkt| {
            let mut shifted = *pkt;
            shifted.end_sample += win_lo;
            on_packet(&shifted);
        });
        if found > 0 {
            return found;
        }
    }
    0
}

/// Hardware-accelerated variant of [`demod_iq10_window`] using `accel` (IRAM ASM `decim=4`
/// FM demod + fast strided IRAM threshold on `ESP32-S3`).
pub fn demod_iq10_window_with<A: DspAccel>(
    accel: A,
    words: &[u32],
    addr: [u8; 5],
    max_addr_err: u8,
    scratch: &mut EsbScratch,
    on_packet: impl FnMut(&EsbPacket),
) -> usize {
    let fm_n = accel.fm_demod_quad_iq10(words, DECIM, &mut scratch.fm);
    demod_fm_slice_with(accel, fm_n, 0, addr, max_addr_err, scratch, on_packet)
}

/// Demodulates an already burst-gated slice of packed Espressif 10-bit `16 MS/s` words
/// using the division-free quadrature FM discriminator (ideal for `BurstExtractor` + Auto-ACK).
pub fn demod_iq10_window(
    words: &[u32],
    addr: [u8; 5],
    max_addr_err: u8,
    scratch: &mut EsbScratch,
    on_packet: impl FnMut(&EsbPacket),
) -> usize {
    demod_iq10_window_with(ScalarDsp, words, addr, max_addr_err, scratch, on_packet)
}

/// Zero-copy ESB demodulator operating directly on packed Espressif 10-bit
/// `16 MS/s` I/Q words with an `O(N/8)` AC burst-energy gate.
pub fn demod_iq10_16msps(
    words: &[u32],
    addr: [u8; 5],
    max_addr_err: u8,
    scratch: &mut EsbScratch,
    on_packet: impl FnMut(&EsbPacket),
) -> usize {
    let Some((win_lo, win_hi)) = find_burst_window_iq10(words, BurstGateConfig::FAST_ISM) else {
        return 0;
    };
    let fm_n = fm_demod_quad_iq10(&words[win_lo..win_hi], DECIM, &mut scratch.fm);
    demod_fm_slice_with(
        ScalarDsp,
        fm_n,
        win_lo,
        addr,
        max_addr_err,
        scratch,
        on_packet,
    )
}

/// Demodulates 1 Mbps 2-GFSK ESB packets matching `addr` (up to `max_addr_err`
/// bit errors, CRC-16-CCITT verified) from a `16 MS/s` baseband slice.
///
/// Calls `on_packet` for each verified frame and returns the count decoded.
pub fn demod_16msps(
    samples: &[Sample],
    addr: [u8; 5],
    max_addr_err: u8,
    scratch: &mut EsbScratch,
    on_packet: impl FnMut(&EsbPacket),
) -> usize {
    let fm_n = fm_demod_boxcar_samples(samples, DECIM, &mut scratch.fm);
    demod_fm_slice_with(ScalarDsp, fm_n, 0, addr, max_addr_err, scratch, on_packet)
}

/// Hardware-accelerated `40 MS/s` packed DAC modulator for ESB bitstreams (`bits.len()`
/// rounded up to bytes with alternating tail padding) using `accel`'s cached quarter-turn MSK table.
///
/// Uses `±250 kHz` deviation (`h = 0.5` Minimum Shift Keying) instead of the `±325 kHz`
/// (`h = 0.65`) deviation in [`modulate_40msps`]: at `1 Mbps`, `±250 kHz` advances phase by
/// exactly `±90°` (`±π/2`, one quarter turn) per bit. That constrains every symbol boundary to
/// the 4 cardinal phase quadrants (`0°, 90°, 180°, 270°`), allowing `accel` to copy precomputed
/// 40-sample DAC slices from a tiny IRAM lookup table with zero per-sample NCO math while staying
/// well inside an nRF24L01+/BK2425 receiver's FM discriminator passband.
pub fn modulate_bits_40msps_dac_iq10_with<A: DspAccel>(
    accel: A,
    bits: &[u8],
    amp: i16,
    out: &mut [u32],
) -> usize {
    // 2^32 * 250_000 / 40_000_000 = 26_843_546 (h = 0.5 quarter-turn MSK fast path).
    const DPHI_1M: u32 = 26_843_546;
    let n_bytes = bits.len().div_ceil(8).min(48);
    let mut packed = [0x55u8; 48];
    for (byte_i, slot) in packed[..n_bytes].iter_mut().enumerate() {
        let mut v = 0u8;
        for b in 0..8usize {
            let idx = byte_i * 8 + b;
            let bit = if idx < bits.len() {
                bits[idx] & 1
            } else {
                (b & 1) as u8
            };
            v = (v << 1) | bit;
        }
        *slot = v;
    }
    accel.modulate_2fsk_bytes_dac_iq10(&packed[..n_bytes], 40, DPHI_1M, amp.clamp(1, 240), out)
}

/// Builds an ESB frame bitstream (`0..=32` byte payload) into `out` and returns bit count.
///
/// Wire layout (all fields MSB-first):
/// `4 lead bits | 8-bit preamble (0xAA or 0x55) | 40-bit addr | 9-bit PCF (6b len, 2b PID, 1b NO_ACK) | payload | 16-bit CRC-CCITT | 3 tail bits`.
pub fn build_frame_bits(
    addr: [u8; 5],
    pid: u8,
    no_ack: bool,
    payload: &[u8],
    out: &mut [u8],
) -> usize {
    let total = ACK_BITS + payload.len() * 8;
    if payload.len() > MAX_PAYLOAD || out.len() < total {
        return 0;
    }
    let mut nb = 0usize;
    let pre: u8 = if (addr[0] & 0x80) != 0 { 0xAA } else { 0x55 };
    for _ in 0..4 {
        out[nb] = 1;
        nb += 1;
    }
    for i in (0..8).rev() {
        out[nb] = (pre >> i) & 1;
        nb += 1;
    }
    let crc_start = nb;
    for byte in addr {
        for i in (0..8).rev() {
            out[nb] = (byte >> i) & 1;
            nb += 1;
        }
    }
    let plen = payload.len() as u8;
    for i in (0..6).rev() {
        out[nb] = (plen >> i) & 1;
        nb += 1;
    }
    out[nb] = (pid >> 1) & 1;
    out[nb + 1] = pid & 1;
    out[nb + 2] = u8::from(no_ack);
    nb += 3;
    for &byte in payload {
        for i in (0..8).rev() {
            out[nb] = (byte >> i) & 1;
            nb += 1;
        }
    }
    let crc = crc16_ccitt_bits(&out[crc_start..nb]);
    for i in (0..16).rev() {
        out[nb] = ((crc >> i) & 1) as u8;
        nb += 1;
    }
    for _ in 0..3 {
        out[nb] = 0;
        nb += 1;
    }
    nb
}

/// Builds an 80-bit zero-payload ESB Auto-ACK bitstream (ready for 1 Mbps GFSK TX).
#[must_use]
pub fn build_ack_bits(addr: [u8; 5], pid: u8, no_ack: bool) -> [u8; ACK_BITS] {
    let mut bits = [0u8; ACK_BITS];
    let _ = build_frame_bits(addr, pid, no_ack, &[], &mut bits);
    bits
}

/// Modulates a 1 Mbps ESB bitstream into `40 MS/s` baseband I/Q (`±325 kHz` 2-FSK,
/// `40` samples/bit, zero-float). Returns the number of samples written to `out`.
///
/// Uses `±325 kHz` (`h = 0.65`) rather than the `±250 kHz` quarter-turn MSK fast path in
/// [`modulate_bits_40msps_dac_iq10_with`]: nRF24L01+ hardware typically transmits wider than
/// `±250 kHz` (around `±320 kHz`), so this general NCO path maximizes discriminator SNR margin
/// when IRAM table-copy speed is not required.
pub fn modulate_40msps(bits: &[u8], amp: i16, out: &mut [Sample]) -> usize {
    // 2^32 * 325_000 / 40_000_000 = 34_896_609 phase units/sample.
    const DPHI: u32 = 34_896_609;
    modulate_2fsk_bits(bits, 40, DPHI, amp, out)
}

/// Modulates a 1 Mbps ESB bitstream into `40 MS/s` pre-packed Espressif 10-bit DAC words
/// (`±325 kHz` 2-FSK, `40` samples/bit) for zero-copy direct-to-Bank-1 Auto-ACK TX.
pub fn modulate_40msps_dac_iq10(bits: &[u8], amp: i16, out: &mut [u32]) -> usize {
    const DPHI: u32 = 34_896_609;
    modulate_2fsk_bits_dac_iq10(bits, 40, DPHI, amp.clamp(1, 240), out)
}

/// Profile parameters for [`EsbModem`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EsbProfile {
    /// 5-byte target ESB address.
    pub addr: [u8; 5],
    /// Allowed address bit errors (`0` or `1`).
    pub max_addr_err: u8,
    /// Burst gate configuration (`LOW_LATENCY_ISM` for Auto-ACK, `FAST_ISM` for passive RX).
    pub gate: BurstGateConfig,
}

/// Zero-sized Layer-4A Nordic ESB modem implementing [`BurstRxModem`] and [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct EsbModem;

impl BurstRxModem for EsbModem {
    type Profile = EsbProfile;
    type Scratch = EsbScratch;
    type Frame = EsbPacket;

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
        demod_iq10_window(words, profile.addr, profile.max_addr_err, scratch, |pkt| {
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

impl TxModem for EsbModem {
    type Profile = EsbProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = FskBitsTxStream<'a>;

    #[inline]
    fn begin_tx<'a>(
        &'a self,
        _profile: Self::Profile,
        frame_bits: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a> {
        const DPHI: u32 = 34_896_609;
        FskBitsTxStream::new(frame_bits, 40, DPHI, amp.clamp(1, 240), 40_000_000)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mx3::Mx3Report;

    #[test]
    fn ack_modulate_40msps_demod_roundtrip() {
        let bits = build_ack_bits(Mx3Report::DEFAULT_ADDR, 2, true);
        let mut tx = [Sample::ZERO; ACK_BITS * 40];
        let n_tx = modulate_40msps(&bits, 280, &mut tx);
        assert_eq!(n_tx, ACK_BITS * 40);

        // Resample 40 MS/s -> 16 MS/s (2.5x) with 64-sample zero padding on both sides.
        let mut rx = [Sample::ZERO; 1536];
        for i in 0..1280usize {
            rx[64 + i] = tx[(i * 5) / 2];
        }

        let mut scratch = EsbScratch::new();
        let mut got = None;
        let count = demod_16msps(&rx, Mx3Report::DEFAULT_ADDR, 0, &mut scratch, |pkt| {
            got = Some(*pkt);
        });
        assert_eq!(count, 1);
        let pkt = got.expect("decoded ACK");
        assert_eq!(pkt.len, 0);
        assert_eq!(pkt.pid, 2);
        assert!(pkt.no_ack);
    }

    #[test]
    fn esb_modem_trait_streaming_tx_and_burst_adapter_roundtrip() {
        use sdr_core::{BurstAdapter, BurstAdapterState, StreamingRxModem, TxStream};

        let profile = EsbProfile {
            addr: Mx3Report::DEFAULT_ADDR,
            max_addr_err: 0,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        };
        let ack_bits = build_ack_bits(profile.addr, 3, true);
        let modem = EsbModem;
        let mut tx_stream = modem.begin_tx(profile, &ack_bits, 192);
        let mut dac = [0u32; ACK_BITS * 40];
        let chunk = tx_stream.next_chunk(&mut dac);
        assert!(chunk.done);
        assert_eq!(chunk.written, ACK_BITS * 40);

        // Resample 40 MS/s DAC -> 16 MS/s RX iq10 words padded with quiet noise floor.
        let quiet = Sample::new(2, -1).to_esp_iq10();
        let mut rx = [quiet; 2_560];
        for i in 0..1_280usize {
            let dac_w = dac[(i * 5) / 2];
            rx[512 + i] = Sample::from_esp_dac_iq10(dac_w).to_esp_iq10();
        }

        let adapter: BurstAdapter<EsbModem, 4_096> = BurstAdapter::new(EsbModem);
        let mut state = BurstAdapterState::new(EsbScratch::new());
        let mut got_pid = None;
        for blk in rx.chunks(256) {
            adapter.push_iq10(profile, blk, &mut state, |pkt, _| {
                got_pid = Some(pkt.pid);
            });
        }
        assert_eq!(got_pid, Some(3));
    }
}
