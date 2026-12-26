//! Zero-cost static-dispatch PHY modem and streaming DAC traits.
//!
//! Separates sub-noise continuous RX ([`StreamingRxModem`]) from positive-SNR
//! burst-gated RX ([`BurstRxModem`]), unifies them via [`BurstAdapter`], and
//! streams arbitrary-length DAC waveforms via [`TxStream`] without heap or
//! monolithic RAM staging buffers.

use crate::dsp::{
    BurstExtractor, BurstGateConfig, build_dac_lut64, modulate_2fsk_bits_dac_iq10,
    modulate_2fsk_bytes_dac_iq10,
};
use crate::sample::SampleTime;

/// RF metadata attached to every demodulated frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RxMeta {
    /// Estimated received signal strength in dBm (`0` if unavailable).
    pub rssi_dbm: i8,
    /// Estimated SNR in 1/16 dB steps (`0` if unavailable).
    pub snr_db_q4: i16,
    /// Estimated carrier frequency offset in kHz.
    pub cfo_khz: i16,
    /// Crystal-locked sample timestamp of the frame.
    pub timestamp: SampleTime,
}

/// Continuous RX modem fed raw `16 MS/s` packed `iq10` ring blocks directly.
///
/// Required for sub-noise waveforms (`CSS` SF7/SF8), polyphase channelizers
/// (`WIDE16`), and continuous spectrum monitors where an energy gate will not fire.
pub trait StreamingRxModem {
    /// Modem operating profile (e.g., spreading factor or channel plan).
    type Profile: Copy;
    /// Caller-owned static state (zero heap).
    type State;
    /// Decoded frame type.
    type Frame;

    /// Resets in-flight demodulation state across half-duplex TX<->RX transitions.
    fn reset(&self, state: &mut Self::State);

    /// Feeds one contiguous chunk of raw `16 MS/s` packed `iq10` words.
    /// Returns the number of frames decoded from this chunk.
    fn push_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        state: &mut Self::State,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize;
}

/// Burst-gated RX modem fed tightly trimmed positive-SNR `16 MS/s` bursts.
pub trait BurstRxModem {
    /// Modem operating profile (e.g., bitrate / modulation).
    type Profile: Copy;
    /// Caller-owned static demodulation scratch (zero heap).
    type Scratch;
    /// Decoded frame type.
    type Frame;

    /// Returns the recommended [`BurstGateConfig`] for `profile`.
    fn gate_config(&self, profile: Self::Profile) -> BurstGateConfig;

    /// Demodulates one burst-gated slice of packed `16 MS/s` `iq10` words.
    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize;
}

/// Caller-owned state pairing a [`BurstExtractor`] with a [`BurstRxModem`]'s scratch.
pub struct BurstAdapterState<S, const MAX_WORDS: usize> {
    /// Stateful cross-chunk burst framer.
    pub extractor: BurstExtractor<MAX_WORDS>,
    /// Underlying burst modem scratch buffers.
    pub scratch: S,
}

impl<S, const MAX_WORDS: usize> BurstAdapterState<S, MAX_WORDS> {
    /// Creates a new adapter state suitable for a `static` / `ConstStaticCell`.
    #[must_use]
    pub const fn new(scratch: S) -> Self {
        Self {
            extractor: BurstExtractor::new(),
            scratch,
        }
    }
}

/// Zero-cost adapter wrapping any [`BurstRxModem`] as a [`StreamingRxModem`]
/// via [`BurstExtractor`], so the HAL circular ring feeds one uniform sink.
#[derive(Clone, Copy, Debug)]
pub struct BurstAdapter<M, const MAX_WORDS: usize> {
    /// Underlying burst-gated modem.
    pub modem: M,
}

impl<M, const MAX_WORDS: usize> BurstAdapter<M, MAX_WORDS> {
    /// Wraps `modem` in a streaming burst-gated adapter.
    #[must_use]
    pub const fn new(modem: M) -> Self {
        Self { modem }
    }
}

impl<M: BurstRxModem, const MAX_WORDS: usize> StreamingRxModem for BurstAdapter<M, MAX_WORDS> {
    type Profile = M::Profile;
    type State = BurstAdapterState<M::Scratch, MAX_WORDS>;
    type Frame = M::Frame;

    #[inline]
    fn reset(&self, state: &mut Self::State) {
        state.extractor.reset_burst();
    }

    #[inline]
    fn push_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        state: &mut Self::State,
        mut on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        let cfg = self.modem.gate_config(profile);
        let mut count = 0usize;
        let modem = &self.modem;
        let scratch = &mut state.scratch;
        state.extractor.push_chunk(words, cfg, |burst| {
            count += modem.demod_burst_iq10(profile, burst, scratch, &mut on_frame);
        });
        count
    }
}

/// Result of filling one DAC DMA bank chunk from a [`TxStream`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxChunk {
    /// Number of packed `u32` DAC words written into `out` (`<= out.len()`).
    pub written: usize,
    /// `true` when this chunk completes the transmission (enables single-bank fast path).
    pub done: bool,
}

/// Stateful, zero-allocation DAC sample generator emitting packed Espressif
/// 10-bit DAC words (`(Q << 10) | I`) chunk-by-chunk into DMA SRAM banks.
pub trait TxStream {
    /// Target DAC playback rate in Hz (`40_000_000` default; `16_000_000` optional
    /// for narrowband `CSS` or `100k` profiles).
    fn sample_rate_hz(&self) -> u32 {
        40_000_000
    }

    /// Fills the next DMA bank chunk (`<= out.len()`).
    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk;
}

/// Optional transmit contract — intentionally omitted by strictly RX-only crates
/// such as `sdr-dect` so regulatory RX-only invariants are enforced at compile time.
pub trait TxModem {
    /// Modem operating profile.
    type Profile: Copy;
    /// Borrowed or owned transmit frame input.
    type TxFrame<'a>
    where
        Self: 'a;
    /// Streaming DAC generator for a single frame.
    type Stream<'a>: TxStream
    where
        Self: 'a;

    /// Starts streaming `frame` at amplitude `amp` (`1..=511`).
    fn begin_tx<'a>(
        &'a self,
        profile: Self::Profile,
        frame: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a>;
}

/// Stateful, zero-heap continuous-phase 2-FSK byte stream implementing [`TxStream`].
///
/// Short packets fit in a single `next_chunk` call (`done == true`) and delegate
/// directly to [`modulate_2fsk_bytes_dac_iq10`] (including the 8-wave quarter-turn
/// MSK fast path), while multi-millisecond frames (e.g. `100k` CC2510) stream
/// seamlessly across Bank 0 <-> Bank 1 with phase continuity.
pub struct FskBytesTxStream<'a> {
    bytes: &'a [u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    sample_rate_hz: u32,
    byte_idx: usize,
    bit_rem: u8,
    samp_rem: usize,
    phase: u32,
}

impl<'a> FskBytesTxStream<'a> {
    /// Creates a new MSB-first 2-FSK byte TX stream.
    #[must_use]
    pub const fn new(
        bytes: &'a [u8],
        sps: usize,
        dphi: u32,
        amp: i16,
        sample_rate_hz: u32,
    ) -> Self {
        Self {
            bytes,
            sps: if sps == 0 { 1 } else { sps },
            dphi,
            amp,
            sample_rate_hz,
            byte_idx: 0,
            bit_rem: 8,
            samp_rem: 0,
            phase: 0,
        }
    }

    #[inline(never)]
    fn next_chunk_streaming(&mut self, out: &mut [u32]) -> TxChunk {
        let lut = build_dac_lut64(self.amp);
        let neg_dphi = self.dphi.wrapping_neg();
        let mut written = 0usize;
        while self.byte_idx < self.bytes.len() && written < out.len() {
            if self.samp_rem == 0 {
                self.samp_rem = self.sps;
            }
            let bit_shift = self.bit_rem - 1;
            let step = if ((self.bytes[self.byte_idx] >> bit_shift) & 1) != 0 {
                self.dphi
            } else {
                neg_dphi
            };
            let take = self.samp_rem.min(out.len() - written);
            for dst in &mut out[written..written + take] {
                self.phase = self.phase.wrapping_add(step);
                *dst = lut[(self.phase >> 26) as usize];
            }
            written += take;
            self.samp_rem -= take;
            if self.samp_rem == 0 {
                self.bit_rem -= 1;
                if self.bit_rem == 0 {
                    self.bit_rem = 8;
                    self.byte_idx += 1;
                }
            }
        }
        TxChunk {
            written,
            done: self.byte_idx >= self.bytes.len() && self.samp_rem == 0,
        }
    }
}

impl TxStream for FskBytesTxStream<'_> {
    #[inline]
    fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    #[inline]
    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        if self.bytes.is_empty() || out.is_empty() {
            return TxChunk {
                written: 0,
                done: self.byte_idx >= self.bytes.len(),
            };
        }
        let total_words = self.bytes.len().saturating_mul(8).saturating_mul(self.sps);
        if self.byte_idx == 0 && self.bit_rem == 8 && self.samp_rem == 0 && total_words <= out.len()
        {
            let written =
                modulate_2fsk_bytes_dac_iq10(self.bytes, self.sps, self.dphi, self.amp, out);
            self.byte_idx = self.bytes.len();
            return TxChunk {
                written,
                done: true,
            };
        }
        self.next_chunk_streaming(out)
    }
}

/// Stateful, zero-heap continuous-phase 2-FSK unpacked-bit stream implementing [`TxStream`].
///
/// Used by bit-aligned protocols such as Enhanced `ShockBurst` (9-bit PCF).
/// Single-bank frames delegate directly to [`modulate_2fsk_bits_dac_iq10`] with zero
/// per-chunk state overhead.
pub struct FskBitsTxStream<'a> {
    bits: &'a [u8],
    sps: usize,
    dphi: u32,
    amp: i16,
    sample_rate_hz: u32,
    bit_idx: usize,
    samp_rem: usize,
    phase: u32,
}

impl<'a> FskBitsTxStream<'a> {
    /// Creates a new unpacked-bit 2-FSK TX stream.
    #[must_use]
    pub const fn new(bits: &'a [u8], sps: usize, dphi: u32, amp: i16, sample_rate_hz: u32) -> Self {
        Self {
            bits,
            sps: if sps == 0 { 1 } else { sps },
            dphi,
            amp,
            sample_rate_hz,
            bit_idx: 0,
            samp_rem: 0,
            phase: 0,
        }
    }

    #[inline(never)]
    fn next_chunk_streaming(&mut self, out: &mut [u32]) -> TxChunk {
        let lut = build_dac_lut64(self.amp);
        let neg_dphi = self.dphi.wrapping_neg();
        let mut written = 0usize;
        while self.bit_idx < self.bits.len() && written < out.len() {
            if self.samp_rem == 0 {
                self.samp_rem = self.sps;
            }
            let step = if (self.bits[self.bit_idx] & 1) != 0 {
                self.dphi
            } else {
                neg_dphi
            };
            let take = self.samp_rem.min(out.len() - written);
            for dst in &mut out[written..written + take] {
                self.phase = self.phase.wrapping_add(step);
                *dst = lut[(self.phase >> 26) as usize];
            }
            written += take;
            self.samp_rem -= take;
            if self.samp_rem == 0 {
                self.bit_idx += 1;
            }
        }
        TxChunk {
            written,
            done: self.bit_idx >= self.bits.len() && self.samp_rem == 0,
        }
    }
}

impl TxStream for FskBitsTxStream<'_> {
    #[inline]
    fn sample_rate_hz(&self) -> u32 {
        self.sample_rate_hz
    }

    #[inline]
    fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        if self.bits.is_empty() || out.is_empty() {
            return TxChunk {
                written: 0,
                done: self.bit_idx >= self.bits.len(),
            };
        }
        let total_words = self.bits.len().saturating_mul(self.sps);
        if self.bit_idx == 0 && self.samp_rem == 0 && total_words <= out.len() {
            let written =
                modulate_2fsk_bits_dac_iq10(self.bits, self.sps, self.dphi, self.amp, out);
            self.bit_idx = self.bits.len();
            return TxChunk {
                written,
                done: true,
            };
        }
        self.next_chunk_streaming(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Sample;
    use crate::dsp::{modulate_2fsk_bits_dac_iq10, modulate_2fsk_bytes_dac_iq10};

    #[test]
    fn fsk_bytes_stream_matches_monolithic_across_chunks() {
        let bytes = [0xAA, 0xD3, 0x91, 0x55];
        let mut mono = [0u32; 32 * 40];
        let n = modulate_2fsk_bytes_dac_iq10(&bytes, 40, 26_843_546, 192, &mut mono);

        // Stream in odd 137-word chunks to prove exact phase continuity across bank splits.
        let mut stream = FskBytesTxStream::new(&bytes, 40, 26_843_546, 192, 40_000_000);
        let mut got = [0u32; 32 * 40];
        let mut pos = 0usize;
        loop {
            let end = (pos + 137).min(got.len());
            let c = stream.next_chunk(&mut got[pos..end]);
            pos += c.written;
            if c.done {
                break;
            }
        }
        assert_eq!(pos, n);
        for i in 0..n {
            let a = Sample::from_esp_dac_iq10(mono[i]);
            let b = Sample::from_esp_dac_iq10(got[i]);
            assert!((a.re - b.re).abs() <= 20);
            assert!((a.im - b.im).abs() <= 20);
        }
    }

    #[test]
    fn fsk_bits_stream_matches_monolithic() {
        let bits = [1u8, 0, 1, 1, 0, 0, 1, 0, 1];
        let mut mono = [0u32; 9 * 40];
        let n = modulate_2fsk_bits_dac_iq10(&bits, 40, 34_896_609, 192, &mut mono);

        let mut stream = FskBitsTxStream::new(&bits, 40, 34_896_609, 192, 40_000_000);
        let mut got = [0u32; 9 * 40];
        let mut pos = 0usize;
        loop {
            let end = (pos + 111).min(got.len());
            let c = stream.next_chunk(&mut got[pos..end]);
            pos += c.written;
            if c.done {
                break;
            }
        }
        assert_eq!(pos, n);
        assert_eq!(&got[..n], &mono[..n]);
    }
}
