//! Hardware-agnostic half-duplex burst/ring SDR trait.
//!
//! Modeled after `nrwave::radio::Radio`: all protocol crates depend strictly on
//! this trait so the exact same code runs on PC fixtures and bare-metal targets.

use crate::modem::TxStream;
use crate::sample::{Sample, SampleTime};

/// Default manual RX gain percentage (`37%`, mapping to hardware index `30` of `0..=82`
/// on ESP32-S3, ~30 dB above minimum).
///
/// Chosen as a balanced short-to-medium-range operating point: avoids ADC saturation
/// between nearby radios while keeping clean block-floating-point FFT headroom
/// (higher idle gain increases noise-floor BFP shift work on `80 MS/s` wideband sweeps).
pub const DEFAULT_RX_GAIN_PCT: u8 = 37;

/// Static hardware capabilities reported by a radio backend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RadioCaps {
    /// Target identifier (e.g. `"esp32s3"`, `"esp32"`, `"fixture"`).
    pub target: &'static str,
    /// True if hardware TX is supported and enabled by board profile.
    pub has_tx: bool,
    /// Minimum tunable LO frequency in kHz.
    pub freq_min_khz: u32,
    /// Maximum tunable LO frequency in kHz.
    pub freq_max_khz: u32,
    /// Native RX sample rate in Hz (e.g. `16_000_000`).
    pub rx_rate_hz: u32,
    /// Native TX sample rate in Hz (`0` when RX-only).
    pub tx_rate_hz: u32,
    /// Maximum single-burst capture length in samples.
    pub max_burst_samples: usize,
}

/// Half-duplex baseband I/Q radio.
pub trait Radio {
    /// Backend-specific error type.
    type Error;

    /// Returns static hardware capabilities.
    fn caps(&self) -> RadioCaps;

    /// Current crystal-locked sample clock.
    fn now(&self) -> SampleTime;

    /// Oldest sample still available in a continuous RX ring buffer.
    fn earliest(&self) -> SampleTime {
        self.now()
    }

    /// Tunes the LO to `freq_khz` (zero-IF).
    ///
    /// # Errors
    /// Returns an error if `freq_khz` is out of range or hardware tuning fails.
    fn tune_khz(&mut self, freq_khz: u32) -> Result<(), Self::Error>;

    /// Sets RX gain as a target-normalized percentage (`0..=100`), or `None` for AGC.
    ///
    /// # Errors
    /// Returns an error if the hardware gain write fails.
    fn set_rx_gain_pct(&mut self, pct: Option<u8>) -> Result<(), Self::Error>;

    /// Captures `burst.len()` complex samples starting at `at` (or immediately if `None`).
    /// Returns the exact sample timestamp of `burst[0]`.
    ///
    /// # Errors
    /// Returns an error if `at` is out of range or the capture engine stalls.
    fn receive(
        &mut self,
        at: Option<SampleTime>,
        burst: &mut [Sample],
    ) -> Result<SampleTime, Self::Error>;

    /// Transmits `burst` starting at `at` (or immediately if `None`).
    ///
    /// # Errors
    /// Returns an error if TX is disabled, `at` has passed, or TX fails.
    fn transmit(&mut self, at: Option<SampleTime>, burst: &[Sample]) -> Result<(), Self::Error>;
}

/// Zero-copy packed `iq10` streaming radio extension for high-throughput
/// bare-metal HALs and host loopback test harnesses.
///
/// Allows [`crate::PacketEndpoint`] implementations (such as `Cc2510Endpoint`
/// and `SdrLinkEndpoint`) to run identically over `ESP32-S3` circular DMA rings
/// and host fixtures under `#![forbid(unsafe_code)]`.
pub trait StreamingRadio: Radio {
    /// Streams contiguous `16 MS/s` packed `iq10` chunks of `chunk_words` for up
    /// to `budget_us` microseconds, stopping early when `on_chunk` returns `false`.
    fn stream_rx_iq10(
        &mut self,
        chunk_words: usize,
        budget_us: u32,
        on_chunk: impl FnMut(&[u32], bool) -> bool,
    );

    /// Streams a [`TxStream`] waveform (single-bank fast path or multi-bank
    /// circular DMA), returning the number of DAC words transmitted.
    ///
    /// # Errors
    /// Returns an error if TX is disabled, out of band, or DMA times out.
    fn transmit_tx_stream(
        &mut self,
        at: Option<SampleTime>,
        stream: &mut impl TxStream,
    ) -> Result<usize, Self::Error>;
}
