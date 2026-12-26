//! Pure-integer, `#![no_std]`, zero-heap, zero-float Zadoff-Chu Channel Impulse Response
//! (CIR), Two-Way Time-of-Flight (TWR) ranging, and coherent 64-pulse Micro-Doppler radar engine.
//!
//! Waveform geometry (`16.0 MS/s` RX with `40.0 MS/s` 5:2 interpolated TX, or `80.0 MS/s`
//! direct `1:1` wideband TX/RX):
//! - `N = 256` Zadoff-Chu CAZAC sequence (root `u = 29`, coprime to `256`):
//!   `24.1 dB` periodic processing gain and zero cyclic autocorrelation sidelobes.
//! - Dual-pulse radar frame (`2 x 256` chips plus cyclic prefixes and guards):
//!   - Pulse 0 (`ZC(0)`): phase-coherent CIR + sub-sample peak interpolation
//!     (`1/256` of a sample = `0.244 ns` timing LSB at `16 MS/s`).
//!   - Pulse 1 (`ZC(shift)`): carries an 8-bit telemetry value (`0..=255`, e.g. the
//!     responder's fractional arrival offset `frac_q8`) encoded as an orthogonal cyclic
//!     shift at full `24.1 dB` CAZAC gain with no separate packet modem.
//! - Frequency-domain matched filter uses [`sdr_core::DspAccel::correlate_fft256_iq10`]
//!   (FFT + conjugate multiply + IFFT).
//! - Slow-time 64-pulse coherent [`MicroDopplerTracker`] separates static clutter
//!   (DC bin 0) from moving-target Doppler shift (`dHz` and radial velocity in `cm/s`).

#![no_std]

pub mod cir;
pub mod doppler;
pub mod twr;
pub mod zc;

pub use cir::{
    CirPeak, RadarDetection, RadarScratch, correlate_zc256_with, detect_radar_frame_with,
    detect_radar_pulse0_with, isqrt_u64, sinc_offset_q8,
};
pub use doppler::{DOPPLER_PULSES, DopplerSummary, MicroDopplerTracker};
pub use twr::{compute_tof_ns_x10, decode_frac_telemetry, encode_frac_telemetry};
pub use zc::{
    RADAR_FRAME_CHIPS_16M, RADAR_FRAME_DAC_40M, RADAR_FRAME_DAC_80M, RADAR_PING_DAC_80M, ZC_CP,
    ZC_N, ZC_ROOT, ZC256_Q15, build_radar_frame_dac_40m, build_radar_frame_dac_80m,
    build_radar_ping_dac_80m,
};
