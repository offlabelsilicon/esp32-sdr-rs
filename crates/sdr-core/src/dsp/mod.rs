//! Fixed-point, zero-allocation DSP primitives shared across all protocol crates.
//!
//! Organized by signal-processing stage:
//! - [`fm`]: FM phase-step discriminator, quadrature demodulator, and adaptive threshold.
//! - [`burst`]: DC-removed AC energy burst gate and cross-chunk burst framer.
//! - [`fsk`]: Continuous-phase 2-FSK and quarter-turn MSK baseband modulators.
//! - [`coding`]: Bit/byte CRC-16 variants and TI CC2510 PN9 whitening.

pub mod burst;
pub mod coding;
pub mod fm;
pub mod fsk;

pub use burst::{BurstExtractor, BurstGateConfig, MAX_GATE_SAMPLES, find_burst_window_iq10};
pub use coding::{crc16_cc2510, crc16_ccitt_bits, crc16_ccitt_bytes, pn9_xor};
pub use fm::{fm_demod_boxcar_samples, fm_demod_quad_iq10, fm_discrim_q12, threshold_p5_p95_q12};
pub use fsk::{
    SIN64_Q14, build_dac_lut64, modulate_2fsk_bits, modulate_2fsk_bits_dac_iq10,
    modulate_2fsk_bytes, modulate_2fsk_bytes_dac_iq10,
};
