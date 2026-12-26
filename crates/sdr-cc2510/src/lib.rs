//! TI CC2510 / RF4 multi-rate GFSK/MSK modem (`250k`, `500k`, `TURBO-1M/2M/4M/10M/20M`).
//!
//! Pure `#![no_std]`, zero-heap, zero-float implementation supporting both
//! burst-gated reception/transmission ([`Cc2510Modem`]) and borrow-safe
//! multi-protocol routing ([`Cc2510Endpoint`]).
#![no_std]

pub mod endpoint;
pub mod phy;

pub use endpoint::{Cc2510Endpoint, Cc2510EndpointConfig, Cc2510EndpointError};
pub use phy::{
    Cc2510Modem, Cc2510ModemProfile, Cc2510Packet, Cc2510Profile, Cc2510Scratch, DEFAULT_CH,
    DEFAULT_SYNC16, MAX_AIR_BYTES, MAX_INPUT_SAMPLES, MAX_PAYLOAD, build_air_bytes, demod_16msps,
    demod_iq10_16msps, demod_iq10_window, demod_iq10_window_with, modulate_40msps,
    modulate_40msps_dac_iq10, modulate_40msps_dac_iq10_with,
};
