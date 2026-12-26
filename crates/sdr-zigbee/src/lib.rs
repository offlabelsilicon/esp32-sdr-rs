//! `sdr-zigbee` — `#![no_std]`, zero-heap, zero-float IEEE 802.15.4-2015 2.4 GHz
//! `250 kbps` O-QPSK DSSS PHY, MAC, and [`sdr_core::PacketEndpoint`].
//!
//! Interoperates with standard 2.4 GHz Zigbee, Thread, Matter, and `OpenEPaperLink`
//! radios on channels `11..=26` (`2405..=2480 MHz`, `5 MHz` spacing):
//! - Standard 16-symbol `32`-chip PN spreading (`2.0 Mcps`, `62.5 ksym/s`, `+9 dB` DSSS gain)
//! - Half-sine pulse-shaped O-QPSK `40.0 MS/s` streaming DAC TX ([`ZigbeeTxStream`])
//! - Continuous streaming non-coherent differential-MSK chip correlator (`16 MS/s -> 4 MS/s`,
//!   `2` samples/chip, `< 1.5 KiB` RAM for full `127 B` PSDUs), tolerant of arbitrary carrier
//!   phase and `±100 kHz` CFO ([`ZigbeeModem`])
//! - Standard IEEE 802.15.4 CRC-16-CCITT Kermit FCS (`0x8408`) + MAC Data/ACK/Beacon codec
//! - Borrow-safe [`ZigbeeEndpoint`] compatible with [`sdr_core::RadioMux`]
#![no_std]
#[cfg(test)]
extern crate std;

pub mod endpoint;
pub mod mac;
pub mod phy;

pub use endpoint::{ZigbeeEndpoint, ZigbeeEndpointConfig, ZigbeeEndpointError};
pub use mac::{
    BROADCAST_ADDR, BROADCAST_PAN, FrameType, MAX_MAC_PAYLOAD, MAX_PSDU, MacFrame, MacHeader,
    build_ack_frame, build_data_frame, crc16_ieee802154, decode_mac_frame,
};
pub use phy::{
    CH_MAX, CH_MIN, SFD_BYTE, ZigbeeModem, ZigbeeProfile, ZigbeeRxState, ZigbeeTxStream,
    channel_khz,
};
