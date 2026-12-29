//! `sdr-ble` — `#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap, zero-float
//! Bluetooth Low Energy (`LE 1M` & `LE 2M`) GFSK PHY, Advertising PDU codec,
//! and borrow-safe [`sdr_core::PacketEndpoint`].
//!
//! Interoperates directly with standard 2.4 GHz BLE devices (smartphones, `AirTags`,
//! wearables, beacons) across all 40 BLE channels (`ch 0..=39`, `2402..=2480 MHz`):
//! - Exact Bluetooth Core Spec Vol 6 Part B 7-bit LFSR whitening (`x^7 + x^4 + 1`)
//! - Exact 24-bit BLE CRC (`0x00065B`, init `0x555555` for advertising channels)
//! - Division-free quadrature FM demodulator (`16 MS/s -> 4 MS/s` for LE 1M, `8 MS/s` for LE 2M)
//! - Exact `40.0 MS/s` GFSK streaming DAC TX ([`BleTxStream`])
//! - Zero-heap Advertising PDU parser & builder (MAC, PDU type, AD local name & Company ID)
#![no_std]
#[cfg(test)]
extern crate std;

pub mod csa;
pub mod endpoint;
pub mod pdu;
pub mod phy;

pub use csa::{FULL_CHMAP_37, count_chmap_bits, csa1_remap, csa2_channel};
pub use endpoint::{BleEndpoint, BleEndpointConfig, BleEndpointError};
pub use pdu::{
    ADV_ACCESS_ADDR, ADV_CRC_INIT, AdvPduType, BlePacket, MAX_BLE_PDU_PAYLOAD, ble_crc24,
    ble_whiten_inplace, build_adv_nonconn_pdu, build_adv_pdu, decode_ble_pdu,
};
pub use phy::{
    BleModem, BlePhyMode, BleProfile, BleScratch, BleTxStream, CH_ADV_37, CH_ADV_38, CH_ADV_39,
    DEFAULT_BLE_BURST_WORDS, ble_channel_khz,
};
