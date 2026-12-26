//! `ESP32-S3` pure-Rust Bluetooth Low Energy (`LE 1M` / `LE 2M`) advertising sniffer.
//!
//! Scans BLE advertising channels 37, 38, and 39 (`2,402 / 2,426 / 2,480 MHz`) with
//! full CRC-24 validation and AD-structure parsing. When built with `--features tx`,
//! also broadcasts a software-modulated non-connectable BLE beacon every 500 ms.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use sdr_ble::{AdvPduType, BleEndpoint, BleEndpointConfig, CH_ADV_37, CH_ADV_38, CH_ADV_39};
#[cfg(feature = "tx")]
use sdr_ble::{BleModem, BleProfile, ble_channel_khz, build_adv_nonconn_pdu};
use sdr_core::PacketEndpoint;
#[cfg(feature = "tx")]
use sdr_core::TxModem;
use static_cell::ConstStaticCell;

const ADV_CHS: [u8; 3] = [CH_ADV_37, CH_ADV_38, CH_ADV_39];
#[cfg(feature = "tx")]
const BEACON_MAC: [u8; 6] = [0xC0, 0xFF, 0xEE, 0x53, 0x13, 0x37];

static BLE_EP: ConstStaticCell<BleEndpoint<12_288, 6_144>> =
    ConstStaticCell::new(BleEndpoint::new(BleEndpointConfig::default_adv37()));

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "ble-sniffer",
        2_402_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    let ep = BLE_EP.take();

    let _ = writeln!(
        ctx.uart,
        "[ble-sdr] LE 1M/2M sniffer active (ch 37/38/39) beacon_tx={}",
        cfg!(feature = "tx")
    );

    let mut ch_idx = 0usize;
    let mut rx_total: u32 = 0;
    let mut tx_total: u32 = 0;
    #[cfg(feature = "tx")]
    let mut last_tx = Instant::now();
    let mut last_stat = Instant::now();

    loop {
        let ch = ADV_CHS[ch_idx];
        ch_idx = (ch_idx + 1) % ADV_CHS.len();

        let mut cfg = BleEndpointConfig::default_adv37();
        cfg.channel = ch;
        let _ = ep.configure(&mut ctx.radio, cfg);

        // Seed BurstExtractor noise floor over 32 chunks (~512 us).
        let mut warm_chunks = 0u32;
        ctx.radio.stream_gapless(256, |raw, _| {
            ep.rx_state_mut().extractor.push_chunk(
                raw,
                sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM,
                |_| {},
            );
            warm_chunks += 1;
            warm_chunks < 32
        });

        ep.poll_packets(&mut ctx.radio, 120_000, |pkt, meta| {
            rx_total = rx_total.wrapping_add(1);
            let mac = pkt.adv_mac().unwrap_or([0; 6]);
            let ptype = pkt.adv_type().map_or("DATA", AdvPduType::name);
            let name = pkt.local_name().unwrap_or("");
            let cid = pkt.manufacturer_id();
            let _ = writeln!(
                ctx.uart,
                "[ble] #{rx_total} ch{ch} {ptype} mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} len={} snr={}dB cfo={:+}kHz cid={cid:04x?} name={name:?}",
                mac[0],
                mac[1],
                mac[2],
                mac[3],
                mac[4],
                mac[5],
                pkt.payload_len,
                meta.snr_db_q4 >> 4,
                meta.cfo_khz
            );
            true
        });

        #[cfg(feature = "tx")]
        if last_tx.elapsed() >= Duration::from_millis(500) {
            let mut pdu = [0u8; 64];
            let tag = tx_total.to_le_bytes();
            let n = build_adv_nonconn_pdu(BEACON_MAC, "ESP32-SDR-RS", &tag, &mut pdu);
            let modem: BleModem<6_144> = BleModem;
            for &tx_ch in &ADV_CHS {
                let _ = ctx.radio.fast_tune_khz(ble_channel_khz(tx_ch));
                let mut stream = modem.begin_tx(BleProfile::advertising(tx_ch), &pdu[..n], 160);
                let _ = ctx.radio.transmit_stream(None, &mut stream);
            }
            tx_total = tx_total.wrapping_add(1);
            last_tx = Instant::now();
        }
        #[cfg(not(feature = "tx"))]
        let _ = &mut tx_total;

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let _ = writeln!(
                ctx.uart,
                "[ble-sdr] 5s: rx_crc24_ok={rx_total} beacons_tx={tx_total}"
            );
            last_stat = Instant::now();
        }
    }
}
