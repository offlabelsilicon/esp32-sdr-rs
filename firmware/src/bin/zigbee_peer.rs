//! `ESP32-S3` IEEE 802.15.4 / Zigbee (`250 kbps` O-QPSK DSSS) sniffer and Imm-ACK peer.
//!
//! Listens on IEEE 802.15.4 channel 25 (`2,475 MHz`). When built with `--features tx`,
//! automatically transmits 802.15.4 Immediate ACKs (Imm-ACK) for frames addressed to
//! this node's PAN/short address; without `tx`, operates as a passive sniffer.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use sdr_core::{PacketEndpoint, RxMeta};
use sdr_zigbee::{ZigbeeEndpoint, ZigbeeEndpointConfig};
use static_cell::ConstStaticCell;

const PAN_ID: u16 = 0x1A2B;
const LOCAL_ADDR: u16 = 0x0002;

static ZB_EP: ConstStaticCell<ZigbeeEndpoint> = ConstStaticCell::new(ZigbeeEndpoint::new(
    ZigbeeEndpointConfig::default_ch26(PAN_ID, LOCAL_ADDR),
));

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("zigbee-peer", 2_475_000, Some(35)));

    let mut cfg = ZigbeeEndpointConfig::default_ch26(PAN_ID, LOCAL_ADDR);
    cfg.channel = 25; // 2475 MHz (clear ISM channel above Wi-Fi ch 11)
    cfg.rx_gain_pct = Some(35);
    cfg.tx_amp = 144;
    cfg.auto_ack = cfg!(feature = "tx");

    let ep = ZB_EP.take();
    let _ = ep.configure(&mut ctx.radio, cfg);
    let _ = writeln!(
        ctx.uart,
        "[zigbee-peer] IEEE 802.15.4 250kbps O-QPSK DSSS ch25/2475MHz PAN=0x{PAN_ID:04x} addr=0x{LOCAL_ADDR:04x} imm_ack={}",
        cfg.auto_ack
    );

    let mut rx_ok: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        let mut got_pay = [0u8; 128];
        let mut got_len = 0usize;
        let mut got_src = 0u16;
        let mut got_meta = RxMeta::default();

        let n = ep.poll_rx(&mut ctx.radio, 200_000, |src, pay, meta| {
            got_src = src;
            got_len = pay.len().min(got_pay.len());
            got_pay[..got_len].copy_from_slice(&pay[..got_len]);
            got_meta = meta;
            false
        });
        if n > 0 {
            rx_ok = rx_ok.wrapping_add(1);
            let txt = core::str::from_utf8(&got_pay[..got_len]).unwrap_or("<bin>");
            let _ = writeln!(
                ctx.uart,
                "[zigbee-peer] RX #{rx_ok} src=0x{got_src:04x} len={got_len} snr={}dB cfo={:+}kHz pay={txt:?}",
                got_meta.snr_db_q4 >> 4,
                got_meta.cfo_khz
            );
        }
        if last_stat.elapsed() >= Duration::from_secs(5) {
            let st = ep.endpoint_stats();
            let (locks, sfds, ovr, _, _) = ep.rx_diag();
            let _ = writeln!(
                ctx.uart,
                "[zigbee-peer] 5s: rx_ok={} locks={locks} sfds={sfds} ovr={ovr} last_snr={}dB last_cfo={:+}kHz",
                st.rx_ok,
                st.last_meta.snr_db_q4 >> 4,
                st.last_meta.cfo_khz
            );
            last_stat = Instant::now();
        }
    }
}
