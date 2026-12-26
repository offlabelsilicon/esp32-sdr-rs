//! `ESP32-S3` `CC2510` `TURBO-1M` (`40 MS/s` DAC) continuous beacon transmitter.
//!
//! Transmits numbered 15-byte `CC2510` `TURBO-1M` packets on channel 75 (`2,475 MHz`)
//! using zero-copy in-place Bank 1 DAC modulation for pairing with `cc2510_rx`.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_cc2510::{
    Cc2510Profile, DEFAULT_SYNC16, MAX_AIR_BYTES, build_air_bytes, modulate_40msps_dac_iq10_with,
};

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "cc2510-tx",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    ctx.radio.set_tx_wideband(true);
    let mut air = [0u8; MAX_AIR_BYTES];

    let _ = writeln!(
        ctx.uart,
        "[cc2510-tx] 40 MS/s wideband DAC TX active (CC2510 TURBO-1M ch 75 / 2475 MHz)"
    );

    let mut seq: u32 = 0;
    let mut sent: u32 = 0;
    let mut errs: u32 = 0;
    let mut last_n_tx: usize = 0;
    let mut last_stat = Instant::now();

    loop {
        let mut pay = *b"SDR-CC2510!0000";
        pay[11..15].copy_from_slice(&seq.to_le_bytes());
        let n_air = build_air_bytes(DEFAULT_SYNC16, 0x42, 0x1337, &pay, &mut air);
        let res = ctx.radio.transmit_dac_in_place(None, |bank| {
            let n = modulate_40msps_dac_iq10_with(
                Esp32S3Pie,
                Cc2510Profile::Turbo1m,
                &air[..n_air],
                192,
                bank,
            );
            last_n_tx = n;
            n
        });
        if res.is_ok() {
            sent = sent.wrapping_add(1);
        } else {
            errs = errs.wrapping_add(1);
        }
        seq = seq.wrapping_add(1);

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let _ = writeln!(
                ctx.uart,
                "[cc2510-tx] 5s: sent={sent} ({}/s) errs={errs} seq={seq} samples={last_n_tx}",
                sent / 5
            );
            sent = 0;
            errs = 0;
            last_stat = Instant::now();
        }
    }
}
