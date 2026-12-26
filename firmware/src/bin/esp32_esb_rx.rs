//! Classic `ESP32-D0WD` 2.4 GHz Enhanced `ShockBurst` (nRF24 / MX3 Air Mouse) RX example.
//!
//! Captures `16 MS/s` bursts on channel 24 (`2,424 MHz`) using the single 64 KiB MAC dump
//! aperture and decodes MX3 HID reports to UART0 at `115,200` baud.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use sdr_esb::mx3::Mx3Report;
use sdr_esb::{EsbScratch, demod_iq10_16msps};
use static_cell::ConstStaticCell;

const CAP_SAMPLES: usize = 16_380; // 1.024 ms full classic-ESP32 dump aperture @ 16 MS/s
static ESB_SCRATCH: ConstStaticCell<EsbScratch> = ConstStaticCell::new(EsbScratch::new());

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("esp32-esb-rx", 2_424_000, Some(35)));
    let scratch = ESB_SCRATCH.take();

    let mut snaps: u32 = 0;
    let mut ok_pkts: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        if let Ok(raw) = ctx.radio.capture_raw(CAP_SAMPLES) {
            snaps = snaps.wrapping_add(1);
            demod_iq10_16msps(raw, Mx3Report::DEFAULT_ADDR, 1, scratch, |pkt| {
                ok_pkts = ok_pkts.wrapping_add(1);
                if let Some(rep) = Mx3Report::parse(pkt.payload_bytes())
                    && !rep.is_idle()
                {
                    let _ = writeln!(
                        ctx.uart,
                        "MX3 seq={:3} btn={:x} pwr={} cons={:04x} mod={:02x} key={:02x} gyro=({:+3},{:+3}) cfo={:+4}kHz crc={:04x}",
                        rep.seq,
                        rep.mouse_btn,
                        u8::from(rep.sys_power),
                        rep.consumer,
                        rep.kbd_mod,
                        rep.kbd_key,
                        rep.dx,
                        rep.dy,
                        pkt.cfo_khz,
                        pkt.crc
                    );
                }
            });
        }
        if last_stat.elapsed() >= Duration::from_secs(5) {
            let duty_pct = (u64::from(snaps) * 1_024) / 50_000;
            let _ = writeln!(
                ctx.uart,
                "[stat] 5s: snaps={snaps} (~{duty_pct}% RX duty) ok_pkts={ok_pkts}"
            );
            snaps = 0;
            ok_pkts = 0;
            last_stat = Instant::now();
        }
    }
}
