//! Bare-metal `esp32-sdr-rs` hardware support library (`#![no_std]`, zero heap).
//!
//! Splits `SoC` hardware bring-up and radio drivers ([`hal`], [`boot`]) cleanly from
//! the individual protocol example binaries under `src/bin/`.
//!
//! ## Feature Flags
//! - `esp32`: classic `ESP32-D0WD` RX-only HAL.
//! - `esp32s3`: `ESP32-S3` dual-bank RX/TX HAL + 128-bit PIE SIMD + HW AES-128.
//! - `tx`: explicit compile-time opt-in for RF transmission (off by default).
//! - `bridge-usb-jtag`: optional native USB-Serial-JTAG transport for `bin/bridge.rs`.

#![no_std]

#[cfg(all(feature = "esp32", feature = "esp32s3"))]
compile_error!("select exactly one SoC feature: `esp32` or `esp32s3`");

#[cfg(not(any(feature = "esp32", feature = "esp32s3")))]
compile_error!("select a SoC feature: `--features esp32` or `--features esp32s3`");

use core::fmt::{self, Write};
use core::panic::PanicInfo;

pub mod boot;
pub mod hal;

esp_bootloader_esp_idf::esp_app_desc!();

struct EmergencyUart;
impl Write for EmergencyUart {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        hal::uart_emergency_write_str(s);
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    let mut u = EmergencyUart;
    let _ = writeln!(u, "\r\n[PANIC] {info}");
    loop {}
}
