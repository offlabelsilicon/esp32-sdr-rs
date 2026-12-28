//! Shared bare-metal boot helpers and clearly labeled example key material.
//!
//! Keeps UART0 initialization, `SocRadio` bring-up, HW AES initialization,
//! `.bss` vs hardware IQ DMA bank validation, and the `--features tx` regulatory
//! banner in one place so every binary in `src/bin/` stays focused on its RF app.

use core::fmt::Write;

use esp_hal::clock::CpuClock;
use esp_hal::peripherals::Peripherals;
use esp_hal::uart::{Config as UartConfig, Uart};
use sdr_core::Radio;
use sdr_link::LinkKey;

use crate::hal::SocRadio;

/// Built-in, **publicly known** AES-128-CCM key used ONLY by out-of-the-box bench
/// examples (`link_node`, `link_peer`, `ofdm_turbo_*`, `css_deep_*`, `multich_*`, `bridge`).
///
/// **Do not use this key for any security-sensitive deployment.** Replace it with
/// a randomly generated pre-shared key provisioned out-of-band before fielding a link.
pub const INSECURE_EXAMPLE_AES128_KEY: LinkKey = LinkKey::new([
    0x42, 0x13, 0x37, 0xA5, 0x5A, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD,
]);

/// Boot-time configuration passed to [`init_app`].
#[derive(Clone, Copy, Debug)]
pub struct BootConfig {
    /// Human-readable application name printed on boot.
    pub app_name: &'static str,
    /// Initial Local Oscillator frequency in kHz.
    pub freq_khz: u32,
    /// Initial RX gain percentage (`None` = hardware AGC).
    pub rx_gain_pct: Option<u8>,
    /// UART0 baud rate (`115_200` for telemetry logs, `921_600` for `bridge`).
    pub uart_baud: u32,
    /// Whether to wire UART0 RX in addition to TX (needed by `bridge`).
    pub enable_uart_rx: bool,
}

impl BootConfig {
    /// Standard telemetry-only boot configuration (`115,200` baud TX-only UART0).
    #[must_use]
    pub const fn telemetry(app_name: &'static str, freq_khz: u32, rx_gain_pct: Option<u8>) -> Self {
        Self {
            app_name,
            freq_khz,
            rx_gain_pct,
            uart_baud: 115_200,
            enable_uart_rx: false,
        }
    }
}

/// Hardware handles returned by [`init_app`].
pub struct BootContext {
    /// Initialized and tuned bare-metal radio driver.
    pub radio: SocRadio,
    /// Configured blocking UART0 handle for logging or binary bridge I/O.
    pub uart: Uart<'static, esp_hal::Blocking>,
    /// Dual-core CPU control peripheral for apps that offload DSP to Core 1.
    pub cpu_ctrl: esp_hal::peripherals::CPU_CTRL<'static>,
    /// USB-Serial-JTAG peripheral (used by `bridge` / `link_modem` with `bridge-usb-jtag`).
    #[cfg(feature = "esp32s3")]
    pub usb_device: esp_hal::peripherals::USB_DEVICE<'static>,
    /// Full-Speed USB-OTG peripheral (used by `link_modem` with `bridge-usb-otg`).
    #[cfg(feature = "esp32s3")]
    pub usb_fs: esp_hal::peripherals::USB_FS<'static>,
    /// Native USB D+ pin (`GPIO20`) on ESP32-S3.
    #[cfg(feature = "esp32s3")]
    pub gpio20: esp_hal::peripherals::GPIO20<'static>,
    /// Native USB D- pin (`GPIO19`) on ESP32-S3.
    #[cfg(feature = "esp32s3")]
    pub gpio19: esp_hal::peripherals::GPIO19<'static>,
}

/// Initializes CPU clocks, UART0, optional ESP32-S3 HW AES-128, validates that
/// static `.bss` sits strictly below the hardware IQ DMA bank, and brings up [`SocRadio`].
///
/// # Panics
/// Panics if `UART0` initialization fails or if static `.bss` overlaps the hardware IQ DMA bank.
#[must_use]
pub fn init_app(cfg: BootConfig) -> BootContext {
    let peripherals: Peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    let uart_base = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(cfg.uart_baud),
    )
    .expect("UART0 init");

    #[cfg(feature = "esp32")]
    let mut uart = if cfg.enable_uart_rx {
        uart_base
            .with_tx(peripherals.GPIO1)
            .with_rx(peripherals.GPIO3)
    } else {
        uart_base.with_tx(peripherals.GPIO1)
    };
    #[cfg(feature = "esp32s3")]
    let mut uart = if cfg.enable_uart_rx {
        uart_base
            .with_tx(peripherals.GPIO43)
            .with_rx(peripherals.GPIO44)
    } else {
        uart_base.with_tx(peripherals.GPIO43)
    };

    let _ = writeln!(uart, "\r\n[esp32-sdr-rs] booting app={}...", cfg.app_name);

    let (bss_end, dma_base) = crate::hal::bss_dma_bounds();
    if bss_end > dma_base {
        let _ = writeln!(
            uart,
            "[FATAL] .bss end 0x{bss_end:08x} overlaps hardware IQ DMA bank at 0x{dma_base:08x}; reduce static buffer sizes."
        );
        panic!(".bss overlaps hardware IQ DMA bank");
    }
    let _ = writeln!(
        uart,
        "[esp32-sdr-rs] sram_bss_end=0x{bss_end:08x} dma_base=0x{dma_base:08x} headroom={}B",
        dma_base - bss_end
    );

    #[cfg(feature = "esp32s3")]
    crate::hal::pie::init_hw_aes(peripherals.AES);

    let mut radio = SocRadio::new();
    let caps = radio.caps();
    let _ = writeln!(
        uart,
        "[esp32-sdr-rs] target={} rx={}Hz tx={}Hz tx_en={}",
        caps.target, caps.rx_rate_hz, caps.tx_rate_hz, caps.has_tx
    );

    #[cfg(feature = "tx")]
    let _ = writeln!(
        uart,
        "[WARN] RF TX enabled (--features tx): operator is responsible for complying with local RF regulations, band plans, and power limits."
    );

    let _ = radio.tune_khz(cfg.freq_khz);
    let _ = radio.set_rx_gain_pct(cfg.rx_gain_pct);
    let _ = writeln!(
        uart,
        "[esp32-sdr-rs] tuned {} kHz (gain={:?})",
        cfg.freq_khz, cfg.rx_gain_pct
    );

    BootContext {
        radio,
        uart,
        cpu_ctrl: peripherals.CPU_CTRL,
        #[cfg(feature = "esp32s3")]
        usb_device: peripherals.USB_DEVICE,
        #[cfg(feature = "esp32s3")]
        usb_fs: peripherals.USB_FS,
        #[cfg(feature = "esp32s3")]
        gpio20: peripherals.GPIO20,
        #[cfg(feature = "esp32s3")]
        gpio19: peripherals.GPIO19,
    }
}

/// Prints a one-line reminder that the running example uses [`INSECURE_EXAMPLE_AES128_KEY`].
pub fn warn_example_key(uart: &mut Uart<'_, esp_hal::Blocking>) {
    let _ = writeln!(
        uart,
        "[WARN] using built-in INSECURE_EXAMPLE_AES128_KEY; replace with a unique pre-shared key before real use."
    );
}
