//! Bare-metal ESP32-S3 radio HAL with `~1 us` RX<->TX turnaround and
//! crystal-locked `16 MHz` SYSTIMER / `240 MHz` CCOUNT triggers.
//!
//! Register findings build on open ESP32 SDR research from `newmodem` (MIT/Apache-2.0),
//! `esp-sdr` (GPL-3.0), `esp-dect` (GPL-3.0), `eSpDR` (0BSD), `esp32-sdr-trx` (0BSD),
//! and `NoModem` (GPL-3.0).

mod regs;
mod rf_ctrl;
mod rf_pll;
/// Bare-metal ESP32-S3 RivieraWaves RW-BLE (`0x6003_1000`) link-layer driver
/// (register sequences reverse-engineered from `libbtdm_app.a` and MIT-licensed `esp-open-radio`).
#[cfg(feature = "tx")]
pub mod rw_ble;
mod rx_dma;
#[cfg(feature = "tx")]
mod tx_dma;
/// IRAM-resident hardware-interrupt-backed `UART0` RX ring buffer.
pub mod uart_rx;
/// Bare-metal ESP32-S3 Full-Speed (`12 Mbps`) USB-OTG CDC-NCM 1.0 network interface driver.
#[cfg(feature = "bridge-usb-ncm")]
pub mod usb_ncm;
/// Bare-metal ESP32-S3 Full-Speed (`12 Mbps`) USB-OTG CDC-ACM serial driver.
#[cfg(feature = "bridge-usb-otg")]
pub mod usb_otg;
/// Bare-metal ESP32-S3 hardware Wi-Fi MAC (`0x6003_3000`) 802.11g/n driver
/// (reverse-engineered from ESP32-S3 `libpp.a` register analysis).
#[cfg(feature = "tx")]
pub mod wifi_mac;

/// Minimal 1 MHz time-driver hook required by `embassy-usb-synopsys-otg`'s endpoint abort
/// timeout helper (backed by ESP32-S3's 16 MHz crystal `SYSTIMER`, zero async runtime).
#[cfg(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm"))]
#[unsafe(no_mangle)]
extern "Rust" fn _embassy_time_now() -> u64 {
    esp_hal::time::Instant::now()
        .duration_since_epoch()
        .as_micros()
}

#[cfg(feature = "tx")]
pub use rf_ctrl::TxIqCal;
pub use rf_ctrl::{RX_GAIN_INDEX_MAX, RfDiag};

use esp_hal::time::{Duration, Instant};
use esp_phy::PhyInitGuard;
use sdr_core::{Radio, RadioCaps, Sample, SampleTime, StreamingRadio};

pub use regs::{BANK0, clock_16m, now_ccount};
#[cfg(feature = "tx")]
use regs::{
    BANK1, BANK1_BIT, MEMORY_USE, RUN, TX_CONTROL, poke, poll_done_now_iram, trigger_tx_at,
};
use regs::{
    DUMP_MAX, I2C_BB_FILTER, IQ_CORR_REG, analog_read, peek, phy_wifi_enable_set, power_on,
};

/// Errors returned by the ESP32-S3 bare-metal radio HAL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadioError {
    /// Requested frequency is outside the `SoC` RF PLL range (`1841..=2790 MHz`).
    OutOfRange,
    /// Dump/DAC engine did not assert `DONE` within timeout (or RF PLL failed to lock).
    CaptureTimeout,
    /// Transmit requested on an RX-only build (rebuild with `--features tx`).
    TxDisabled,
}

/// Bare-metal `ESP32-S3` radio driver.
pub struct SocRadio {
    _phy: PhyInitGuard<'static>,
    pub(crate) freq_khz: u32,
    pub(crate) held_gain: u32,
    pub(crate) rx_wideband: bool,
    pub(crate) rx_filter_saved: [[u8; 2]; 2],
    pub(crate) rx_iq_saved: u32,
    pub(crate) agc_saved: Option<[u32; 4]>,
    #[cfg(feature = "tx")]
    pub(crate) tx_iq_saved: u32,
    pub(crate) tx_filt_saved: Option<(u8, u8)>,
    pub(crate) pll_cache: rf_pll::PllHopCache,
}

impl Default for SocRadio {
    fn default() -> Self {
        Self::new()
    }
}

impl SocRadio {
    /// Verifies `.bss` bounds against [`BANK0`], brings up the radio power domain and
    /// `esp-phy`, and tunes to `2424 MHz`.
    ///
    /// # Panics
    /// Panics if static `.bss` overlaps hardware IQ DMA [`BANK0`] (`0x3FCB_0000`).
    #[must_use]
    pub fn new() -> Self {
        let (bss_end, dma_base) = crate::hal::bss_dma_bounds();
        assert!(
            bss_end <= dma_base,
            "static .bss overlaps ESP32-S3 hardware IQ DMA BANK0"
        );

        power_on();
        let phy = esp_phy::enable_phy();
        // SAFETY: `esp-phy` is initialized and single-threaded at boot.
        unsafe { phy_wifi_enable_set(1) };

        let rx_filter_saved = [
            [analog_read(I2C_BB_FILTER, 4), analog_read(I2C_BB_FILTER, 5)],
            [analog_read(I2C_BB_FILTER, 6), analog_read(I2C_BB_FILTER, 7)],
        ];
        let iq_saved = peek(IQ_CORR_REG);
        let mut radio = Self {
            _phy: phy,
            freq_khz: 0,
            held_gain: 0,
            rx_wideband: false,
            rx_filter_saved,
            rx_iq_saved: iq_saved,
            agc_saved: None,
            #[cfg(feature = "tx")]
            tx_iq_saved: iq_saved,
            tx_filt_saved: None,
            pll_cache: rf_pll::PllHopCache::new(),
        };
        let _ = radio.tune_khz(2_424_000);
        radio
    }
}

impl Radio for SocRadio {
    type Error = RadioError;

    fn caps(&self) -> RadioCaps {
        RadioCaps {
            target: "esp32s3",
            has_tx: cfg!(feature = "tx"),
            freq_min_khz: 1_842_000,
            freq_max_khz: 2_790_000,
            rx_rate_hz: 16_000_000,
            tx_rate_hz: if cfg!(feature = "tx") { 40_000_000 } else { 0 },
            max_burst_samples: DUMP_MAX,
        }
    }

    fn now(&self) -> SampleTime {
        SampleTime(clock_16m())
    }

    fn tune_khz(&mut self, freq_khz: u32) -> Result<(), Self::Error> {
        self.tune_rom_khz(freq_khz)
    }

    fn set_rx_gain_pct(&mut self, pct: Option<u8>) -> Result<(), Self::Error> {
        match pct {
            None => self.release_manual_rx_gain(),
            Some(p) => {
                // Silicon-verified ESP32-S3 gain index: 0 = min gain, 82 = max gain (~1 dB/step),
                // matching classic ESP32 polarity (`0%` = minimum, `100%` = maximum).
                let idx = ((u32::from(p.min(100)) * u32::from(RX_GAIN_INDEX_MAX) + 50) / 100) as u8;
                self.set_rx_gain_index(idx)?;
            }
        }
        Ok(())
    }

    fn receive(
        &mut self,
        at: Option<SampleTime>,
        burst: &mut [Sample],
    ) -> Result<SampleTime, Self::Error> {
        let target = at.map_or(0, |t| t.0);
        let (started, raw) = self.capture_raw_at(target, burst.len())?;
        for (dst, &w) in burst.iter_mut().zip(raw.iter()) {
            *dst = Sample::from_esp_iq10(w);
        }
        Ok(SampleTime(started))
    }

    fn transmit(&mut self, at: Option<SampleTime>, burst: &[Sample]) -> Result<(), Self::Error> {
        #[cfg(not(feature = "tx"))]
        {
            let _ = (at, burst);
            Err(RadioError::TxDisabled)
        }
        #[cfg(feature = "tx")]
        {
            if !(1_841_000..=2_790_000).contains(&self.freq_khz) {
                return Err(RadioError::OutOfRange);
            }
            let n = burst.len().min(DUMP_MAX);
            if n == 0 {
                return Ok(());
            }
            let before = peek(MEMORY_USE);
            poke(TX_CONTROL, 0);
            poke(MEMORY_USE, before & !0xF);
            // SAFETY: Bank 1 is exclusively owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
            let dst = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, n) };
            for (slot, &s) in dst.iter_mut().zip(burst.iter()) {
                *slot = s.to_esp_dac_iq10();
            }

            self.hold_transmitter(true);
            poke(MEMORY_USE, (before & !0xF) | BANK1_BIT);
            let target = at.map_or(0, |t| t.0);
            let _started = trigger_tx_at(target, RUN | (n as u32));
            let c0 = now_ccount();
            let min_cycles = (n as u32).saturating_mul(6);
            while now_ccount().wrapping_sub(c0) < min_cycles {}
            let done = poll_done_now_iram(TX_CONTROL, 2_000_000);
            poke(TX_CONTROL, 0);
            poke(MEMORY_USE, before);
            self.hold_transmitter(false);

            if !done {
                return Err(RadioError::CaptureTimeout);
            }
            Ok(())
        }
    }
}

impl StreamingRadio for SocRadio {
    fn stream_rx_iq10(
        &mut self,
        chunk_words: usize,
        budget_us: u32,
        mut on_chunk: impl FnMut(&[u32], bool) -> bool,
    ) {
        let start = Instant::now();
        let limit = Duration::from_micros(u64::from(budget_us));
        let mut chunks: u32 = 0;
        self.stream_gapless(chunk_words, |raw, ovr| {
            chunks = chunks.wrapping_add(1);
            let keep = on_chunk(raw, ovr);
            keep && (!chunks.is_multiple_of(8) || start.elapsed() < limit)
        });
    }

    fn transmit_tx_stream(
        &mut self,
        at: Option<SampleTime>,
        stream: &mut impl sdr_core::TxStream,
    ) -> Result<usize, Self::Error> {
        #[cfg(feature = "tx")]
        {
            self.transmit_stream(at, stream)
        }
        #[cfg(not(feature = "tx"))]
        {
            let _ = (at, stream);
            Err(RadioError::TxDisabled)
        }
    }
}

/// Paints a static `esp_hal::system::Stack<N>` with `0xA5` canary bytes before launching
/// Core 1 so [`stack_high_water_bytes`] can report the exact peak runtime stack depth.
pub fn paint_stack_canary<const N: usize>(stack: &mut esp_hal::system::Stack<N>) -> usize {
    let base = core::ptr::from_mut(stack).cast::<u8>();
    // SAFETY: `stack` is exclusively owned `&mut` and has `size_of::<Stack<N>>() >= N` bytes.
    unsafe {
        core::ptr::write_bytes(
            base,
            0xA5,
            core::mem::size_of::<esp_hal::system::Stack<N>>(),
        );
    }
    base as usize
}

/// Scans upward from `stack_base` (skipping the bottom `256 B` metadata region where
/// `esp_hal::system::CpuControl::start_app_core` places `APP_CORE_STACK_GUARD` at `+60`
/// and the boxed `APP_CORE_CLOSURE` capture at `+64`) and returns the peak Core 1
/// downward-growing stack usage in bytes (`size_bytes - first_modified_offset`).
#[must_use]
pub fn stack_high_water_bytes(stack_base: usize, size_bytes: usize) -> usize {
    const META_SKIP: usize = 256;
    let base = stack_base as *const u8;
    let mut untouched = META_SKIP.min(size_bytes);
    while untouched < size_bytes {
        // SAFETY: `stack_base..stack_base+size_bytes` is the static Core 1 stack backing buffer.
        if unsafe { core::ptr::read_volatile(base.add(untouched)) } != 0xA5 {
            break;
        }
        untouched += 1;
    }
    size_bytes.saturating_sub(untouched)
}
