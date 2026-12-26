//! Bare-metal classic ESP32 (`ESP32-D0WD`, no PSRAM) RX-only radio HAL.
//!
//! Uses the single 64 KiB MAC dump aperture (`0x3FFE_8000`, `16,384` words) at
//! `16 MS/s` with `esp-phy` bring-up and zero `FreeRTOS`/ESP-IDF overhead.
//!
//! Classic ESP32 transmit is intentionally unimplemented here (`RadioCaps::has_tx`
//! is `false` and [`Radio::transmit`] returns [`RadioError::TxDisabled`]); use the
//! `ESP32-S3` HAL for full RX/TX SDR operation.

use core::ptr::{read_volatile, write_volatile};

use esp_hal::delay::Delay;
use esp_hal::time::Instant;
use esp_phy::PhyInitGuard;
use sdr_core::{Radio, RadioCaps, Sample, SampleTime};

/// Start of the classic ESP32 64 KiB MAC dump SRAM aperture.
/// Static `.bss` must finish strictly at or below this address.
pub const DUMP_BASE: usize = 0x3FFE_8000;
const DUMP_MAX: usize = 16_380;

const DUMP_CTRL: usize = 0x6003_3D90;
const DUMP_BYTES: usize = 0x6003_3DC4;
const RX_GAIN_REG: usize = 0x3FF5_C02C;
const ADC_CTRL_REG: usize = 0x3FF4_60A0;
const DPORT_IRAM_DRAM_AHB_SEL: usize = 0x3FF0_00A8;
const DPORT_WIFI_CLK_EN: usize = 0x3FF0_00CC;
const DPORT_WIFI_RST_EN: usize = 0x3FF0_00D0;
const RTC_CNTL_DIG_PWC: usize = 0x3FF4_8084;
const RTC_CNTL_DIG_ISO: usize = 0x3FF4_8088;

const WIFI_CLK_MAC_BB_EN: u32 = 0x0078_07CF;
const WIFI_RST_MAC_BB: u32 = 0x0000_0007;
const ADC_ON_FORCE: u32 = (1 << 9) | (1 << 8);
const MAC_DUMP_MODE_MASK: u32 = 0x3 << 5;
const MAC_DUMP_MODE_MAC: u32 = 0x3 << 5;

const RX_LO_BLOCK: u32 = 0x65;
const RX_LO_HOST: u32 = 4;
const RX_LO_REG: u32 = 0;
const RX_LO_MASK: u32 = 0x10;

/// Power-domain settle after clearing `FORCE_OFF` before enabling MAC/BB clocks.
const RADIO_POWER_SETTLE_US: u32 = 10;
/// RFPLL settle after changing the `RX_LO` alternate-band divider (`block 0x65:0[4]`).
const ALT_LO_SETTLE_US: u32 = 3_000;
/// RFPLL settle after standard same-band `rom_set_rf_freq_offset` retune.
const STD_LO_SETTLE_US: u32 = 1_500;

unsafe extern "C" {
    fn set_chanfreq(mhz: u32, mode: u32);
    fn rom_set_rf_freq_offset(xsel: u32, mhz: u32, offset_1024: i32);
    fn rom_pbus_workmode();
    fn rom_pbus_xpd_rx_on(on: i32);
    fn rom_pbus_xpd_tx_off();
    fn rom_set_rxclk_en(en: i32);
    fn rom_stop_tx_tone(en: i32);
    fn phy_wifi_enable_set(en: u32);
    fn ram_chip_i2c_readReg(block: u32, host_id: u32, reg: u32) -> u32;
    fn ram_chip_i2c_writeReg(block: u32, host_id: u32, reg: u32, val: u32);
}

#[inline]
fn peek(addr: usize) -> u32 {
    // SAFETY: Callers pass valid 32-bit-aligned classic ESP32 MMIO register addresses.
    unsafe { read_volatile(addr as *const u32) }
}

#[inline]
fn poke(addr: usize, val: u32) {
    // SAFETY: Callers pass valid 32-bit-aligned classic ESP32 MMIO register addresses.
    unsafe { write_volatile(addr as *mut u32, val) }
}

/// IRAM-resident `16 MS/s` dump trigger and poll loop (zero SPI flash cache jitter).
///
/// Restores `DPORT_IRAM_DRAM_AHB_SEL` immediately after `DONE` so CPU reads of
/// `0x3FFE_8000` run at full DRAM speed instead of throttled MAC-dump AHB wait states.
#[esp_hal::ram]
fn trigger_dump_16m_iram(n: u32) -> bool {
    let owner = peek(DPORT_IRAM_DRAM_AHB_SEL);
    poke(
        DPORT_IRAM_DRAM_AHB_SEL,
        (owner & !MAC_DUMP_MODE_MASK) | MAC_DUMP_MODE_MAC,
    );
    let ctrl = n | (1 << 16) | (1 << 31); // 16 MS/s + RUN
    poke(DUMP_CTRL, ctrl);
    poke(DUMP_CTRL, ctrl | (1 << 19)); // TRIGGER
    poke(DUMP_CTRL, ctrl);

    let mut guard = 0u32;
    while (peek(DUMP_CTRL) & (1 << 18)) == 0 {
        guard = guard.wrapping_add(1);
        if guard > 400_000 {
            poke(DUMP_CTRL, 0);
            poke(DPORT_IRAM_DRAM_AHB_SEL, owner);
            return false;
        }
    }
    poke(DUMP_CTRL, 0);
    poke(DPORT_IRAM_DRAM_AHB_SEL, owner);
    true
}

fn lo_select_alt(alt: bool) -> bool {
    // SAFETY: `esp-phy` is initialized and radio tuning is single-threaded.
    unsafe {
        let old = ram_chip_i2c_readReg(RX_LO_BLOCK, RX_LO_HOST, RX_LO_REG);
        let val = (old & !RX_LO_MASK) | if alt { RX_LO_MASK } else { 0 };
        if val != old {
            ram_chip_i2c_writeReg(RX_LO_BLOCK, RX_LO_HOST, RX_LO_REG, val);
            return true;
        }
    }
    false
}

/// Errors returned by the classic ESP32 bare-metal radio HAL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RadioError {
    /// Requested frequency is outside `1842..=2520 MHz`.
    OutOfRange,
    /// Dump engine did not assert `DONE` within timeout.
    CaptureTimeout,
    /// Transmit is not implemented on the classic ESP32 target.
    TxDisabled,
}

/// Bare-metal classic `ESP32-D0WD` RX-only radio driver.
pub struct SocRadio {
    _phy: PhyInitGuard<'static>,
    freq_khz: u32,
    gain_max: u8,
}

impl Default for SocRadio {
    fn default() -> Self {
        Self::new()
    }
}

impl SocRadio {
    /// Initializes `esp-phy`, checks `.bss` bounds against [`DUMP_BASE`], and tunes to `2424 MHz`.
    ///
    /// # Panics
    /// Panics if static `.bss` overlaps the hardware MAC dump bank at [`DUMP_BASE`].
    #[must_use]
    pub fn new() -> Self {
        let (bss_end, dma_base) = crate::hal::bss_dma_bounds();
        assert!(
            bss_end <= dma_base,
            "static .bss overlaps classic ESP32 MAC dump bank"
        );

        // Power up Wi-Fi domain and enable MAC + BB clocks before `esp-phy`.
        poke(RTC_CNTL_DIG_PWC, peek(RTC_CNTL_DIG_PWC) & !(1 << 17));
        Delay::new().delay_micros(RADIO_POWER_SETTLE_US);
        poke(
            DPORT_WIFI_CLK_EN,
            peek(DPORT_WIFI_CLK_EN) | WIFI_CLK_MAC_BB_EN,
        );
        poke(DPORT_WIFI_RST_EN, peek(DPORT_WIFI_RST_EN) | WIFI_RST_MAC_BB);
        poke(
            DPORT_WIFI_RST_EN,
            peek(DPORT_WIFI_RST_EN) & !WIFI_RST_MAC_BB,
        );
        poke(RTC_CNTL_DIG_ISO, peek(RTC_CNTL_DIG_ISO) & !(1 << 28));

        let phy = esp_phy::enable_phy();
        poke(
            DPORT_WIFI_CLK_EN,
            peek(DPORT_WIFI_CLK_EN) | WIFI_CLK_MAC_BB_EN,
        );
        // SAFETY: `esp-phy` is initialized and single-threaded at boot.
        unsafe { phy_wifi_enable_set(1) };

        let mut radio = Self {
            _phy: phy,
            freq_khz: 2_424_000,
            gain_max: 72,
        };
        let _ = radio.tune_khz(2_424_000);
        let gmax = ((peek(RX_GAIN_REG) >> 8) & 0x7F) as u8;
        if gmax > 0 {
            radio.gain_max = gmax;
        }
        radio
    }

    /// Captures `count` raw 10-bit packed I/Q words into the 64 KiB dump bank and
    /// returns a borrowed zero-copy slice whose lifetime is tied to `&mut self`.
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw(&mut self, count: usize) -> Result<&[u32], RadioError> {
        let n = count.clamp(256, DUMP_MAX);
        if !trigger_dump_16m_iram(n as u32) {
            return Err(RadioError::CaptureTimeout);
        }
        // SAFETY: Dump engine has stopped and `.bss` is verified `<= DUMP_BASE`;
        // `&mut self` prevents any subsequent capture while the returned slice is live.
        Ok(unsafe { core::slice::from_raw_parts(DUMP_BASE as *const u32, n) })
    }
}

impl Radio for SocRadio {
    type Error = RadioError;

    fn caps(&self) -> RadioCaps {
        RadioCaps {
            target: "esp32",
            has_tx: false,
            freq_min_khz: 1_842_000,
            freq_max_khz: 2_520_000,
            rx_rate_hz: 16_000_000,
            tx_rate_hz: 0,
            max_burst_samples: DUMP_MAX,
        }
    }

    fn now(&self) -> SampleTime {
        // Approximate 16 MHz sample clock from microsecond timer.
        SampleTime(Instant::now().duration_since_epoch().as_micros() * 16)
    }

    fn tune_khz(&mut self, freq_khz: u32) -> Result<(), Self::Error> {
        if !(1_842_000..=2_520_000).contains(&freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let mhz = (freq_khz + 500) / 1000;
        let alt = (1_842..2_210).contains(&mhz);
        let plan_khz = (u64::from(freq_khz) * if alt { 1_200 } else { 1_000 }) / 1_000;
        let pll_mhz = (plan_khz / 1_000) as u32;
        let offset_khz = (plan_khz % 1_000) as i32;

        lo_select_alt(false);
        let is_wifi_ch = offset_khz == 0
            && ((2_412..=2_472).contains(&mhz) && (mhz - 2_412).is_multiple_of(5) || mhz == 2_484);

        // SAFETY: `esp-phy` is active and single-threaded.
        unsafe {
            set_chanfreq(if is_wifi_ch { mhz } else { 2_412 }, 0);
            if !is_wifi_ch {
                let cap = ram_chip_i2c_readReg(0x62, 1, 0);
                ram_chip_i2c_writeReg(0x62, 1, 0, cap & !0x80);
                let offset_1024 = (offset_khz * 1024 + 500) / 1000;
                // xsel = 0 selects 40 MHz XTAL on classic ESP32.
                rom_set_rf_freq_offset(0, pll_mhz, offset_1024);
            }
            rom_stop_tx_tone(1);
            rom_pbus_workmode();
            rom_pbus_xpd_tx_off();
            rom_pbus_xpd_rx_on(1);
            rom_set_rxclk_en(1);
        }
        if lo_select_alt(alt) {
            Delay::new().delay_micros(ALT_LO_SETTLE_US);
        } else {
            Delay::new().delay_micros(STD_LO_SETTLE_US);
        }
        // Latch ADC_ON_FORCE and dump byte order once; MAC bank ownership is toggled
        // per capture in IRAM so CPU reads hit full-speed DRAM.
        poke(ADC_CTRL_REG, peek(ADC_CTRL_REG) | ADC_ON_FORCE);
        poke(DUMP_BYTES, 0x0302_0100);
        poke(DUMP_CTRL, 0);
        self.freq_khz = freq_khz;
        Ok(())
    }

    fn set_rx_gain_pct(&mut self, pct: Option<u8>) -> Result<(), Self::Error> {
        let cur = peek(RX_GAIN_REG);
        match pct {
            None => poke(RX_GAIN_REG, cur & !(1 << 23)),
            Some(p) => {
                let code = ((u32::from(p.min(100)) * u32::from(self.gain_max)) / 100) & 0x7F;
                poke(RX_GAIN_REG, (cur & 0x007F_FFFF) | (code << 24) | (1 << 23));
            }
        }
        Ok(())
    }

    fn receive(
        &mut self,
        _at: Option<SampleTime>,
        burst: &mut [Sample],
    ) -> Result<SampleTime, Self::Error> {
        let ts = self.now();
        let raw = self.capture_raw(burst.len())?;
        for (dst, &w) in burst.iter_mut().zip(raw.iter()) {
            *dst = Sample::from_esp_iq10(w);
        }
        Ok(ts)
    }

    fn transmit(&mut self, _at: Option<SampleTime>, _burst: &[Sample]) -> Result<(), Self::Error> {
        Err(RadioError::TxDisabled)
    }
}
