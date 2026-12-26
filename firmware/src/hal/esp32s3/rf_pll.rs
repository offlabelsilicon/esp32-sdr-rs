//! ESP32-S3 RF PLL tuning (`regi2c` SDM + 5/6 LO divider), wideband analog baseband
//! filter control (`I2C_BB_FILTER` `0x67`), and `~1 us` RX<->TX front-end switching.

use esp_hal::delay::Delay;
use sdr_core::{LoMode, LoPlan, plan_esp32s3_lo};

use super::regs::{
    BB_ENABLE_REG, CKGEN_5_6_BIT, FE_WIDTH_REG, GAIN, I2C_BB_FILTER, I2C_CKGEN, I2C_RFPLL, I2C_SDM,
    RFPLL_OWNER_REG, analog_read, analog_write, analog_write_bits, peek, poke, rom,
    set_rf_freq_offset,
};
#[cfg(feature = "tx")]
use super::regs::{BOTH_OFF, FRONT, MODE, g_phyFuns};
use super::{RadioError, SocRadio};

const PLL_CACHE_SLOTS: usize = 16;

#[derive(Clone, Copy)]
struct PllCacheEntry {
    lo_hz: u32,
    sdm_word: u32,
    mid_cap: u16,
    five_sixths: bool,
    valid: bool,
}

impl PllCacheEntry {
    const EMPTY: Self = Self {
        lo_hz: 0,
        sdm_word: 0,
        mid_cap: 0,
        five_sixths: false,
        valid: false,
    };
}

/// Fixed-size stack-resident cache of calibrated ESP32-S3 RF PLL register states
/// (`mid_cap` + `sdm_word` + `5/6` LO divider flag) for fast `< 100 us` channel hopping.
pub(crate) struct PllHopCache {
    entries: [PllCacheEntry; PLL_CACHE_SLOTS],
    next_evict: usize,
    active_cap: Option<u16>,
    active_five_sixths: Option<bool>,
}

impl PllHopCache {
    pub(crate) const fn new() -> Self {
        Self {
            entries: [PllCacheEntry::EMPTY; PLL_CACHE_SLOTS],
            next_evict: 0,
            active_cap: None,
            active_five_sixths: None,
        }
    }

    pub(crate) fn clear(&mut self) {
        self.entries = [PllCacheEntry::EMPTY; PLL_CACHE_SLOTS];
        self.next_evict = 0;
        self.active_cap = None;
        self.active_five_sixths = None;
    }

    pub(crate) fn invalidate_active(&mut self) {
        self.active_cap = None;
        self.active_five_sixths = None;
    }

    fn lookup(&self, lo_hz: u32, five_sixths: bool) -> Option<PllCacheEntry> {
        self.entries
            .iter()
            .copied()
            .find(|e| e.valid && e.lo_hz == lo_hz && e.five_sixths == five_sixths)
    }

    fn insert(&mut self, entry: PllCacheEntry) {
        if let Some(slot) = self
            .entries
            .iter_mut()
            .find(|e| e.valid && e.lo_hz == entry.lo_hz && e.five_sixths == entry.five_sixths)
        {
            *slot = entry;
            return;
        }
        let idx = self.next_evict % PLL_CACHE_SLOTS;
        self.entries[idx] = entry;
        self.next_evict = (idx + 1) % PLL_CACHE_SLOTS;
    }
}

impl SocRadio {
    /// Switches the `ESP32-S3` analog RX baseband filter bank between `20 MHz`
    /// (`enable = false`, regs `4/5`) and wide-open `40 MHz` (`enable = true`,
    /// regs `6/7`, `filter_code = 0` = widest exposed passband, `±35 MHz` usable
    /// at `80.000 MS/s`).
    ///
    /// Width bits in `FE_WIDTH_REG` (`0x6000_6100`) and `BB_ENABLE_REG` (`0x6002_600C`)
    /// are programmed before pulsing the baseband enable edge so the silicon latches
    /// the `40 MHz` analog RC bank cleanly.
    pub fn set_rx_wideband_40m(&mut self, enable: bool, filter_code: u8) {
        let fe_bits = if enable { 0x0012_0000 } else { 0 };
        let bb_bits = if enable { 0x4 } else { 0 };
        poke(FE_WIDTH_REG, (peek(FE_WIDTH_REG) & !0x003F_0000) | fe_bits);
        poke(BB_ENABLE_REG, (peek(BB_ENABLE_REG) & !0xC) | bb_bits);
        poke(BB_ENABLE_REG, peek(BB_ENABLE_REG) | 0x1000_0000);
        poke(BB_ENABLE_REG, peek(BB_ENABLE_REG) & !2);
        Delay::new().delay_micros(2);
        poke(BB_ENABLE_REG, peek(BB_ENABLE_REG) | 2);
        poke(FE_WIDTH_REG, (peek(FE_WIDTH_REG) & !0x003F_0000) | fe_bits);
        poke(BB_ENABLE_REG, (peek(BB_ENABLE_REG) & !0xC) | bb_bits);

        let code = filter_code & 63;
        let reg_base = if enable { 6 } else { 4 };
        analog_write(I2C_BB_FILTER, reg_base, code);
        analog_write(I2C_BB_FILTER, reg_base + 1, code);

        rom::work_mode();
        rom::transmitter_off();
        rom::receiver(true);
        rom::receive_clock(true);
        poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
    }

    /// Opens (`enable = true`) or restores (`enable = false`) the `ESP32-S3` TX analog
    /// baseband filter (`I2C_BB_FILTER` `0x67` regs `12` and `13`).
    ///
    /// Writing `0` widens the TX analog RC filter from its default `20 MHz` Wi-Fi roll-off
    /// to roughly flat within `±3 dB` out to `±35 MHz` (`70 MHz` RF bandwidth), eliminating
    /// passband tilt on wideband OFDM, FDM, and `80 MS/s` bursts.
    pub fn set_tx_wideband(&mut self, enable: bool) {
        let (orig12, orig13) = *self.tx_filt_saved.get_or_insert_with(|| {
            (
                analog_read(I2C_BB_FILTER, 12),
                analog_read(I2C_BB_FILTER, 13),
            )
        });
        if enable {
            analog_write(I2C_BB_FILTER, 12, 0);
            analog_write(I2C_BB_FILTER, 13, 0);
        } else {
            analog_write(I2C_BB_FILTER, 12, orig12);
            analog_write(I2C_BB_FILTER, 13, orig13);
        }
    }

    /// Reads the current `I2C_BB_FILTER` (`0x67`) RX/TX analog filter registers
    /// `(rx20_i, rx20_q, rx40_i, rx40_q, tx_i, tx_q)` for telemetry and diagnostics.
    #[must_use]
    pub fn read_bb_filters(&self) -> [u8; 6] {
        let _ = self;
        [
            analog_read(I2C_BB_FILTER, 4),
            analog_read(I2C_BB_FILTER, 5),
            analog_read(I2C_BB_FILTER, 6),
            analog_read(I2C_BB_FILTER, 7),
            analog_read(I2C_BB_FILTER, 12),
            analog_read(I2C_BB_FILTER, 13),
        ]
    }

    /// Direct `regi2c` RF PLL + `5/6` LO tuning (`1,841.67–2,790 MHz`, `381/457 Hz`/step).
    ///
    /// Programs `I2C_SDM` (`0x63`) directly, triggers `I2C_RFPLL` (`0x62`) VCO calibration,
    /// centers the manual VCO capacitor across the locked run, and applies `CKGEN` (`0x65:0[4]`)
    /// `5/6` mode when [`LoMode::FiveSixths`] is selected.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] if `lo_hz` is out of range or
    /// [`RadioError::CaptureTimeout`] if the RF PLL fails to lock.
    pub fn tune_hz_direct(&mut self, lo_hz: u32, mode: LoMode) -> Result<LoPlan, RadioError> {
        let (plan, mid_cap) = self.tune_hz_direct_inner(lo_hz, mode)?;
        let five_sixths = plan.mode == LoMode::FiveSixths;
        self.pll_cache.insert(PllCacheEntry {
            lo_hz: plan.lo_hz,
            sdm_word: plan.sdm_word,
            mid_cap,
            five_sixths,
            valid: true,
        });
        self.pll_cache.active_cap = Some(mid_cap);
        self.pll_cache.active_five_sixths = Some(five_sixths);
        Ok(plan)
    }

    /// Fast cached-register RF PLL hop (`~75 us` on cache hit, zero VCO re-calibration).
    ///
    /// On the first tune to a frequency, calibrates and centers the VCO capacitor via
    /// [`Self::tune_hz_direct`] and caches `(sdm_word, mid_cap, 5/6 mode)` in a 16-slot
    /// stack-resident table. Subsequent hops to any cached frequency delta-write only the
    /// changed `I2C_RFPLL` (`0x62`), `I2C_SDM` (`0x63`), and `I2C_CKGEN` (`0x65`) bytes
    /// and wait `settle_us` (typically `50 us`) for the loop filter to settle.
    ///
    /// Call [`Self::clear_pll_cache`] if the board temperature shifts significantly over
    /// long runs so VCO capacitor centers are refreshed.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] if `lo_hz` is outside `mode`'s valid band or
    /// [`RadioError::CaptureTimeout`] if initial VCO calibration fails to lock.
    pub fn tune_hz_cached(
        &mut self,
        lo_hz: u32,
        mode: LoMode,
        settle_us: u32,
    ) -> Result<LoPlan, RadioError> {
        let plan = plan_esp32s3_lo(lo_hz, mode).ok_or(RadioError::OutOfRange)?;
        let five_sixths = plan.mode == LoMode::FiveSixths;
        if let Some(entry) = self.pll_cache.lookup(plan.lo_hz, five_sixths) {
            if self.freq_khz == plan.lo_hz / 1_000
                && self.pll_cache.active_cap == Some(entry.mid_cap)
                && self.pll_cache.active_five_sixths == Some(five_sixths)
            {
                return Ok(plan);
            }
            if self.pll_cache.active_five_sixths != Some(five_sixths) {
                let ckgen_val = if five_sixths { CKGEN_5_6_BIT } else { 0 };
                analog_write_bits(I2C_CKGEN, 0, CKGEN_5_6_BIT, ckgen_val);
                self.pll_cache.active_five_sixths = Some(five_sixths);
            }
            if self.pll_cache.active_cap != Some(entry.mid_cap) {
                let cap = u32::from(entry.mid_cap);
                poke(RFPLL_OWNER_REG, peek(RFPLL_OWNER_REG) | (1 << 25));
                analog_write(I2C_RFPLL, 1, cap as u8);
                analog_write_bits(I2C_RFPLL, 2, 0x10, ((cap >> 8) << 4) as u8);
                analog_write_bits(I2C_RFPLL, 11, 0x40, 0x40);
                self.pll_cache.active_cap = Some(entry.mid_cap);
            }
            let word = entry.sdm_word;
            analog_write(I2C_SDM, 0, 0x07);
            analog_write(I2C_SDM, 3, (word >> 16) as u8);
            analog_write(I2C_SDM, 4, (word >> 8) as u8);
            analog_write(I2C_SDM, 5, word as u8);
            analog_write(I2C_SDM, 0, 0x17);
            if settle_us > 0 {
                Delay::new().delay_micros(settle_us);
            }
            poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
            self.freq_khz = plan.lo_hz / 1_000;
            return Ok(plan);
        }
        self.tune_hz_direct(lo_hz, mode)
    }

    /// Clears all cached RF PLL VCO-capacitor snapshots so subsequent [`Self::tune_hz_cached`]
    /// calls re-calibrate against the current chip temperature.
    pub fn clear_pll_cache(&mut self) {
        self.pll_cache.clear();
    }

    fn tune_hz_direct_inner(
        &mut self,
        lo_hz: u32,
        mode: LoMode,
    ) -> Result<(LoPlan, u16), RadioError> {
        let plan = plan_esp32s3_lo(lo_hz, mode).ok_or(RadioError::OutOfRange)?;
        let word = plan.sdm_word;
        let delay = Delay::new();

        // Always calibrate the VCO in normal conversion mode, then switch CKGEN afterward.
        analog_write_bits(I2C_CKGEN, 0, CKGEN_5_6_BIT, 0);
        poke(RFPLL_OWNER_REG, peek(RFPLL_OWNER_REG) | (1 << 25));
        analog_write_bits(I2C_RFPLL, 11, 0x40, 0);

        analog_write(I2C_SDM, 0, 0x07);
        analog_write(I2C_SDM, 3, (word >> 16) as u8);
        analog_write(I2C_SDM, 4, (word >> 8) as u8);
        analog_write(I2C_SDM, 5, word as u8);
        analog_write(I2C_SDM, 0, 0x17);

        // Restart RFPLL self-calibration and wait for done bit (`reg 7 bit 1`).
        analog_write_bits(I2C_RFPLL, 0, 0x40, 0x40);
        analog_write_bits(I2C_RFPLL, 0, 0x20, 0x00);
        analog_write_bits(I2C_RFPLL, 0, 0x20, 0x20);
        analog_write_bits(I2C_RFPLL, 0, 0x40, 0x00);
        let mut cal_done = false;
        for _ in 0..100 {
            delay.delay_micros(20);
            if (analog_read(I2C_RFPLL, 7) & 2) != 0 {
                cal_done = true;
                break;
            }
        }
        if !cal_done {
            return Err(RadioError::CaptureTimeout);
        }
        delay.delay_micros(5);

        // Scan VCO capacitors around the auto-cal value first (`±48`), falling back to a
        // full `0..512` sweep if needed, and pin the capacitor to the center of the locked run.
        let cap_lo = analog_read(I2C_RFPLL, 1);
        let cap_hi = analog_read(I2C_RFPLL, 2);
        let cap_auto = u32::from(cap_lo) | ((u32::from(cap_hi & 0x10)) << 4);
        let scan_window = |lo: u32, hi: u32| -> (u32, u32) {
            let mut run_start = 0u32;
            let mut run_len = 0u32;
            let mut best_start = 0u32;
            let mut best_len = 0u32;
            for cap in lo..hi {
                analog_write(I2C_RFPLL, 1, cap as u8);
                analog_write_bits(I2C_RFPLL, 2, 0x10, ((cap >> 8) << 4) as u8);
                delay.delay_micros(20);
                let locked = (analog_read(I2C_RFPLL, 12) & 0x0C) == 0;
                if !locked {
                    run_len = 0;
                    continue;
                }
                if run_len == 0 {
                    run_start = cap;
                }
                run_len += 1;
                if run_len > best_len {
                    best_start = run_start;
                    best_len = run_len;
                }
            }
            (best_start, best_len)
        };

        analog_write_bits(I2C_RFPLL, 11, 0x40, 0x40);
        let (mut best_start, mut best_len) =
            scan_window(cap_auto.saturating_sub(48), (cap_auto + 49).min(512));
        if best_len < 3 {
            (best_start, best_len) = scan_window(0, 512);
        }
        if best_len == 0 {
            analog_write(I2C_RFPLL, 1, cap_lo);
            analog_write_bits(I2C_RFPLL, 2, 0x10, cap_hi);
            analog_write_bits(I2C_RFPLL, 11, 0x40, 0);
            return Err(RadioError::CaptureTimeout);
        }

        let mid_cap = best_start + (best_len - 1) / 2;
        analog_write(I2C_RFPLL, 1, mid_cap as u8);
        analog_write_bits(I2C_RFPLL, 2, 0x10, ((mid_cap >> 8) << 4) as u8);
        analog_write_bits(I2C_RFPLL, 11, 0x40, 0x40);

        let ckgen_val = if plan.mode == LoMode::FiveSixths {
            CKGEN_5_6_BIT
        } else {
            0
        };
        analog_write_bits(I2C_CKGEN, 0, CKGEN_5_6_BIT, ckgen_val);
        delay.delay_micros(1_000);
        if (analog_read(I2C_CKGEN, 0) & CKGEN_5_6_BIT) != ckgen_val {
            return Err(RadioError::CaptureTimeout);
        }
        poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
        self.freq_khz = plan.lo_hz / 1_000;
        Ok((plan, mid_cap as u16))
    }

    /// Fast (`< 25 us`) sub-kHz (`457.76 Hz` / `381.47 Hz`) fractional-N SDM tweak
    /// without re-scanning the VCO capacitor bank (safe for `±2 MHz` CFO trimming
    /// around an LO already locked via [`Self::tune_hz_direct`]).
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] if `lo_hz` is outside `mode`'s valid band.
    pub fn retune_sdm_fine_hz(&mut self, lo_hz: u32, mode: LoMode) -> Result<LoPlan, RadioError> {
        let plan = plan_esp32s3_lo(lo_hz, mode).ok_or(RadioError::OutOfRange)?;
        let word = plan.sdm_word;
        analog_write(I2C_SDM, 0, 0x07);
        analog_write(I2C_SDM, 3, (word >> 16) as u8);
        analog_write(I2C_SDM, 4, (word >> 8) as u8);
        analog_write(I2C_SDM, 5, word as u8);
        analog_write(I2C_SDM, 0, 0x17);
        self.freq_khz = plan.lo_hz / 1_000;
        Ok(plan)
    }

    /// Fast fractional-N PLL retune (`set_rf_freq_offset` ROM completes lock in `~603 us`/hop)
    /// for 83-bin ISM spectrum scanning and channel hopping once RX baseband is active.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside `1842..=2790 MHz`.
    pub fn fast_tune_khz(&mut self, freq_khz: u32) -> Result<(), RadioError> {
        if !(1_842_000..=2_790_000).contains(&freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let mhz = (freq_khz + 500) / 1000;
        let rem_khz = (freq_khz as i32) - ((mhz as i32) * 1000);
        // SAFETY: `esp-phy` is initialized and single-threaded; RX path is already active.
        unsafe {
            set_rf_freq_offset(0, mhz, rem_khz);
        }
        self.pll_cache.invalidate_active();
        poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
        self.freq_khz = freq_khz;
        Ok(())
    }

    /// Switches the RF front-end between RX and TX in `~1 us` without retuning the PLL.
    #[cfg(feature = "tx")]
    pub fn hold_transmitter(&self, on: bool) {
        const TAKE_OVER: usize = 188 / 4;
        poke(MODE, peek(MODE) & !0x3000);
        poke(FRONT, (peek(FRONT) & !(1 << 1)) | (u32::from(on) << 1));
        let front = peek(FRONT);
        poke(
            FRONT,
            (front & !(0xFF << 10)) | (((front >> 18) & 0xFF) << 10),
        );
        // SAFETY: `esp-phy` has initialized `g_phyFuns` with valid function pointers.
        unsafe {
            let f = core::mem::transmute::<usize, unsafe extern "C" fn()>((*g_phyFuns)[TAKE_OVER]);
            f();
        }
        if !on {
            poke(MODE, peek(MODE) & !BOTH_OFF);
            poke(GAIN, (peek(GAIN) & 0x003F_FFFF) | self.held_gain);
        }
    }
}
