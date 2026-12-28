//! ESP32-S3 register map, ROM FFI, `regi2c` analog bus helpers, cycle counters,
//! and IRAM-resident DMA trigger/poll loops.

use core::ptr::{read_volatile, write_volatile};

use esp_hal::delay::Delay;

/// Base address of ESP32-S3 IQ DMA Bank 0 (64 KiB, `16,384` packed 32-bit IQ words).
/// Static `.bss` must finish strictly at or below this address.
pub const BANK0: usize = 0x3FCB_0000;
/// Base address of ESP32-S3 IQ DMA Bank 1 (64 KiB, `16,384` packed 32-bit IQ words).
pub(crate) const BANK1: usize = 0x3FCC_0000;
pub(crate) const BANK0_BIT: u32 = 1 << 0;
pub(crate) const BANK1_BIT: u32 = 1 << 1;
pub(crate) const DUMP_MAX: usize = 16_383;
pub(crate) const RING_WORDS: usize = 16_384;
pub(crate) const RING_MASK: usize = RING_WORDS - 1;

pub(crate) const CONTROL: usize = 0x6003_3D5C;
pub(crate) const WRITE_INDEX: usize = 0x6003_3D60;
#[cfg(feature = "tx")]
pub(crate) const TX_CONTROL: usize = 0x6003_3D64;
pub(crate) const RUN: u32 = 1 << 31;
pub(crate) const TRIGGER: u32 = 1 << 19;
pub(crate) const DONE: u32 = 1 << 18;
pub(crate) const CIRCULAR: u32 = (1 << 17) | (1 << 14);
/// `DUMP_CTRL` bit 15 selects `40.000 MS/s` when bit 16 (`RATE_16M`) is clear.
pub(crate) const RATE_40M: u32 = 1 << 15;
pub(crate) const RATE_16M: u32 = 1 << 16;
#[cfg(feature = "tx")]
pub(crate) const TX_RATE_80M: u32 = 1 << 15;
pub(crate) const SOURCE: usize = 0x6003_3D90;
pub(crate) const RECEIVED: u32 = 0x000C_2040;
pub(crate) const MEMORY_USE: usize = 0x600C_101C;
pub(crate) const GAIN: usize = 0x6001_C02C;
pub(crate) const AGC_CTRL_REG: usize = 0x6001_C01C;
pub(crate) const AGC_DISABLE_REG: usize = 0x6001_C034;
pub(crate) const AGC_RX_FORCE_REG: usize = 0x6001_C080;
pub(crate) const PBUS_STATUS_REG: usize = 0x6000_6110;
pub(crate) const NOISE_FLOOR_REG: usize = 0x6001_C050;
pub(crate) const RSSI_REG: usize = 0x6001_C06C;
pub(crate) const RX_SAT_REG: usize = 0x6001_C08C;
/// RF/LNA PBUS readback register (`bits 17:9` = `0x180 | rf`).
pub(crate) const PBUS_RF_GAIN_REG: usize = 0x6000_6118;
/// Baseband fine-gain PBUS readback register (`bits 26:18` = `bb 0..511`).
pub(crate) const PBUS_BB_GAIN_REG: usize = 0x6000_611C;
pub(crate) const IQ_CORR_REG: usize = 0x6000_607C;

pub(crate) const BB_ENABLE_REG: usize = 0x6002_600C;
pub(crate) const FE_WIDTH_REG: usize = 0x6000_6100;
pub(crate) const RFPLL_OWNER_REG: usize = 0x6000_E0C4;

pub(crate) const I2C_RFPLL: u8 = 0x62;
pub(crate) const I2C_SDM: u8 = 0x63;
pub(crate) const I2C_CKGEN: u8 = 0x65;
pub(crate) const I2C_BB_FILTER: u8 = 0x67;
pub(crate) const CKGEN_5_6_BIT: u8 = 0x10;

#[cfg(feature = "tx")]
pub(crate) const FRONT: usize = 0x6000_6000;
#[cfg(feature = "tx")]
pub(crate) const MODE: usize = 0x6000_6110;
#[cfg(feature = "tx")]
pub(crate) const BOTH_OFF: u32 = 0xF00;

unsafe extern "C" {
    pub(crate) fn set_chanfreq(mhz: u32, bandwidth: u32);
    pub(crate) fn set_rf_freq_offset(crystal: u32, mhz: u32, khz: i32);
    pub(crate) fn stop_tx_tone(on: u32);
    pub(crate) fn phy_wifi_enable_set(on: u32);
    fn esp_rom_regi2c_read(block: u8, host_id: u8, reg_add: u8) -> u8;
    fn esp_rom_regi2c_write(block: u8, host_id: u8, reg_add: u8, data: u8);
    #[cfg(feature = "tx")]
    pub(crate) static g_phyFuns: *const [usize; 133];
    fn pie_read_ccount() -> u32;
    fn pie_flip_mem_and_read_idx(mem_reg: *mut u32, next_mem: u32, idx_reg: *const u32) -> u32;
    fn pie_trigger_at_ccount(
        wait_en: u32,
        target_cc: u32,
        reg: *mut u32,
        go: u32,
        go_trig: u32,
    ) -> u32;
}

#[inline]
pub(crate) fn analog_read(block: u8, reg: u8) -> u8 {
    // SAFETY: ESP32-S3 ROM `rom_i2c_readReg` with `host_id = 1` (single-threaded radio HAL).
    unsafe { esp_rom_regi2c_read(block, 1, reg) }
}

#[inline]
pub(crate) fn analog_write(block: u8, reg: u8, val: u8) {
    // SAFETY: ESP32-S3 ROM `rom_i2c_writeReg` with `host_id = 1` (single-threaded radio HAL).
    unsafe { esp_rom_regi2c_write(block, 1, reg, val) }
}

#[inline]
pub(crate) fn analog_write_bits(block: u8, reg: u8, mask: u8, val: u8) {
    let old = analog_read(block, reg);
    analog_write(block, reg, (old & !mask) | (val & mask));
}

pub(crate) mod rom {
    type Plain = unsafe extern "C" fn();
    type Switch = unsafe extern "C" fn(u32);

    pub fn work_mode() {
        // SAFETY: ESP32-S3 ROM `rom_pbus_workmode`.
        unsafe { core::mem::transmute::<usize, Plain>(0x4000_5E2C)() }
    }
    pub fn receiver(on: bool) {
        // SAFETY: ESP32-S3 ROM `rom_pbus_xpd_rx_on`.
        unsafe { core::mem::transmute::<usize, Switch>(0x4000_5E44)(u32::from(on)) }
    }
    pub fn transmitter_off() {
        // SAFETY: ESP32-S3 ROM `rom_pbus_xpd_tx_off`.
        unsafe { core::mem::transmute::<usize, Plain>(0x4000_5E50)() }
    }
    pub fn receive_clock(on: bool) {
        // SAFETY: ESP32-S3 ROM `rom_set_rxclk_en`.
        unsafe { core::mem::transmute::<usize, Switch>(0x4000_5F10)(u32::from(on)) }
    }
}

#[inline]
pub(crate) fn peek(addr: usize) -> u32 {
    // SAFETY: Callers pass valid 32-bit-aligned ESP32-S3 MMIO register addresses.
    unsafe { read_volatile(addr as *const u32) }
}

#[inline]
pub(crate) fn poke(addr: usize, val: u32) {
    // SAFETY: Callers pass valid 32-bit-aligned ESP32-S3 MMIO register addresses.
    unsafe { write_volatile(addr as *mut u32, val) }
}

/// Crystal-locked `16.000 MHz` ESP32-S3 `SYSTIMER_UNIT0` counter (`62.5 ns`/tick,
/// exact 1:1 with `16 MS/s` RX samples, torn-read safe).
#[esp_hal::ram]
#[must_use]
pub fn clock_16m() -> u64 {
    esp_hal::timer::systimer::SystemTimer::unit_value(esp_hal::timer::systimer::Unit::Unit0)
}

/// Xtensa LX7 `240.000 MHz` crystal-locked CPU cycle counter (`4.167 ns`/cycle,
/// exact `15:1` ratio with `16 MS/s` RX and `3:1` with `80 MS/s` RX/TX, zero APB latency).
#[inline]
#[must_use]
pub fn now_ccount() -> u32 {
    // SAFETY: `pie_read_ccount` is a pure IRAM `rsr.ccount` read with no side effects.
    unsafe { pie_read_ccount() }
}

pub(crate) fn trigger_at_ccount(target: Option<u32>, reg: usize, go: u32) -> u32 {
    let (wait_en, target_cc) = match target {
        Some(t) => (1u32, t),
        None => (0u32, 0u32),
    };
    // SAFETY: `reg` is a valid ESP32-S3 RX/TX control MMIO register and `pie_trigger_at_ccount`
    // resides in IRAM `.rwtext`.
    unsafe { pie_trigger_at_ccount(wait_en, target_cc, reg as *mut u32, go, go | TRIGGER) }
}

#[esp_hal::ram]
pub(crate) fn trigger_at(at: u64, go: u32) -> u64 {
    let mut now = clock_16m();
    while now < at {
        now = clock_16m();
    }
    poke(CONTROL, go);
    poke(CONTROL, go | TRIGGER);
    poke(CONTROL, go);
    now
}

#[cfg(feature = "tx")]
#[esp_hal::ram]
pub(crate) fn trigger_tx_at(at: u64, go: u32) -> u64 {
    let mut now = clock_16m();
    while now < at {
        now = clock_16m();
    }
    poke(TX_CONTROL, go);
    poke(TX_CONTROL, go | TRIGGER);
    poke(TX_CONTROL, go);
    now
}

#[cfg(feature = "tx")]
#[esp_hal::ram]
pub(crate) fn start_circular_tx_ccount(at: u64, mem_b0: u32, ctrl: u32) -> u32 {
    let mut now = clock_16m();
    while now < at {
        now = clock_16m();
    }
    poke(MEMORY_USE, mem_b0);
    poke(TX_CONTROL, 0);
    poke(TX_CONTROL, ctrl);
    // Holding `TRIGGER` high runs the DAC engine in continuous circular mode modulo `DAC_BLOCK_WORDS`.
    poke(TX_CONTROL, ctrl | TRIGGER);
    now_ccount()
}

/// Waits in IRAM until `target_cycles` (`240 MHz` CPU cycles, exact `6:1` with `40 MS/s` DAC)
/// have elapsed since `base_cc`, flips `MEMORY_USE`, and returns the updated `CCOUNT` reference.
#[cfg(feature = "tx")]
#[esp_hal::ram]
pub(crate) fn flip_tx_bank_at_ccount(base_cc: u32, target_cycles: u32, next_mem: u32) {
    while now_ccount().wrapping_sub(base_cc) < target_cycles {}
    poke(MEMORY_USE, next_mem);
}

#[cfg(feature = "tx")]
#[esp_hal::ram]
pub(crate) fn stop_circular_tx_at_ccount(base_cc: u32, end_cycles: u32, before_mem: u32) {
    while now_ccount().wrapping_sub(base_cc) < end_cycles {}
    poke(TX_CONTROL, 0);
    poke(MEMORY_USE, before_mem);
}

/// Polls a hardware `CONTROL`/`TX_CONTROL` `DONE` bit in IRAM with zero `SYSTIMER` APB
/// bus contention: waits for any latched `DONE` to clear after `TRIGGER`, then returns
/// immediately when hardware asserts `DONE`.
#[esp_hal::ram]
pub(crate) fn poll_done_iram(reg: usize, max_iters: u32) -> bool {
    let mut clear_guard = 0u32;
    while (peek(reg) & DONE) != 0 && clear_guard < 256 {
        clear_guard = clear_guard.wrapping_add(1);
    }
    poll_done_now_iram(reg, max_iters)
}

/// Polls a hardware `DONE` bit directly without a clear-guard (used right after an exact
/// `CCOUNT` DAC duration wait where `DONE` is already expected to be `1`).
#[esp_hal::ram]
pub(crate) fn poll_done_now_iram(reg: usize, max_iters: u32) -> bool {
    let mut i = 0u32;
    while i < max_iters {
        if (peek(reg) & DONE) != 0 {
            return true;
        }
        i = i.wrapping_add(1);
    }
    false
}

/// Polls hardware `DUMP_WRITE_INDEX` in IRAM and captures the exact `240 MHz` `CCOUNT`
/// cycle at the `WRITE_INDEX` edge once `delta >= min_words` is observed.
#[esp_hal::ram]
pub(crate) fn poll_and_flip_ring_ccount_iram(
    expected_start: usize,
    min_words: usize,
    next_mem: u32,
) -> (usize, u32, bool) {
    let mut guard = 0u32;
    loop {
        let cur = (peek(WRITE_INDEX) as usize) & RING_MASK;
        let cc = now_ccount();
        let delta = cur.wrapping_sub(expected_start) & RING_MASK;
        if delta >= min_words {
            // Lock `cc` onto the exact sample `WRITE_INDEX` edge (<= 1 sample wait),
            // flip `MEMORY_USE`, and sample `WRITE_INDEX` right after the flip so at
            // `80 MS/s` (3 CPU cycles/sample) `expected` advances to the true flip index
            // instead of exposing stale samples from the previous lap of the new bank.
            let mut cur2 = cur;
            let mut edge_guard = 0u32;
            while cur2 == cur && edge_guard < 32 {
                cur2 = (peek(WRITE_INDEX) as usize) & RING_MASK;
                edge_guard = edge_guard.wrapping_add(1);
            }
            // SAFETY: IRAM helper atomically writes `MEMORY_USE` and reads `WRITE_INDEX`
            // with interrupts masked (~40 ns) so UART/timer ISRs never tear a burst.
            let cur_after = (unsafe {
                pie_flip_mem_and_read_idx(
                    MEMORY_USE as *mut u32,
                    next_mem,
                    WRITE_INDEX as *const u32,
                )
            } as usize)
                & RING_MASK;
            let cc_edge = now_ccount();
            let slip = cur_after.wrapping_sub(cur2) & RING_MASK;
            let flip_idx = cur2.wrapping_add(slip >> 1) & RING_MASK;
            let delta2 = flip_idx.wrapping_sub(expected_start) & RING_MASK;
            let overrun = delta2 > (RING_WORDS - 1_024);
            return (delta2, cc_edge, overrun);
        }
        guard = guard.wrapping_add(1);
        if guard > 400_000 {
            return (0, cc, true);
        }
    }
}

/// Polls hardware `DUMP_WRITE_INDEX` (32-bit IQ word index) in IRAM until at least
/// `min_words` have been written, then flips `MEMORY_USE` atomically with interrupts
/// masked so concurrent UART/timer ISRs never tear a burst mid-flip.
#[esp_hal::ram]
pub(crate) fn poll_and_flip_ring_iram(
    expected_start: usize,
    min_words: usize,
    next_mem: u32,
) -> (usize, bool) {
    let mut guard = 0u32;
    loop {
        let cur = (peek(WRITE_INDEX) as usize) & RING_MASK;
        let delta = cur.wrapping_sub(expected_start) & RING_MASK;
        if delta >= min_words {
            // SAFETY: IRAM helper atomically writes `MEMORY_USE` and reads `WRITE_INDEX`
            // with interrupts masked (~40 ns) so UART/timer ISRs never tear a burst.
            let cur_after = (unsafe {
                pie_flip_mem_and_read_idx(
                    MEMORY_USE as *mut u32,
                    next_mem,
                    WRITE_INDEX as *const u32,
                )
            } as usize)
                & RING_MASK;
            let delta2 = cur_after.wrapping_sub(expected_start) & RING_MASK;
            let overrun = delta2 > (RING_WORDS - 1_024);
            return (delta2, overrun);
        }
        guard = guard.wrapping_add(1);
        if guard > 400_000 {
            return (0, true);
        }
    }
}

pub(crate) fn power_on() {
    const POWER: usize = 0x6000_8090;
    const ISOLATION: usize = 0x6000_8094;
    const CLOCKS: usize = 0x6002_6014;
    const RESETS: usize = 0x6002_6018;
    const SYSTIMER_CONF: usize = 0x6002_3000;
    const RADIO_CLOCKS: u32 = 0x0078_078F | (1 << 6);
    const RADIO_RESETS: u32 = 0b10_1010_0001_1111;
    /// Power-domain settle after clearing `FORCE_OFF` before enabling radio clocks.
    const RADIO_POWER_SETTLE_US: u32 = 10;

    poke(SYSTIMER_CONF, peek(SYSTIMER_CONF) | (1 << 31) | (1 << 30));
    poke(POWER, peek(POWER) & !(1 << 17));
    Delay::new().delay_micros(RADIO_POWER_SETTLE_US);
    poke(CLOCKS, peek(CLOCKS) | RADIO_CLOCKS);
    poke(RESETS, peek(RESETS) | RADIO_RESETS);
    poke(RESETS, peek(RESETS) & !RADIO_RESETS);
    poke(ISOLATION, peek(ISOLATION) & !(1 << 28));
}
