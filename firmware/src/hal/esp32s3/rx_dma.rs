//! ESP32-S3 RX IQ DMA capture (`16 MS/s`, `40 MS/s`, and `80 MS/s`, one-shot and dual-bank
//! gapless circular with whole-lap `CCOUNT` overrun detection).
//!
//! All returned slices borrow `&mut self` and streaming callbacks receive short-lived
//! `&[u32]` slices so hardware DMA banks (`BANK0` / `BANK1`) can never be aliased across
//! bank flips or concurrent captures.

use super::regs::{
    BANK0, BANK0_BIT, BANK1, BANK1_BIT, CIRCULAR, CONTROL, DUMP_MAX, MEMORY_USE, RATE_16M,
    RATE_40M, RECEIVED, RING_MASK, RING_WORDS, RUN, SOURCE, WRITE_INDEX, now_ccount, peek, poke,
    poll_and_flip_ring_ccount_iram, poll_and_flip_ring_iram, poll_done_iram, trigger_at,
    trigger_at_ccount,
};
use super::{RadioError, SocRadio};

impl SocRadio {
    /// Runs exact-index circular 2-bank continuous RX at `16 MS/s` with zero dropped
    /// samples and zero wrap tears.
    ///
    /// Uses `DUMP_CTRL_CIRCULAR` and polls `DUMP_WRITE_INDEX` (`0x6003_3D60`, 32-bit
    /// IQ word counter at `16 MHz`) in IRAM, flipping Bank 0 (`0x3FCB_0000`) <-> Bank 1
    /// (`0x3FCC_0000`) every `>= min_samples` (`256..=12,288`). Whenever a chunk wraps
    /// across the `16,384`-word bank boundary, `on_slice` is called twice in chronological order.
    pub fn stream_gapless(
        &mut self,
        min_samples: usize,
        mut on_slice: impl FnMut(&[u32], bool) -> bool,
    ) {
        let _ = self;
        let min_words = min_samples.clamp(256, 12_288);
        let before = peek(MEMORY_USE);
        let mem_b0 = (before & !0xF) | BANK0_BIT;
        let mem_b1 = (before & !0xF) | BANK1_BIT;

        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(CONTROL, RATE_16M | CIRCULAR);
        poke(MEMORY_USE, mem_b0);
        // Circular mode starts on rising edge of RUN (no TRIGGER bit).
        poke(CONTROL, RATE_16M | CIRCULAR | RUN);

        let max_cycles = ((RING_WORDS - 1_024) as u32).wrapping_mul(15);
        let mut expected = (peek(WRITE_INDEX) as usize) & RING_MASK;
        let mut prev_cc = now_ccount();
        let mut active_bank0 = true;

        loop {
            let next_mem = if active_bank0 { mem_b1 } else { mem_b0 };
            let (take_w, idx_overrun) = poll_and_flip_ring_iram(expected, min_words, next_mem);
            let cur_cc = now_ccount();
            let overrun = idx_overrun || cur_cc.wrapping_sub(prev_cc) > max_cycles;
            prev_cc = cur_cc;
            if take_w == 0 {
                break;
            }
            let ready_base = if active_bank0 { BANK0 } else { BANK1 } as *const u32;

            let keep_going = if expected + take_w <= RING_WORDS {
                // SAFETY: Hardware now writes to the opposite bank; `[expected..expected+take_w]`
                // lies strictly within the inactive 16,384-word bank for the duration of `on_slice`.
                let s = unsafe { core::slice::from_raw_parts(ready_base.add(expected), take_w) };
                on_slice(s, overrun)
            } else {
                let first_w = RING_WORDS - expected;
                let rem_w = take_w - first_w;
                // SAFETY: Both halves lie strictly within the inactive 16,384-word bank.
                let s0 = unsafe { core::slice::from_raw_parts(ready_base.add(expected), first_w) };
                let s1 = unsafe { core::slice::from_raw_parts(ready_base, rem_w) };
                on_slice(s0, overrun) && on_slice(s1, false)
            };

            expected = (expected + take_w) & RING_MASK;
            active_bank0 = !active_bank0;
            if !keep_going {
                break;
            }
        }

        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
    }

    /// Shared core for `240 MHz` `CCOUNT`-stamped gapless 2-bank circular RX at `16 MS/s`
    /// (`cycles_per_word = 15`), `40 MS/s` (`6`), or `80 MS/s` (`3`).
    fn stream_gapless_ccount_inner(
        &mut self,
        rate_bits: u32,
        cycles_per_word: u32,
        min_words: usize,
        mut on_slice: impl FnMut(u32, &[u32], bool) -> bool,
    ) {
        let _ = self;
        let before = peek(MEMORY_USE);
        let mem_b0 = (before & !0xF) | BANK0_BIT;
        let mem_b1 = (before & !0xF) | BANK1_BIT;

        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(CONTROL, rate_bits | CIRCULAR);
        poke(MEMORY_USE, mem_b0);
        poke(CONTROL, rate_bits | CIRCULAR | RUN);

        let max_cycles = ((RING_WORDS - 1_024) as u32).wrapping_mul(cycles_per_word);
        let mut expected = (peek(WRITE_INDEX) as usize) & RING_MASK;
        let mut prev_cc = now_ccount();
        let mut active_bank0 = true;

        loop {
            let next_mem = if active_bank0 { mem_b1 } else { mem_b0 };
            let (take_w, cur_cc, idx_overrun) =
                poll_and_flip_ring_ccount_iram(expected, min_words, next_mem);
            let overrun = idx_overrun || cur_cc.wrapping_sub(prev_cc) > max_cycles;
            prev_cc = cur_cc;
            if take_w == 0 {
                break;
            }
            let ready_base = if active_bank0 { BANK0 } else { BANK1 } as *const u32;

            let keep_going = if expected + take_w <= RING_WORDS {
                // SAFETY: Hardware now writes to the opposite bank; slice is valid for `on_slice`.
                let s = unsafe { core::slice::from_raw_parts(ready_base.add(expected), take_w) };
                on_slice(cur_cc, s, overrun)
            } else {
                let first_w = RING_WORDS - expected;
                let rem_w = take_w - first_w;
                let s0_end_cc = cur_cc.wrapping_sub((rem_w as u32).wrapping_mul(cycles_per_word));
                // SAFETY: Both halves lie strictly within the inactive 16,384-word bank.
                let s0 = unsafe { core::slice::from_raw_parts(ready_base.add(expected), first_w) };
                let s1 = unsafe { core::slice::from_raw_parts(ready_base, rem_w) };
                on_slice(s0_end_cc, s0, overrun) && on_slice(cur_cc, s1, false)
            };

            expected = (expected + take_w) & RING_MASK;
            active_bank0 = !active_bank0;
            if !keep_going {
                break;
            }
        }

        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-stamped `16 MS/s` gapless circular RX:
    /// passes `(chunk_end_cc, slice, overrun)` where `chunk_end_cc` is the `CCOUNT`
    /// of the final sample in `slice` (`±4.17 ns`, zero accumulated slip across flips).
    pub fn stream_gapless_ccount(
        &mut self,
        min_samples: usize,
        on_slice: impl FnMut(u32, &[u32], bool) -> bool,
    ) {
        self.stream_gapless_ccount_inner(RATE_16M, 15, min_samples.clamp(256, 12_288), on_slice);
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-stamped gapless circular 2-bank RX at **`40.000 MS/s`**
    /// (`6` CPU cycles/sample, `25 ns`/sample, `409.6 us` per 64 KiB bank, `±20 MHz` span).
    pub fn stream_gapless_40m_ccount(
        &mut self,
        min_samples: usize,
        on_slice: impl FnMut(u32, &[u32], bool) -> bool,
    ) {
        self.stream_gapless_ccount_inner(RATE_40M, 6, min_samples.clamp(256, 12_288), on_slice);
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-stamped gapless circular 2-bank RX at **`80.000 MS/s`**
    /// (`3` CPU cycles/sample, `12.5 ns`/sample, `204.8 us` per 64 KiB bank).
    pub fn stream_gapless_80m_ccount(
        &mut self,
        min_samples: usize,
        on_slice: impl FnMut(u32, &[u32], bool) -> bool,
    ) {
        self.stream_gapless_ccount_inner(0, 3, min_samples.clamp(512, 12_288), on_slice);
    }

    /// Captures `count` raw 10-bit packed I/Q words immediately into Bank 1 at **`40.000 MS/s`**
    /// (`±20 MHz` span, `25 ns`/sample, `409.575 us` for `16,383` samples).
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw_40m(&mut self, count: usize) -> Result<&[u32], RadioError> {
        self.capture_raw_40m_ccount(None, count).map(|(_, raw)| raw)
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-triggered `40.000 MS/s` raw capture (`6` CPU cycles/sample,
    /// `±4.17 ns` firing repeatability).
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw_40m_ccount(
        &mut self,
        at_cc: Option<u32>,
        count: usize,
    ) -> Result<(u32, &[u32]), RadioError> {
        let _ = self;
        let n = count.clamp(256, DUMP_MAX);
        let before = peek(MEMORY_USE);
        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(MEMORY_USE, (before & !0xF) | BANK1_BIT);
        let go = RUN | RATE_40M | (n as u32);
        let fired_cc = trigger_at_ccount(at_cc, CONTROL, go);
        let done = poll_done_iram(CONTROL, 2_000_000);
        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
        if !done {
            return Err(RadioError::CaptureTimeout);
        }
        // SAFETY: Engine stopped; `&mut self` ties Bank 1 borrow to exclusive radio ownership.
        Ok((fired_cc, unsafe {
            core::slice::from_raw_parts(BANK1 as *const u32, n)
        }))
    }

    /// Captures `count` raw 10-bit packed I/Q words immediately into Bank 1 at `16 MS/s`.
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw(&mut self, count: usize) -> Result<&[u32], RadioError> {
        self.capture_raw_at(0, count).map(|(_, raw)| raw)
    }

    /// Captures `count` raw 10-bit packed I/Q words into Bank 1 at `16 MS/s` starting at `at`.
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw_at(&mut self, at: u64, count: usize) -> Result<(u64, &[u32]), RadioError> {
        let _ = self;
        let n = count.clamp(256, DUMP_MAX);
        let before = peek(MEMORY_USE);
        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(MEMORY_USE, (before & !0xF) | BANK1_BIT);
        let go = RUN | RATE_16M | (n as u32);
        let started = trigger_at(at, go);
        let done = poll_done_iram(CONTROL, 2_000_000);
        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
        if !done {
            return Err(RadioError::CaptureTimeout);
        }
        // SAFETY: Engine stopped; `&mut self` prevents concurrent access to Bank 1 while slice lives.
        Ok((started, unsafe {
            core::slice::from_raw_parts(BANK1 as *const u32, n)
        }))
    }

    /// Captures `count` raw 10-bit packed I/Q words immediately into Bank 1 at `80.000 MS/s`
    /// (`±40 MHz` full-band capture, `12.5 ns`/sample, `204.8 us` for `16,383` samples).
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw_80m(&mut self, count: usize) -> Result<&[u32], RadioError> {
        self.capture_raw_80m_ccount(None, count).map(|(_, raw)| raw)
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-triggered `80.000 MS/s` raw capture (`3` CPU cycles/sample,
    /// `±4.17 ns` firing repeatability, `12.5 ns` sample spacing for wideband CIR and radar).
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw_80m_ccount(
        &mut self,
        at_cc: Option<u32>,
        count: usize,
    ) -> Result<(u32, &[u32]), RadioError> {
        let _ = self;
        let n = count.clamp(256, DUMP_MAX);
        let before = peek(MEMORY_USE);
        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(MEMORY_USE, (before & !0xF) | BANK1_BIT);
        // Clearing `RATE_16M` (`1 << 16`) runs the ADC dump engine at native `80.000 MS/s`.
        let go = RUN | (n as u32);
        let fired_cc = trigger_at_ccount(at_cc, CONTROL, go);
        let done = poll_done_iram(CONTROL, 2_000_000);
        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
        if !done {
            return Err(RadioError::CaptureTimeout);
        }
        // SAFETY: Engine stopped; `&mut self` ties Bank 1 borrow to exclusive radio ownership.
        Ok((fired_cc, unsafe {
            core::slice::from_raw_parts(BANK1 as *const u32, n)
        }))
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-triggered `16 MS/s` raw capture (zero APB polling
    /// jitter, `±4.17 ns` firing repeatability).
    ///
    /// # Errors
    /// Returns [`RadioError::CaptureTimeout`] if the dump engine does not finish.
    pub fn capture_raw_ccount(
        &mut self,
        at_cc: Option<u32>,
        count: usize,
    ) -> Result<(u32, &[u32]), RadioError> {
        let _ = self;
        let n = count.clamp(256, DUMP_MAX);
        let before = peek(MEMORY_USE);
        poke(CONTROL, 0);
        poke(SOURCE, RECEIVED);
        poke(MEMORY_USE, (before & !0xF) | BANK1_BIT);
        let go = RUN | RATE_16M | (n as u32);
        let fired_cc = trigger_at_ccount(at_cc, CONTROL, go);
        let done = poll_done_iram(CONTROL, 2_000_000);
        poke(CONTROL, 0);
        poke(MEMORY_USE, before);
        if !done {
            return Err(RadioError::CaptureTimeout);
        }
        // SAFETY: Engine stopped; `&mut self` prevents concurrent access to Bank 1.
        Ok((fired_cc, unsafe {
            core::slice::from_raw_parts(BANK1 as *const u32, n)
        }))
    }
}
