//! ESP32-S3 TX IQ DAC DMA engine (`40 MS/s` and `80 MS/s`, one-shot, zero-copy in-place,
//! and continuous dual-bank circular streaming).
//!
//! Compiled only when the explicit `--features tx` opt-in is enabled.

#![cfg(feature = "tx")]

use sdr_core::{SampleTime, TxStream};

use super::regs::{
    BANK0, BANK0_BIT, BANK1, BANK1_BIT, DUMP_MAX, MEMORY_USE, RUN, TX_CONTROL, TX_RATE_80M,
    flip_tx_bank_at_ccount, now_ccount, peek, poke, poll_done_now_iram, start_circular_tx_ccount,
    stop_circular_tx_at_ccount, trigger_at_ccount, trigger_tx_at,
};
use super::{RadioError, SocRadio};

const DAC_BLOCK_WORDS: usize = 16_376;
const DAC_LOOP_STEP: usize = 15_360; // 384.0 us fill budget per bank @ 40 MS/s
const DAC_OVERLAP: usize = DAC_BLOCK_WORDS - DAC_LOOP_STEP; // 1,016 words = 25.4 us seamless window

#[inline]
const fn tx_freq_in_pll_range(freq_khz: u32) -> bool {
    freq_khz >= 1_841_000 && freq_khz <= 2_790_000
}

#[inline]
fn copy_words(dst: &mut [u32], src: &[u32]) {
    dst.copy_from_slice(src);
}

#[inline]
fn zero_words(dst: &mut [u32]) {
    dst.fill(0);
}

fn copy_circular_in(bank: &mut [u32], start: usize, src: &[u32]) {
    let n = bank.len();
    let first = (n - start).min(src.len());
    copy_words(&mut bank[start..start + first], &src[..first]);
    if first < src.len() {
        copy_words(&mut bank[..src.len() - first], &src[first..]);
    }
}

fn copy_circular_out(bank: &[u32], start: usize, dst: &mut [u32]) {
    let n = bank.len();
    let len = dst.len();
    let first = (n - start).min(len);
    copy_words(&mut dst[..first], &bank[start..start + first]);
    if first < len {
        copy_words(&mut dst[first..], &bank[..len - first]);
    }
}

fn fill_circular_new(
    bank: &mut [u32],
    start: usize,
    count: usize,
    stream: &mut impl TxStream,
) -> (usize, bool) {
    let n = bank.len();
    let first = (n - start).min(count);
    let c1 = stream.next_chunk(&mut bank[start..start + first]);
    if c1.written < first {
        zero_words(&mut bank[start + c1.written..start + first]);
    }
    let second = count - first;
    if c1.done {
        if second > 0 {
            zero_words(&mut bank[..second]);
        }
        return (c1.written, true);
    }
    if second == 0 {
        return (c1.written, false);
    }
    let c2 = stream.next_chunk(&mut bank[..second]);
    if c2.written < second {
        zero_words(&mut bank[c2.written..second]);
    }
    (c1.written + c2.written, c2.done)
}

impl SocRadio {
    /// Fires a prepared Bank 1 DAC buffer at `40 MS/s` (`cycles_per_word = 6`, `rate_bit = 0`)
    /// or `80 MS/s` (`cycles_per_word = 3`, `rate_bit = TX_RATE_80M`), optionally locked to
    /// an exact `240 MHz` `CCOUNT` cycle, returning the fired `CCOUNT`.
    fn fire_bank1_ccount(
        &mut self,
        before: u32,
        n: usize,
        rate_bit: u32,
        cycles_per_word: u32,
        at_cc: Option<u32>,
    ) -> Result<u32, RadioError> {
        self.hold_transmitter(true);
        poke(MEMORY_USE, (before & !0xF) | BANK1_BIT);
        let fired_cc = trigger_at_ccount(at_cc, TX_CONTROL, RUN | rate_bit | (n as u32));
        let min_cycles = (n as u32).saturating_mul(cycles_per_word);
        while now_ccount().wrapping_sub(fired_cc) < min_cycles {}
        let done = poll_done_now_iram(TX_CONTROL, 2_000_000);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before);
        self.hold_transmitter(false);
        if !done {
            return Err(RadioError::CaptureTimeout);
        }
        Ok(fired_cc)
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-triggered **`80.000 MS/s`** DAC TX (`TX_CONTROL` bit 15 = `1`,
    /// `3` CPU cycles/word @ `240 MHz`, `12.5 ns`/sample — 1:1 with `80 MS/s` RX).
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside the `SoC` PLL range or
    /// [`RadioError::CaptureTimeout`] if the DAC engine does not assert `DONE`.
    pub fn transmit_raw_dac_80m_ccount(
        &mut self,
        at_cc: Option<u32>,
        words: &[u32],
    ) -> Result<u32, RadioError> {
        if !tx_freq_in_pll_range(self.freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let n = words.len().min(DUMP_MAX);
        if n == 0 {
            return Ok(now_ccount());
        }
        let before = peek(MEMORY_USE);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before & !0xF);
        // SAFETY: Bank 1 is exclusively owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
        let dst = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, n) };
        copy_words(dst, &words[..n]);
        self.fire_bank1_ccount(before, n, TX_RATE_80M, 3, at_cc)
    }

    /// Cycle-exact `240 MHz` `CCOUNT`-triggered `40 MS/s` DAC TX returning the exact
    /// `CCOUNT` cycle at which `TRIGGER` was strobed.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside the `SoC` PLL range or
    /// [`RadioError::CaptureTimeout`] if the DAC engine does not assert `DONE`.
    pub fn transmit_raw_dac_ccount(
        &mut self,
        at_cc: Option<u32>,
        words: &[u32],
    ) -> Result<u32, RadioError> {
        if !tx_freq_in_pll_range(self.freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let n = words.len().min(DUMP_MAX);
        if n == 0 {
            return Ok(now_ccount());
        }
        let before = peek(MEMORY_USE);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before & !0xF);
        // SAFETY: Bank 1 is exclusively owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
        let dst = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, n) };
        copy_words(dst, &words[..n]);
        self.fire_bank1_ccount(before, n, 0, 6, at_cc)
    }

    /// Streams arbitrary-length `40 MS/s` DAC waveforms via [`TxStream`] with automatic
    /// single-bank one-shot fast path (`chunk.done == true` on call 1 -> zero bank-flip overhead)
    /// and gapless 2-bank circular playback (`BANK0` <-> `BANK1`, `25.4 us` overlap window)
    /// for multi-millisecond frames (`MSK-1M-FEC`, `CSS SF7/SF8/SF10`, `CC2510 100k`).
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside the `SoC` PLL range or
    /// [`RadioError::CaptureTimeout`] if the DAC engine does not assert `DONE`.
    pub fn transmit_stream(
        &mut self,
        at: Option<SampleTime>,
        stream: &mut impl TxStream,
    ) -> Result<usize, RadioError> {
        if !tx_freq_in_pll_range(self.freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let before = peek(MEMORY_USE);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before & !0xF);

        // SAFETY: Bank 0 is exclusively owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
        let b0 = unsafe { core::slice::from_raw_parts_mut(BANK0 as *mut u32, DAC_BLOCK_WORDS) };
        let first = stream.next_chunk(b0);
        if first.written == 0 {
            poke(MEMORY_USE, before);
            return Ok(0);
        }

        // Single-bank one-shot fast path (`<= 16,376` words @ 40 MS/s = `<= 409.4 us`).
        if first.done {
            self.hold_transmitter(true);
            poke(MEMORY_USE, (before & !0xF) | BANK0_BIT);
            let target = at.map_or(0, |t| t.0);
            let _started = trigger_tx_at(target, RUN | (first.written as u32));
            let c0 = now_ccount();
            let min_cycles = (first.written as u32).saturating_mul(6);
            while now_ccount().wrapping_sub(c0) < min_cycles {}
            let done = poll_done_now_iram(TX_CONTROL, 4_000_000);
            poke(TX_CONTROL, 0);
            poke(MEMORY_USE, before);
            self.hold_transmitter(false);
            return if done {
                Ok(first.written)
            } else {
                Err(RadioError::CaptureTimeout)
            };
        }

        Ok(self.transmit_stream_multibank(at, before, first.written, stream))
    }

    #[inline(never)]
    fn transmit_stream_multibank(
        &mut self,
        at: Option<SampleTime>,
        before: u32,
        first_written: usize,
        stream: &mut impl TxStream,
    ) -> usize {
        let mem_b0 = (before & !0xF) | BANK0_BIT;
        let mem_b1 = (before & !0xF) | BANK1_BIT;

        // `BANK0` already holds samples `[0..DAC_BLOCK_WORDS)`. Save its `1,016`-word
        // (`25.4 us`) tail overlap `[15,360..16,376)` and pre-fill `BANK1` before starting
        // DMA so 2-bank frames (`<= 31,736` words, e.g. `MSK-1M-FEC`) require zero live refill.
        let mut ovl_buf = [0u32; DAC_OVERLAP];
        {
            // SAFETY: Both `BANK0` and `BANK1` are owned by CPU (`MEMORY_USE` bits 3:0 == 0).
            let b0 = unsafe { core::slice::from_raw_parts(BANK0 as *const u32, DAC_BLOCK_WORDS) };
            copy_circular_out(b0, DAC_LOOP_STEP, &mut ovl_buf);
        }

        let mut total = first_written;
        let mut stream_done;
        {
            // SAFETY: `BANK1` is exclusively owned by CPU before DMA starts.
            let b1 = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, DAC_BLOCK_WORDS) };
            copy_circular_in(b1, DAC_LOOP_STEP, &ovl_buf);
            let (n_new, done) = fill_circular_new(b1, 0, DAC_LOOP_STEP, stream);
            total = total.saturating_add(n_new);
            stream_done = done;
            if !stream_done {
                let next_ovl = (2 * DAC_LOOP_STEP) % DAC_BLOCK_WORDS;
                copy_circular_out(b1, next_ovl, &mut ovl_buf);
            }
        }
        let mut banks_filled: usize = 2;

        self.hold_transmitter(true);
        let ctrl = RUN | (DAC_BLOCK_WORDS as u32);
        let target = at.map_or(0, |t| t.0);
        // Exact `240 MHz / 40 MHz = 6` CPU cycles per DAC sample; advance `base_cc` each
        // bank so arbitrary multi-second streams never hit 32-bit `CCOUNT` half-wrap.
        let mut base_cc = start_circular_tx_ccount(target, mem_b0, ctrl);
        let mut base_sample: usize = 0;

        let mut blk: usize = 0;
        while blk + 1 < banks_filled {
            // Switch dead-center inside the `25.4 us` (`1,016`-sample) overlap window.
            let sw_sample = (blk + 1) * DAC_LOOP_STEP + (DAC_OVERLAP / 2);
            let delta_cycles = ((sw_sample - base_sample) as u32).wrapping_mul(6);
            let next_is_b1 = ((blk + 1) & 1) == 1;
            flip_tx_bank_at_ccount(
                base_cc,
                delta_cycles,
                if next_is_b1 { mem_b1 } else { mem_b0 },
            );
            base_cc = base_cc.wrapping_add(delta_cycles);
            base_sample = sw_sample;

            // The bank that was just playing (`blk & 1`) is now released by DMA and owned by CPU.
            if !stream_done {
                let fill_blk = banks_filled;
                let free_addr = if (blk & 1) == 0 { BANK0 } else { BANK1 } as *mut u32;
                let ovl_idx = (fill_blk * DAC_LOOP_STEP) % DAC_BLOCK_WORDS;
                let new_idx = (ovl_idx + DAC_OVERLAP) % DAC_BLOCK_WORDS;
                // SAFETY: DMA is reading the opposite bank; `free_addr` is exclusively owned by CPU.
                let free_bank =
                    unsafe { core::slice::from_raw_parts_mut(free_addr, DAC_BLOCK_WORDS) };
                copy_circular_in(free_bank, ovl_idx, &ovl_buf);
                let (n_new, done) = fill_circular_new(free_bank, new_idx, DAC_LOOP_STEP, stream);
                total = total.saturating_add(n_new);
                stream_done = done;
                if !stream_done {
                    let next_ovl = ((fill_blk + 1) * DAC_LOOP_STEP) % DAC_BLOCK_WORDS;
                    copy_circular_out(free_bank, next_ovl, &mut ovl_buf);
                }
                banks_filled += 1;
            }
            blk += 1;
        }

        let rem_samples = total.saturating_sub(base_sample);
        let end_cycles = (rem_samples as u32).saturating_mul(6);
        stop_circular_tx_at_ccount(base_cc, end_cycles, before);
        self.hold_transmitter(false);
        total
    }

    /// Zero-copy `40 MS/s` DAC transmit: modulates directly into Bank 1 (`0x3FCC_0000`)
    /// via `fill` (eliminating any RAM staging buffer) and fires with `1 us` turnaround.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside the `SoC` PLL range or
    /// [`RadioError::CaptureTimeout`] if the DAC engine does not assert `DONE`.
    pub fn transmit_dac_in_place(
        &mut self,
        at: Option<SampleTime>,
        fill: impl FnOnce(&mut [u32]) -> usize,
    ) -> Result<usize, RadioError> {
        if !tx_freq_in_pll_range(self.freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let before = peek(MEMORY_USE);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before & !0xF);
        // SAFETY: Bank 1 is owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
        let dst = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, DUMP_MAX) };
        let n = fill(dst).min(DUMP_MAX);
        if n == 0 {
            poke(MEMORY_USE, before);
            return Ok(0);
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
        Ok(n)
    }

    /// Zero-copy `80.000 MS/s` wideband DAC TX (`TX_RATE_80M`, `3` CPU cycles/word @ `240 MHz`)
    /// filling Bank 1 directly in place for low-latency `10–20 Mbps` bursts.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside the `SoC` PLL range or
    /// [`RadioError::CaptureTimeout`] if the DAC engine does not assert `DONE`.
    pub fn transmit_dac_80m_in_place(
        &mut self,
        at_cc: Option<u32>,
        fill: impl FnOnce(&mut [u32]) -> usize,
    ) -> Result<usize, RadioError> {
        if !tx_freq_in_pll_range(self.freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let before = peek(MEMORY_USE);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before & !0xF);
        // SAFETY: Bank 1 is owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
        let dst = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, DUMP_MAX) };
        let n = fill(dst).min(DUMP_MAX);
        if n == 0 {
            poke(MEMORY_USE, before);
            return Ok(0);
        }
        self.fire_bank1_ccount(before, n, TX_RATE_80M, 3, at_cc)?;
        Ok(n)
    }

    /// Transmits pre-packed Espressif 10-bit DAC words (`(Q << 10) | I`) at `40 MS/s`
    /// using `1 us` `hold_transmitter` turnaround and a single bulk copy into Bank 1.
    ///
    /// # Errors
    /// Returns [`RadioError::OutOfRange`] outside the `SoC` PLL range or
    /// [`RadioError::CaptureTimeout`] if the DAC engine does not assert `DONE`.
    pub fn transmit_raw_dac(
        &mut self,
        at: Option<SampleTime>,
        words: &[u32],
    ) -> Result<(), RadioError> {
        if !tx_freq_in_pll_range(self.freq_khz) {
            return Err(RadioError::OutOfRange);
        }
        let n = words.len().min(DUMP_MAX);
        if n == 0 {
            return Ok(());
        }
        let before = peek(MEMORY_USE);
        poke(TX_CONTROL, 0);
        poke(MEMORY_USE, before & !0xF);
        // SAFETY: Bank 1 is owned by CPU while `MEMORY_USE` bits 3:0 are cleared.
        let dst = unsafe { core::slice::from_raw_parts_mut(BANK1 as *mut u32, n) };
        copy_words(dst, &words[..n]);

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
