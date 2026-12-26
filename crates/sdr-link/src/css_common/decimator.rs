//! Shared `16 MS/s -> 1 MS/s` 4-sample boxcar decimator and DC offset IIR tracker
//! for CSS reception (`CssState`, `CssDeepState`, and dual-core `CssChipDecimator`).

use sdr_core::Sample;

/// Compact `16 MS/s -> 1 MS/s` 4-sample boxcar decimator with running integer DC IIR.
///
/// For each 16-sample (`1 us`) chip interval at `16 MS/s`, sums the first 4
/// samples (an anti-aliasing `4 MS/s` boxcar filter covering the `1 MHz` CSS
/// passband while skipping 75% of memory unpacks), subtracts a slow `1/128` DC
/// offset tracker, and emits one compact `(i8, i8)` chip (`48 dB` dynamic range).
pub(crate) struct CssDecimatorCore {
    dec_acc_i: i32,
    dec_acc_q: i32,
    dec_cnt: u8,
    dc_i_q4: i32,
    dc_q_q4: i32,
    dc_seeded: bool,
}

impl CssDecimatorCore {
    #[must_use]
    pub const fn new() -> Self {
        Self {
            dec_acc_i: 0,
            dec_acc_q: 0,
            dec_cnt: 0,
            dc_i_q4: 0,
            dc_q_q4: 0,
            dc_seeded: false,
        }
    }

    /// Resets partial 16-sample alignment state while preserving converged DC tracking.
    #[inline]
    pub fn reset_alignment(&mut self) {
        self.dec_acc_i = 0;
        self.dec_acc_q = 0;
        self.dec_cnt = 0;
    }

    #[inline]
    fn finish_chip(
        ai: i32,
        aq: i32,
        dc_i: &mut i32,
        dc_q: &mut i32,
        dc_seeded: &mut bool,
    ) -> (i8, i8) {
        if *dc_seeded {
            *dc_i += ((ai << 2) - *dc_i) >> 7;
            *dc_q += ((aq << 2) - *dc_q) >> 7;
        } else {
            *dc_i = ai << 2;
            *dc_q = aq << 2;
            *dc_seeded = true;
        }
        let ci = ((ai - (*dc_i >> 2)) >> 2).clamp(-127, 127) as i8;
        let cq = ((aq - (*dc_q >> 2)) >> 2).clamp(-127, 127) as i8;
        (ci, cq)
    }

    /// Decimates `words` (`16 MS/s` packed `iq10`), calling `emit(i, q)` for every
    /// completed `1 MS/s` chip. Returns the number of chips emitted.
    #[inline]
    pub fn decimate_words(&mut self, words: &[u32], mut emit: impl FnMut(i8, i8)) -> usize {
        let mut idx = 0usize;
        let mut written = 0usize;
        let mut dc_i = self.dc_i_q4;
        let mut dc_q = self.dc_q_q4;
        let mut dc_seeded = self.dc_seeded;

        // Finish any partial 16-sample phase from a prior non-multiple-of-16 wrap slice.
        if self.dec_cnt != 0 {
            let mut j = self.dec_cnt;
            let mut ai = self.dec_acc_i;
            let mut aq = self.dec_acc_q;
            while idx < words.len() && j != 0 {
                let w = words[idx];
                idx += 1;
                if j < 4 {
                    let s = Sample::from_esp_iq10(w);
                    ai += i32::from(s.re);
                    aq += i32::from(s.im);
                }
                j = (j + 1) & 15;
                if j == 4 {
                    let (ci, cq) = Self::finish_chip(ai, aq, &mut dc_i, &mut dc_q, &mut dc_seeded);
                    emit(ci, cq);
                    written += 1;
                    ai = 0;
                    aq = 0;
                }
            }
            self.dec_cnt = j;
            self.dec_acc_i = ai;
            self.dec_acc_q = aq;
        }

        // Aligned 16-sample batch loop touching only words 0..4 per chip.
        let chunks = words[idx..].chunks_exact(16);
        let tail = chunks.remainder();
        for blk in chunks {
            let [w0, w1, w2, w3, ..] = blk else {
                continue;
            };
            let s0 = Sample::from_esp_iq10(*w0);
            let s1 = Sample::from_esp_iq10(*w1);
            let s2 = Sample::from_esp_iq10(*w2);
            let s3 = Sample::from_esp_iq10(*w3);
            let ai = i32::from(s0.re) + i32::from(s1.re) + i32::from(s2.re) + i32::from(s3.re);
            let aq = i32::from(s0.im) + i32::from(s1.im) + i32::from(s2.im) + i32::from(s3.im);
            let (ci, cq) = Self::finish_chip(ai, aq, &mut dc_i, &mut dc_q, &mut dc_seeded);
            emit(ci, cq);
            written += 1;
        }

        // Save any `< 16` trailing words cleanly across chunk boundaries.
        if !tail.is_empty() {
            let mut j = 0u8;
            let mut ai = 0i32;
            let mut aq = 0i32;
            for &w in tail {
                if j < 4 {
                    let s = Sample::from_esp_iq10(w);
                    ai += i32::from(s.re);
                    aq += i32::from(s.im);
                }
                j += 1;
                if j == 4 {
                    let (ci, cq) = Self::finish_chip(ai, aq, &mut dc_i, &mut dc_q, &mut dc_seeded);
                    emit(ci, cq);
                    written += 1;
                    ai = 0;
                    aq = 0;
                }
            }
            self.dec_cnt = j;
            self.dec_acc_i = ai;
            self.dec_acc_q = aq;
        }

        self.dc_i_q4 = dc_i;
        self.dc_q_q4 = dc_q;
        self.dc_seeded = dc_seeded;
        written
    }

    /// Decimates `words` (`16 MS/s` packed `iq10`) to `2 MS/s` (half-chip spacing,
    /// 4-sample anti-alias boxcar every 8 raw samples), calling `emit(i, q)` for every
    /// completed half-chip. Returns the number of half-chips emitted.
    #[inline]
    pub fn decimate_words_2x(&mut self, words: &[u32], mut emit: impl FnMut(i8, i8)) -> usize {
        let mut idx = 0usize;
        let mut written = 0usize;
        let mut dc_i = self.dc_i_q4;
        let mut dc_q = self.dc_q_q4;
        let mut dc_seeded = self.dc_seeded;

        if self.dec_cnt != 0 {
            let mut j = self.dec_cnt;
            let mut ai = self.dec_acc_i;
            let mut aq = self.dec_acc_q;
            while idx < words.len() && j != 0 {
                let w = words[idx];
                idx += 1;
                if j < 4 {
                    let s = Sample::from_esp_iq10(w);
                    ai += i32::from(s.re);
                    aq += i32::from(s.im);
                }
                j = (j + 1) & 7;
                if j == 4 {
                    let (ci, cq) = Self::finish_chip(ai, aq, &mut dc_i, &mut dc_q, &mut dc_seeded);
                    emit(ci, cq);
                    written += 1;
                    ai = 0;
                    aq = 0;
                }
            }
            self.dec_cnt = j;
            self.dec_acc_i = ai;
            self.dec_acc_q = aq;
        }

        let chunks = words[idx..].chunks_exact(8);
        let tail = chunks.remainder();
        for blk in chunks {
            let [w0, w1, w2, w3, ..] = blk else {
                continue;
            };
            let s0 = Sample::from_esp_iq10(*w0);
            let s1 = Sample::from_esp_iq10(*w1);
            let s2 = Sample::from_esp_iq10(*w2);
            let s3 = Sample::from_esp_iq10(*w3);
            let ai = i32::from(s0.re) + i32::from(s1.re) + i32::from(s2.re) + i32::from(s3.re);
            let aq = i32::from(s0.im) + i32::from(s1.im) + i32::from(s2.im) + i32::from(s3.im);
            let (ci, cq) = Self::finish_chip(ai, aq, &mut dc_i, &mut dc_q, &mut dc_seeded);
            emit(ci, cq);
            written += 1;
        }

        if !tail.is_empty() {
            let mut j = 0u8;
            let mut ai = 0i32;
            let mut aq = 0i32;
            for &w in tail {
                if j < 4 {
                    let s = Sample::from_esp_iq10(w);
                    ai += i32::from(s.re);
                    aq += i32::from(s.im);
                }
                j += 1;
                if j == 4 {
                    let (ci, cq) = Self::finish_chip(ai, aq, &mut dc_i, &mut dc_q, &mut dc_seeded);
                    emit(ci, cq);
                    written += 1;
                    ai = 0;
                    aq = 0;
                }
            }
            self.dec_cnt = j;
            self.dec_acc_i = ai;
            self.dec_acc_q = aq;
        }

        self.dc_i_q4 = dc_i;
        self.dc_q_q4 = dc_q;
        self.dc_seeded = dc_seeded;
        written
    }
}

/// Lightweight `16 MS/s -> 1 MS/s` 4-sample boxcar decimator + integer DC tracker
/// that packs two `(i8, i8)` chips per `u32` word (`[i0, q0, i1, q1]` little-endian).
///
/// Allows dual-core targets to decimate on Core 0 and hand off 8x denser chip
/// buffers over a small SPSC queue to Core 1 for FFT and Viterbi processing.
pub struct CssChipDecimator {
    core: CssDecimatorCore,
    pending_chip: Option<(i8, i8)>,
}

impl CssChipDecimator {
    /// Creates a zero-initialized chip decimator.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            core: CssDecimatorCore::new(),
            pending_chip: None,
        }
    }

    /// Decimates `words` (`16 MS/s` packed `iq10`) into `out_packed` (`2` `(i8, i8)`
    /// chips per `u32`). Returns the number of `u32` words written.
    #[inline(never)]
    pub fn decimate_to_packed(&mut self, words: &[u32], out_packed: &mut [u32]) -> usize {
        let mut out_n = 0usize;
        let mut pending = self.pending_chip;
        self.core.decimate_words(words, |ci, cq| {
            if let Some((p0, p1)) = pending.take() {
                if out_n < out_packed.len() {
                    out_packed[out_n] =
                        u32::from_le_bytes([p0 as u8, p1 as u8, ci as u8, cq as u8]);
                    out_n += 1;
                }
            } else {
                pending = Some((ci, cq));
            }
        });
        self.pending_chip = pending;
        out_n
    }
}

impl Default for CssChipDecimator {
    fn default() -> Self {
        Self::new()
    }
}
