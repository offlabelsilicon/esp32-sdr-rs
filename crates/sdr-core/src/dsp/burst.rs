//! DC-removed AC energy burst gating and cross-chunk burst framing.
//!
//! Packet radio bursts occupy a small fraction of airtime. Rather than running
//! expensive demodulators continuously on thermal noise, [`find_burst_window_iq10`]
//! (for single snapshots) and [`BurstExtractor`] (for continuous streaming)
//! subtract the receiver's DC offset and trigger only when block AC power
//! `sum((I - dc_i)^2 + (Q - dc_q)^2)` exceeds the quiet noise floor by a
//! configured contrast ratio.

use crate::Sample;

/// Maximum `16 MS/s` samples supported by the stack-allocated burst gate (`1.024 ms`).
pub const MAX_GATE_SAMPLES: usize = 16_384;

/// Configuration for the zero-copy packed-word AC burst-energy gate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BurstGateConfig {
    /// Sample stride inside each 256-sample block (`4` = 64 pts/blk, `8` = 32 pts/blk).
    pub stride: usize,
    /// Minimum peak block AC energy required to trigger.
    pub min_peak: u32,
    /// Numerator of peak/floor contrast ratio (`max_p * contrast_den >= min_p * contrast_num`).
    pub contrast_num: u32,
    /// Denominator of peak/floor contrast ratio (`max_p * contrast_den >= min_p * contrast_num`).
    pub contrast_den: u32,
    /// Extra quiet blocks to hold after energy drops before closing a burst (`0` = 16 us confirm).
    pub hang_blocks: u8,
}

impl BurstGateConfig {
    /// Sensitive 64-point/block gate (`2.25x` / `3.5 dB` contrast) for DECT / CC2510.
    pub const SENSITIVE: Self = Self {
        stride: 4,
        min_peak: 4_096,
        contrast_num: 9,
        contrast_den: 4,
        hang_blocks: 1,
    };

    /// Fast 32-point/block gate (`3.0x` / `4.8 dB` contrast) for 2.4 GHz ISM bursts.
    pub const FAST_ISM: Self = Self {
        stride: 8,
        min_peak: 2_048,
        contrast_num: 3,
        contrast_den: 1,
        hang_blocks: 1,
    };

    /// Low-latency 32-point/block gate (`16 us` end-of-burst confirm) for sub-ms TDD.
    pub const LOW_LATENCY_ISM: Self = Self {
        stride: 8,
        min_peak: 2_048,
        contrast_num: 3,
        contrast_den: 1,
        hang_blocks: 0,
    };
}

/// Zero-copy DC-removed AC burst-energy gate operating directly on packed Espressif
/// 10-bit `16 MS/s` I/Q words.
///
/// Returns `Some((start, end))` aligned to 8-sample NCO boundaries (padded by 1 block
/// on each side), or `None` if the snapshot is idle noise.
#[must_use]
pub fn find_burst_window_iq10(words: &[u32], cfg: BurstGateConfig) -> Option<(usize, usize)> {
    const BLK: usize = 256;
    const MAX_BLKS: usize = MAX_GATE_SAMPLES / BLK;
    let n = words.len().min(MAX_GATE_SAMPLES) & !7usize;
    let nblks = n / BLK;
    if nblks < 16 {
        return Some((0, n));
    }

    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut dc_n = 0i32;
    for &w in words[..nblks * BLK].iter().step_by(128) {
        let s = Sample::from_esp_iq10(w);
        sum_i += i32::from(s.re);
        sum_q += i32::from(s.im);
        dc_n += 1;
    }
    let mi = sum_i / dc_n.max(1);
    let mq = sum_q / dc_n.max(1);

    let stride = cfg.stride.max(1);
    let mut pwr = [0u32; MAX_BLKS];
    let mut min_p = u32::MAX;
    let mut max_p = 0u32;
    for (b, chunk) in words[..nblks * BLK].as_chunks::<BLK>().0.iter().enumerate() {
        let mut acc = 0u32;
        for &w in chunk.iter().step_by(stride) {
            let s = Sample::from_esp_iq10(w);
            let re = i32::from(s.re) - mi;
            let im = i32::from(s.im) - mq;
            acc = acc.saturating_add((re * re + im * im) as u32);
        }
        pwr[b] = acc;
        if acc < min_p {
            min_p = acc;
        }
        if acc > max_p {
            max_p = acc;
        }
    }

    if max_p < cfg.min_peak
        || max_p.saturating_mul(cfg.contrast_den) < min_p.saturating_mul(cfg.contrast_num)
    {
        return None;
    }
    let thr = min_p.saturating_add((max_p - min_p) >> 2);
    let mut lo = nblks;
    let mut hi = 0usize;
    for (b, &p) in pwr[..nblks].iter().enumerate() {
        if p >= thr {
            if b < lo {
                lo = b;
            }
            hi = b + 1;
        }
    }
    if lo >= hi {
        return None;
    }
    let start = lo.saturating_sub(1) * BLK;
    let end = ((hi + 1) * BLK).min(n);
    Some((start, end))
}

/// Stateful, zero-allocation cross-chunk RF burst framer for gapless streaming RX.
///
/// Scans incoming packed Espressif 10-bit `16 MS/s` chunks in 256-sample (`16 us`)
/// blocks using a rolling DC-removed AC noise-floor exponential moving average
/// (EMA) and a 1-block pre-roll. Bursts that straddle DMA bank flips—or span
/// multiple banks—are stitched into one contiguous, tightly trimmed `&[u32]` slice
/// without duplicate detections.
pub struct BurstExtractor<const MAX_WORDS: usize> {
    noise_ema: u32,
    last_pwr: u32,
    dc_i: i32,
    dc_q: i32,
    seeded: bool,
    in_burst: bool,
    hang_left: u8,
    len: usize,
    preroll: [u32; 256],
    has_preroll: bool,
    tail: [u32; 256],
    tail_len: usize,
    buf: [u32; MAX_WORDS],
}

/// Fixed energy-gate block size in `16 MS/s` samples (`16 us`).
const BURST_BLOCK: usize = 256;

impl<const MAX_WORDS: usize> BurstExtractor<MAX_WORDS> {
    /// Block size in `16 MS/s` samples (`16 us`).
    pub const BLOCK: usize = BURST_BLOCK;

    /// Creates a reset burst extractor suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            noise_ema: 0,
            last_pwr: 0,
            dc_i: 0,
            dc_q: 0,
            seeded: false,
            in_burst: false,
            hang_left: 0,
            len: 0,
            preroll: [0; 256],
            has_preroll: false,
            tail: [0; 256],
            tail_len: 0,
            buf: [0; MAX_WORDS],
        }
    }

    /// Returns `true` when the energy gate is currently capturing an active RF burst.
    #[must_use]
    #[inline]
    pub const fn in_burst(&self) -> bool {
        self.in_burst
    }

    /// Clear-Channel Assessment (CCA): returns `true` when the RF channel is currently
    /// busy (active burst capture or most recent block exceeded the idle noise floor).
    #[must_use]
    #[inline]
    pub const fn is_channel_busy(&self) -> bool {
        self.in_burst || (self.seeded && self.last_pwr > self.noise_ema.saturating_mul(2))
    }

    /// Returns the tracked quiet idle noise-floor EMA (AC power per block).
    #[must_use]
    #[inline]
    pub const fn noise_floor(&self) -> u32 {
        self.noise_ema
    }

    /// Returns the most recent 256-sample block's DC-removed AC power.
    #[must_use]
    #[inline]
    pub const fn last_block_power(&self) -> u32 {
        self.last_pwr
    }

    /// Clears in-flight burst and unaligned tail state across half-duplex TX<->RX
    /// turnarounds while preserving the converged DC and noise-floor baseline.
    pub fn reset_burst(&mut self) {
        self.in_burst = false;
        self.hang_left = 0;
        self.len = 0;
        self.has_preroll = false;
        self.tail_len = 0;
    }

    /// Feeds one contiguous chunk of packed `iq10` words (any length) into the
    /// extractor, invoking `on_burst(&[u32])` for every complete burst detected
    /// (including bursts that started in an earlier chunk).
    pub fn push_chunk(
        &mut self,
        words: &[u32],
        cfg: BurstGateConfig,
        mut on_burst: impl FnMut(&[u32]),
    ) {
        self.push_chunk_indexed(0, words, cfg, |_, burst| on_burst(burst));
    }

    /// Sample-exact indexed variant of [`Self::push_chunk`]: `chunk_start` is the
    /// cumulative stream index of `words[0]`, and `on_burst(burst_start, burst)` receives
    /// the exact stream index of `burst[0]` (zero drift for `CCOUNT`-locked radar/ToF).
    pub fn push_chunk_indexed(
        &mut self,
        chunk_start: u32,
        mut words: &[u32],
        cfg: BurstGateConfig,
        mut on_burst: impl FnMut(u32, &[u32]),
    ) {
        let mut cursor = chunk_start;
        if self.tail_len > 0 {
            let need = Self::BLOCK - self.tail_len;
            if words.len() < need {
                self.tail[self.tail_len..self.tail_len + words.len()].copy_from_slice(words);
                self.tail_len += words.len();
                return;
            }
            self.tail[self.tail_len..Self::BLOCK].copy_from_slice(&words[..need]);
            self.tail_len = 0;
            cursor = cursor.wrapping_add(need as u32);
            let blk = self.tail;
            self.process_block(cursor, &blk, cfg, &mut on_burst);
            words = &words[need..];
        }

        let (chunks, rem) = words.as_chunks::<BURST_BLOCK>();
        for blk in chunks {
            cursor = cursor.wrapping_add(Self::BLOCK as u32);
            self.process_block(cursor, blk, cfg, &mut on_burst);
        }
        if !rem.is_empty() {
            self.tail[..rem.len()].copy_from_slice(rem);
            self.tail_len = rem.len();
        }
    }

    fn process_block(
        &mut self,
        blk_end: u32,
        blk: &[u32],
        cfg: BurstGateConfig,
        on_burst: &mut impl FnMut(u32, &[u32]),
    ) {
        let stride = cfg.stride.max(1);
        let mut si = 0i32;
        let mut sq = 0i32;
        for &w in blk.iter().step_by(64) {
            let s = Sample::from_esp_iq10(w);
            si += i32::from(s.re);
            sq += i32::from(s.im);
        }
        let bi = si >> 2;
        let bq = sq >> 2;
        if !self.seeded {
            self.dc_i = bi;
            self.dc_q = bq;
        }

        let mi = self.dc_i;
        let mq = self.dc_q;
        let mut pwr = 0u32;
        for &w in blk.iter().step_by(stride) {
            let s = Sample::from_esp_iq10(w);
            let re = i32::from(s.re) - mi;
            let im = i32::from(s.im) - mq;
            pwr = pwr.saturating_add((re * re + im * im) as u32);
        }

        self.last_pwr = pwr;
        if !self.seeded {
            self.noise_ema = pwr.max(64);
            self.seeded = true;
        }

        let active = pwr >= cfg.min_peak
            && pwr.saturating_mul(cfg.contrast_den)
                >= self.noise_ema.saturating_mul(cfg.contrast_num);

        if self.in_burst {
            self.append_block(blk);
            if active {
                self.hang_left = cfg.hang_blocks;
            } else if self.hang_left > 0 {
                self.hang_left -= 1;
            } else {
                // Burst ended cleanly: emit contiguous trimmed slice.
                let n = self.len;
                self.in_burst = false;
                self.len = 0;
                self.preroll.copy_from_slice(blk);
                self.has_preroll = true;
                if n >= Self::BLOCK * 2 {
                    on_burst(blk_end.wrapping_sub(n as u32), &self.buf[..n]);
                }
                return;
            }
            if self.len + Self::BLOCK > MAX_WORDS {
                let n = self.len;
                self.in_burst = false;
                self.len = 0;
                on_burst(blk_end.wrapping_sub(n as u32), &self.buf[..n]);
            }
        } else if active {
            self.in_burst = true;
            self.hang_left = cfg.hang_blocks;
            self.len = 0;
            if self.has_preroll && MAX_WORDS >= Self::BLOCK {
                self.buf[..Self::BLOCK].copy_from_slice(&self.preroll);
                self.len = Self::BLOCK;
            }
            self.append_block(blk);
        } else {
            // Track quiet DC offset and noise floor on idle blocks. Use symmetric `>> 4`
            // tracking around the steady-state noise mean, switching to fast `>> 1`
            // downward recovery only when `noise_ema > 8 * pwr` (+9 dB), avoiding fast
            // collapse on moderate quiet dips while still recovering immediately if
            // block 0 seeded inside a loud burst under high-duty TX.
            self.dc_i += (bi - self.dc_i) >> 4;
            self.dc_q += (bq - self.dc_q) >> 4;
            let shift = if pwr.saturating_mul(8) < self.noise_ema {
                1
            } else {
                4
            };
            let delta = (i64::from(pwr) - i64::from(self.noise_ema)) >> shift;
            self.noise_ema = (i64::from(self.noise_ema) + delta).max(64) as u32;
            self.preroll.copy_from_slice(blk);
            self.has_preroll = true;
        }
    }

    #[inline]
    fn append_block(&mut self, blk: &[u32]) {
        if self.len + blk.len() <= MAX_WORDS {
            self.buf[self.len..self.len + blk.len()].copy_from_slice(blk);
            self.len += blk.len();
        }
    }
}

impl<const MAX_WORDS: usize> Default for BurstExtractor<MAX_WORDS> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn burst_extractor_stitches_split_burst() {
        let mut ext = BurstExtractor::<4_096>::new();
        let quiet = Sample::new(2, -1).to_esp_iq10();
        let loud = Sample::new(180, -140).to_esp_iq10();

        // Build two 1,024-sample chunks with a 1,024-sample burst split 50/50 across the seam.
        let mut c0 = [quiet; 1_024];
        let mut c1 = [quiet; 1_024];
        c0[512..1_024].fill(loud);
        c1[0..512].fill(loud);

        let mut emitted_lens = [0usize; 4];
        let mut count = 0usize;
        ext.push_chunk(&c0, BurstGateConfig::FAST_ISM, |b| {
            emitted_lens[count] = b.len();
            count += 1;
        });
        assert_eq!(count, 0, "burst still open across boundary");
        ext.push_chunk(&c1, BurstGateConfig::FAST_ISM, |b| {
            emitted_lens[count] = b.len();
            count += 1;
        });
        assert_eq!(count, 1, "stitched burst emitted once after hang");
        // 1 preroll + 4 active + 2 hang = 7 blocks = 1,792 samples
        assert_eq!(emitted_lens[0], 7 * 256);

        // Verify identical output when fed in unaligned arbitrary-sized chunks (e.g. 173 words).
        let mut combined = [quiet; 2_048];
        combined[512..1_536].fill(loud);
        let mut ext_odd = BurstExtractor::<4_096>::new();
        let mut odd_count = 0usize;
        let mut odd_len = 0usize;
        for chunk in combined.chunks(173) {
            ext_odd.push_chunk(chunk, BurstGateConfig::FAST_ISM, |b| {
                odd_len = b.len();
                odd_count += 1;
            });
        }
        assert_eq!(odd_count, 1);
        assert_eq!(odd_len, 7 * 256);
    }

    #[test]
    fn burst_extractor_recovers_when_seeded_mid_high_duty_tx() {
        let mut ext = BurstExtractor::<4_096>::new();
        let quiet = Sample::new(2, -1).to_esp_iq10();
        let loud = Sample::new(180, -140).to_esp_iq10();

        // Simulate 60% duty-cycle continuous bursts starting mid-burst on block 0.
        let mut emitted = 0usize;
        for _ in 0..8 {
            let burst_chunk = [loud; 1_536];
            let gap_chunk = [quiet; 1_024];
            ext.push_chunk(&burst_chunk, BurstGateConfig::LOW_LATENCY_ISM, |b| {
                if b.len() >= 1_024 {
                    emitted += 1;
                }
            });
            ext.push_chunk(&gap_chunk, BurstGateConfig::LOW_LATENCY_ISM, |b| {
                if b.len() >= 1_024 {
                    emitted += 1;
                }
            });
        }
        assert!(
            emitted >= 6,
            "expected >= 6 bursts after mid-TX startup, got {emitted}"
        );
    }

    #[test]
    fn burst_extractor_no_false_triggers_on_noisy_idle() {
        let mut ext = BurstExtractor::<4_096>::new();
        let mut state: u32 = 0x1357_9BDF;
        let mut next_i16 = || -> i16 {
            // Deterministic pseudo-Gaussian idle noise (~sigma = 24 LSB, well above min_peak).
            let mut acc = 0i32;
            for _ in 0..4 {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                acc += ((state >> 24) as i32) - 128;
            }
            (acc >> 3) as i16
        };

        let mut false_bursts = 0usize;
        let mut chunk = [0u32; 1_024];
        for _ in 0..40 {
            for slot in &mut chunk {
                *slot = Sample::new(next_i16(), next_i16()).to_esp_iq10();
            }
            ext.push_chunk(&chunk, BurstGateConfig::LOW_LATENCY_ISM, |_| {
                false_bursts += 1;
            });
        }
        assert_eq!(
            false_bursts, 0,
            "noisy idle should not false-trigger BurstExtractor (got {false_bursts})"
        );
    }

    #[test]
    fn burst_extractor_ignores_moderate_idle_dips_and_stride_switches() {
        let mut ext = BurstExtractor::<4_096>::new();
        let ofdm_gate = BurstGateConfig {
            stride: 4,
            min_peak: 2_048,
            contrast_num: 5,
            contrast_den: 2,
            hang_blocks: 2,
        };

        let make_block = |amp: i16| -> [u32; 256] {
            let pos = Sample::new(amp, amp).to_esp_iq10();
            let neg = Sample::new(-amp, -amp).to_esp_iq10();
            let mut blk = [0u32; 256];
            for (i, slot) in blk.iter_mut().enumerate() {
                // Zero-DC across stride=4, stride=8, and the 64-sample DC tap.
                *slot = if ((i >> 2) ^ (i >> 6)) & 1 == 0 {
                    pos
                } else {
                    neg
                };
            }
            blk
        };

        // Seed on steady idle noise (amp=10, pwr=12,800 at stride=4).
        let idle = make_block(10);
        let mut false_bursts = 0usize;
        for _ in 0..8 {
            ext.push_chunk(&idle, ofdm_gate, |_| false_bursts += 1);
        }
        // Feed 3 quiet blocks at amp=4 (pwr=2,048 = 0.16x idle = -8 dB).
        // Under the old `pwr * 2 < noise_ema` rule this fast-decayed `noise_ema`
        // down to 3,392 and false-triggered when idle returned to amp=10 (2.5x gate).
        let dip = make_block(4);
        for _ in 0..3 {
            ext.push_chunk(&dip, ofdm_gate, |_| false_bursts += 1);
        }
        for _ in 0..4 {
            ext.push_chunk(&idle, ofdm_gate, |_| false_bursts += 1);
        }
        assert_eq!(
            false_bursts, 0,
            "moderate (-8 dB) idle dip must not collapse noise_ema into a false trigger"
        );

        // Switching stride from 8 (LOW_LATENCY_ISM) to 4 (OFDM) without reset must
        // keep detecting real bursts cleanly.
        let mut sw = BurstExtractor::<4_096>::new();
        let quiet_lo = make_block(2);
        let loud = make_block(120);
        for _ in 0..4 {
            sw.push_chunk(&quiet_lo, BurstGateConfig::LOW_LATENCY_ISM, |_| {});
        }
        let mut emitted = 0usize;
        for _ in 0..4 {
            sw.push_chunk(&loud, ofdm_gate, |_| emitted += 1);
        }
        for _ in 0..4 {
            sw.push_chunk(&quiet_lo, ofdm_gate, |_| emitted += 1);
        }
        assert_eq!(
            emitted, 1,
            "stride 8 -> 4 switch should emit the real burst"
        );
    }
}
