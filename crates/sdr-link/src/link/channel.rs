//! Decaying-EWMA 83-bin ISM channel quality tracker and timed-cooldown manager.

use sdr_core::{ISM_BASE_KHZ, ISM_BINS, Spectrum83};

use super::ChannelPolicy;

/// Converts a 1 MHz 2.4 GHz ISM channel index (`0..=82`) to LO frequency in kHz
/// (`2_400_000..=2_482_000 kHz`).
#[must_use]
#[inline]
pub const fn ism_ch_to_khz(ch: u8) -> u32 {
    let c = if ch >= ISM_BINS as u8 {
        (ISM_BINS - 1) as u8
    } else {
        ch
    };
    ISM_BASE_KHZ + (c as u32) * 1_000
}

/// Converts a 2.4 GHz LO frequency in kHz to the nearest 1 MHz ISM channel index (`0..=82`).
#[must_use]
#[inline]
pub const fn khz_to_ism_ch(freq_khz: u32) -> u8 {
    let off = freq_khz.saturating_sub(ISM_BASE_KHZ) / 1_000;
    if off >= ISM_BINS as u32 {
        (ISM_BINS - 1) as u8
    } else {
        off as u8
    }
}

/// Decaying-EWMA 83-bin ISM channel quality and timed-cooldown manager (`#![no_std]`, zero-heap).
///
/// - Tracks per-channel interference across all `83 x 1 MHz` ISM bins (`2400..=2482 MHz`)
///   using an exponentially weighted moving average (`3/4 old + 1/4 new`) so transient
///   interferers fade naturally over time.
/// - Places degraded channels into a timed cooldown (`cooldown_s`) rather than a permanent
///   blacklist; once `now_s >= cooldown_until_s[ch]`, the channel re-enters consideration.
/// - Coordinates with `ChannelPolicy::Adaptive { home_ch, .. }` rescue fallback so a dropped
///   CSA frame cannot permanently orphan a node.
pub struct AdaptiveChannelManager {
    ewma_db_q4: [i16; ISM_BINS],
    seen: [bool; ISM_BINS],
    cooldown_until_s: [u32; ISM_BINS],
    home_ch: u8,
    active_ch: u8,
    scan_interval_s: u16,
    cooldown_s: u16,
    last_scan_s: u32,
    has_scanned: bool,
}

impl AdaptiveChannelManager {
    /// Creates a new `AdaptiveChannelManager` anchored on `home_ch` (`0..=82`).
    #[must_use]
    pub const fn new(home_ch: u8, scan_interval_s: u16, cooldown_s: u16) -> Self {
        let clamped = if home_ch >= ISM_BINS as u8 {
            (ISM_BINS - 1) as u8
        } else {
            home_ch
        };
        Self {
            ewma_db_q4: [0; ISM_BINS],
            seen: [false; ISM_BINS],
            cooldown_until_s: [0; ISM_BINS],
            home_ch: clamped,
            active_ch: clamped,
            scan_interval_s,
            cooldown_s,
            last_scan_s: 0,
            has_scanned: false,
        }
    }

    /// Creates a manager from a [`ChannelPolicy`].
    #[must_use]
    pub const fn from_policy(policy: ChannelPolicy) -> Self {
        match policy {
            ChannelPolicy::Fixed(freq_khz) => Self::new(khz_to_ism_ch(freq_khz), 0, 0),
            ChannelPolicy::Adaptive {
                home_ch,
                scan_interval_s,
                cooldown_s,
            } => Self::new(home_ch, scan_interval_s, cooldown_s),
        }
    }

    /// Currently active 1 MHz ISM channel index (`0..=82`).
    #[must_use]
    pub const fn active_ch(&self) -> u8 {
        self.active_ch
    }

    /// Currently active LO frequency in kHz.
    #[must_use]
    pub const fn active_freq_khz(&self) -> u32 {
        ism_ch_to_khz(self.active_ch)
    }

    /// Configured rescue/rendezvous home channel (`0..=82`).
    #[must_use]
    pub const fn home_ch(&self) -> u8 {
        self.home_ch
    }

    /// Configured rescue/rendezvous home frequency in kHz.
    #[must_use]
    pub const fn home_freq_khz(&self) -> u32 {
        ism_ch_to_khz(self.home_ch)
    }

    /// Sets the currently active channel (e.g. after completing a coordinated CSA switch).
    pub fn set_active_ch(&mut self, ch: u8) {
        if (ch as usize) < ISM_BINS {
            self.active_ch = ch;
        }
    }

    /// Returns to `home_ch` (rescue fallback after prolonged link loss).
    pub fn rescue_home(&mut self) -> u8 {
        self.active_ch = self.home_ch;
        self.home_ch
    }

    /// Returns `true` when it is time to run an 83-bin [`Spectrum83`] sweep.
    #[must_use]
    pub const fn needs_scan(&self, now_s: u32) -> bool {
        if self.scan_interval_s == 0 {
            return false;
        }
        !self.has_scanned || now_s.saturating_sub(self.last_scan_s) >= self.scan_interval_s as u32
    }

    /// Returns `true` if channel `ch` is currently inside its timed cooldown window.
    #[must_use]
    pub const fn is_in_cooldown(&self, ch: u8, now_s: u32) -> bool {
        (ch as usize) < ISM_BINS && now_s < self.cooldown_until_s[ch as usize]
    }

    /// Returns the EWMA interference level in Q4 dB for channel `ch` (or `None` if unseen).
    #[must_use]
    pub const fn channel_ewma_db_q4(&self, ch: u8) -> Option<i16> {
        if (ch as usize) < ISM_BINS && self.seen[ch as usize] {
            Some(self.ewma_db_q4[ch as usize])
        } else {
            None
        }
    }

    /// Updates decaying EWMA channel quality scores from a fresh 83-bin [`Spectrum83`] sweep.
    pub fn update_from_spectrum(&mut self, spec: &Spectrum83, now_s: u32) {
        for i in 0..ISM_BINS {
            if spec.frames[i] == 0 {
                continue;
            }
            let sample = spec.power_db_q4[i];
            if self.seen[i] {
                let prev = i32::from(self.ewma_db_q4[i]);
                let delta = i32::from(sample) - prev;
                self.ewma_db_q4[i] = (prev + (delta >> 2)) as i16;
            } else {
                self.ewma_db_q4[i] = sample;
                self.seen[i] = true;
            }
        }
        self.last_scan_s = now_s;
        self.has_scanned = true;
    }

    /// Marks channel `ch` as temporarily degraded (e.g. repeated TX timeouts or CRC bursts),
    /// placing it into timed cooldown until `now_s + cooldown_s`.
    pub fn mark_degraded(&mut self, ch: u8, now_s: u32) {
        let idx = usize::from(ch);
        if idx < ISM_BINS {
            self.cooldown_until_s[idx] = now_s.saturating_add(u32::from(self.cooldown_s));
            if self.seen[idx] {
                self.ewma_db_q4[idx] = self.ewma_db_q4[idx].saturating_add(6 * 16);
            }
        }
    }

    /// Computes the worst-case EWMA interference across `[ch - half_bw ..= ch + half_bw]`.
    fn window_worst_db_q4(&self, ch: usize, half_bw_mhz: usize) -> Option<i16> {
        if ch < half_bw_mhz || ch + half_bw_mhz >= ISM_BINS {
            return None;
        }
        let mut worst = i16::MIN;
        for i in (ch - half_bw_mhz)..=(ch + half_bw_mhz) {
            if !self.seen[i] {
                return None;
            }
            worst = worst.max(self.ewma_db_q4[i]);
        }
        Some(worst)
    }

    /// Selects the cleanest channel in `[min_ch..=max_ch]` (with `(2 * half_bw_mhz + 1)` MHz
    /// clear bandwidth) that is not in active cooldown at `now_s`.
    ///
    /// If every candidate is currently in cooldown, falls back to the one whose cooldown
    /// expires earliest so the link does not deadlock.
    #[must_use]
    pub fn select_best_channel(
        &self,
        half_bw_mhz: usize,
        min_ch: u8,
        max_ch: u8,
        now_s: u32,
    ) -> u8 {
        let lo = usize::from(min_ch).max(half_bw_mhz).min(ISM_BINS - 1);
        let hi = usize::from(max_ch)
            .min((ISM_BINS - 1).saturating_sub(half_bw_mhz))
            .max(lo);

        let mut best_ch = self.active_ch;
        let mut best_pwr = i16::MAX;
        let mut found = false;

        for c in lo..=hi {
            if self.is_in_cooldown(c as u8, now_s) {
                continue;
            }
            if let Some(worst) = self.window_worst_db_q4(c, half_bw_mhz)
                && worst < best_pwr
            {
                best_pwr = worst;
                best_ch = c as u8;
                found = true;
            }
        }
        if found {
            return best_ch;
        }

        let mut fallback = self.home_ch;
        let mut earliest = u32::MAX;
        for (c, &until) in self
            .cooldown_until_s
            .iter()
            .enumerate()
            .take(hi + 1)
            .skip(lo)
        {
            if until < earliest {
                earliest = until;
                fallback = c as u8;
            }
        }
        fallback
    }

    /// Returns `Some(new_ch)` if switching from `active_ch` is warranted (either `active_ch`
    /// entered cooldown, or `best_ch` is at least `hysteresis_db` quieter).
    #[must_use]
    pub fn recommend_switch(
        &self,
        half_bw_mhz: usize,
        min_ch: u8,
        max_ch: u8,
        hysteresis_db: i8,
        now_s: u32,
    ) -> Option<u8> {
        let cand = self.select_best_channel(half_bw_mhz, min_ch, max_ch, now_s);
        if cand == self.active_ch {
            return None;
        }
        if self.is_in_cooldown(self.active_ch, now_s) {
            return Some(cand);
        }
        let cur_pwr = self.window_worst_db_q4(usize::from(self.active_ch), half_bw_mhz)?;
        let cand_pwr = self.window_worst_db_q4(usize::from(cand), half_bw_mhz)?;
        let margin_q4 = i16::from(hysteresis_db.max(0)) * 16;
        if cand_pwr <= cur_pwr.saturating_sub(margin_q4) {
            Some(cand)
        } else {
            None
        }
    }
}
