//! 83-bin 2.4 GHz ISM spectrum analyzer (`2400..=2482 MHz`).
//!
//! Accumulates either `16.0 MS/s` captures (7 hopped center frequencies using
//! 64-point Hann-windowed FFTs at `250 kHz`/bin) or `80.0 MS/s` wideband
//! single-shot captures (256-point Hann-windowed FFTs at `312.5 kHz`/bin) into
//! 1 MHz power bins reported in `Q4` (`1/16 dB`) units.

use crate::Sample;
use crate::fft::{Complex32, apply_hann_window, power_to_db_q4};

/// Number of 1 MHz bins spanning the 2.4 GHz ISM band (`2400..=2482 MHz`).
pub const ISM_BINS: usize = 83;

/// Base frequency of bin 0 in kHz (`2400.000 MHz`).
pub const ISM_BASE_KHZ: u32 = 2_400_000;

/// Seven `16 MS/s` LO center frequencies (kHz) covering all `83` ISM bins
/// (`2400..=2482 MHz`) using only the flat interior `±6 MHz` of each capture
/// (avoiding analog filter roll-off at `±7..±8 MHz`).
pub const ISM_SCAN_HOPS_KHZ: [u32; 7] = [
    2_406_000, 2_418_000, 2_430_000, 2_442_000, 2_454_000, 2_466_000, 2_477_000,
];

/// Zero-heap, pure-integer 83-bin 2.4 GHz ISM spectrum analyzer (`2400..=2482 MHz`).
///
/// Accumulates packed Espressif `iq10` captures using Hann-windowed
/// block-floating-point FFTs (with per-block DC subtraction to suppress the
/// Zero-IF local-oscillator spur at bin 0) and reports relative channel power
/// in `Q4` (`1/16 dB`) units.
pub struct Spectrum83 {
    /// Average power per 1 MHz bin in `Q4` (`1/16 dB` relative to unit IQ^2).
    pub power_db_q4: [i16; ISM_BINS],
    /// Number of FFT frames averaged into each 1 MHz bin.
    pub frames: [u16; ISM_BINS],
}

impl Spectrum83 {
    /// Creates an empty 83-bin spectrum accumulator suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            power_db_q4: [-1_600; ISM_BINS],
            frames: [0; ISM_BINS],
        }
    }

    /// Resets all 83 bins for a fresh sweep.
    pub fn clear(&mut self) {
        self.power_db_q4 = [-1_600; ISM_BINS];
        self.frames = [0; ISM_BINS];
    }

    /// Processes one `16.0 MS/s` packed `iq10` capture tuned to `lo_khz`
    /// (typically one of [`ISM_SCAN_HOPS_KHZ`]) and updates every 1 MHz ISM bin
    /// within the clean interior `[-6 MHz, +6 MHz]` around `lo_khz`.
    pub fn accumulate_capture_iq10(
        &mut self,
        lo_khz: u32,
        words: &[u32],
        fft_buf: &mut [Complex32; 64],
    ) {
        self.accumulate_capture_iq10_with(crate::ScalarDsp, lo_khz, words, fft_buf);
    }

    /// Hardware-accelerated variant of [`Self::accumulate_capture_iq10`] using `accel`.
    pub fn accumulate_capture_iq10_with<A: crate::DspAccel>(
        &mut self,
        accel: A,
        lo_khz: u32,
        words: &[u32],
        fft_buf: &mut [Complex32; 64],
    ) {
        let num_blocks = words.len() / 64;
        if num_blocks == 0 {
            return;
        }

        let mut bin_acc = [0u64; 64];
        for blk in words.chunks_exact(64) {
            // Subtract Q3 fractional block mean (8x upscaled, reducing DC quantization
            // residual by 18 dB) so Hann windowing leaves minimal LO DC leakage in bin 0.
            let mut sum_i = 0i32;
            let mut sum_q = 0i32;
            for &w in blk {
                let s = Sample::from_esp_iq10(w);
                sum_i += i32::from(s.re);
                sum_q += i32::from(s.im);
            }
            let mean_re_q3 = (sum_i + 4) >> 3;
            let mean_im_q3 = (sum_q + 4) >> 3;

            for (dst, &w) in fft_buf.iter_mut().zip(blk.iter()) {
                let s = Sample::from_esp_iq10(w);
                *dst = Complex32::new(
                    (i32::from(s.re) << 3) - mean_re_q3,
                    (i32::from(s.im) << 3) - mean_im_q3,
                );
            }
            apply_hann_window(fft_buf);
            let exp = accel.fft_bfp(fft_buf);
            let scale = 1u64 << u32::from(exp).saturating_mul(2).min(24);
            for (acc, c) in bin_acc.iter_mut().zip(fft_buf.iter()) {
                let p = c.mag_sq().saturating_mul(scale);
                *acc = acc.saturating_add(p);
            }
        }

        // Map interior offsets `-6..=+6 MHz` (each 1 MHz = 4 FFT bins @ 250 kHz) to ISM bins 0..83.
        let center_mhz = (lo_khz / 1_000) as i32;
        let base_mhz = (ISM_BASE_KHZ / 1_000) as i32;
        let denom = num_blocks as u64;

        for rel_mhz in -6i32..=6i32 {
            let rf_mhz = center_mhz + rel_mhz;
            let ism_idx = rf_mhz - base_mhz;
            if !(0..ISM_BINS as i32).contains(&ism_idx) {
                continue;
            }
            let center_bin = (rel_mhz * 4).rem_euclid(64) as usize;
            let mut ch_pwr = 0u64;
            for off in [63usize, 0, 1, 2] {
                let b = (center_bin + off) & 63;
                // Replace exact DC bin 0 with average of neighbors to avoid LO feedthrough bias.
                let v = if b == 0 {
                    u64::midpoint(bin_acc[1], bin_acc[63])
                } else {
                    bin_acc[b]
                };
                ch_pwr = ch_pwr.saturating_add(v);
            }
            let avg_pwr = (ch_pwr / denom).max(1);
            let db_q4 = power_to_db_q4(avg_pwr, 0);
            let idx = ism_idx as usize;
            if self.frames[idx] == 0 {
                self.power_db_q4[idx] = db_q4;
            } else {
                self.power_db_q4[idx] =
                    ((i32::from(self.power_db_q4[idx]) + i32::from(db_q4)) / 2) as i16;
            }
            self.frames[idx] = self.frames[idx].saturating_add(num_blocks as u16);
        }
    }

    /// Maps a 256-bin `80.0 MS/s` linear power accumulator (`312.5 kHz`/bin =
    /// `3.2` bins per `1 MHz` ISM channel) into the 83 `1 MHz` ISM bins within
    /// `[-half_span_mhz, +half_span_mhz]` around `lo_khz` (integrating 3 adjacent
    /// bins = `937.5 kHz`/channel).
    pub fn apply_bin_acc_80m(
        &mut self,
        lo_khz: u32,
        half_span_mhz: i32,
        num_blocks: usize,
        bin_acc: &[u64; 256],
    ) {
        if num_blocks == 0 {
            return;
        }
        let span = half_span_mhz.clamp(1, 39);
        let center_mhz = (lo_khz / 1_000) as i32;
        let base_mhz = (ISM_BASE_KHZ / 1_000) as i32;
        let denom = num_blocks as u64;

        for rel_mhz in -span..=span {
            let rf_mhz = center_mhz + rel_mhz;
            let ism_idx = rf_mhz - base_mhz;
            if !(0..ISM_BINS as i32).contains(&ism_idx) {
                continue;
            }
            let signed_bin = if rel_mhz >= 0 {
                (rel_mhz * 16 + 2) / 5
            } else {
                (rel_mhz * 16 - 2) / 5
            };
            let center_bin = signed_bin.rem_euclid(256) as usize;
            let mut ch_pwr = 0u64;
            for off in [255usize, 0, 1] {
                let b = (center_bin + off) & 255;
                let v = if b == 0 {
                    u64::midpoint(bin_acc[1], bin_acc[255])
                } else {
                    bin_acc[b]
                };
                ch_pwr = ch_pwr.saturating_add(v);
            }
            let avg_pwr = (ch_pwr / denom).max(1);
            let db_q4 = power_to_db_q4(avg_pwr, 0);
            let idx = ism_idx as usize;
            if self.frames[idx] == 0 {
                self.power_db_q4[idx] = db_q4;
            } else {
                self.power_db_q4[idx] =
                    ((i32::from(self.power_db_q4[idx]) + i32::from(db_q4)) / 2) as i16;
            }
            self.frames[idx] = self.frames[idx].saturating_add(num_blocks as u16);
        }
    }

    /// Processes a single `80.0 MS/s` packed `iq10` capture tuned to `lo_khz`
    /// (e.g., `2_441_000` kHz for a single-shot full-band 2.4 GHz ISM sweep
    /// without PLL retuning) using Hann-windowed 256-point BFP FFTs via `accel`.
    pub fn accumulate_capture_80m_iq10_with<A: crate::DspAccel>(
        &mut self,
        accel: A,
        lo_khz: u32,
        half_span_mhz: i32,
        words: &[u32],
        fft_buf: &mut [Complex32; 256],
    ) {
        let num_blocks = words.len() / 256;
        if num_blocks == 0 {
            return;
        }
        let mut bin_acc = [0u64; 256];

        for blk in words.chunks_exact(256) {
            if let Ok(arr) = <&[u32; 256]>::try_from(blk) {
                accel.fft256_power_iq10_block(arr, fft_buf, &mut bin_acc);
            }
        }
        self.apply_bin_acc_80m(lo_khz, half_span_mhz, num_blocks, &bin_acc);
    }

    /// Returns the `1 MHz` bin index (`0..83`, i.e. `2400 + idx` MHz) with the
    /// lowest average power in `[min_bin..=max_bin]`, along with its `Q4` dB level.
    #[must_use]
    pub fn quietest_bin(&self, min_bin: usize, max_bin: usize) -> (usize, i16) {
        let lo = min_bin.min(ISM_BINS - 1);
        let hi = max_bin.min(ISM_BINS - 1);
        let mut best_i = lo;
        let mut best_p = i16::MAX;
        for i in lo..=hi {
            if self.frames[i] > 0 && self.power_db_q4[i] < best_p {
                best_p = self.power_db_q4[i];
                best_i = i;
            }
        }
        (best_i, best_p)
    }

    /// Returns the `1 MHz` bin index (`0..83`) with the highest average power,
    /// along with its `Q4` dB level.
    #[must_use]
    pub fn busiest_bin(&self) -> (usize, i16) {
        let mut peak_i = 0usize;
        let mut peak_p = i16::MIN;
        for i in 0..ISM_BINS {
            if self.frames[i] > 0 && self.power_db_q4[i] > peak_p {
                peak_p = self.power_db_q4[i];
                peak_i = i;
            }
        }
        (peak_i, peak_p)
    }

    /// Picks the cleanest 1 MHz bin using a sliding `(2 * half_bw + 1)` MHz window
    /// (e.g., `half_bw = 1` for a 3 MHz clear channel), returning
    /// `(bin_idx, worst_db_q4_in_window)`.
    #[must_use]
    pub fn best_clear_channel(&self, half_bw_mhz: usize) -> (usize, i16) {
        let lo = half_bw_mhz.min(ISM_BINS - 1);
        let hi = (ISM_BINS - 1).saturating_sub(half_bw_mhz);
        let mut best_i = lo;
        let mut best_worst = i16::MAX;
        for c in lo..=hi {
            let mut worst = i16::MIN;
            let mut valid = true;
            for i in (c - half_bw_mhz)..=(c + half_bw_mhz) {
                if self.frames[i] == 0 {
                    valid = false;
                    break;
                }
                worst = worst.max(self.power_db_q4[i]);
            }
            if valid && worst < best_worst {
                best_worst = worst;
                best_i = c;
            }
        }
        (best_i, best_worst)
    }
}

impl Default for Spectrum83 {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fft::SIN256_Q15;

    #[test]
    fn spectrum83_detects_2424mhz_tone_across_full_ism_sweep() {
        let mut spec = Spectrum83::new();
        let mut fft_buf = [Complex32::ZERO; 64];
        let mut cap = [0u32; 512];

        for &lo_khz in &ISM_SCAN_HOPS_KHZ {
            let mut rng = lo_khz ^ 0xA5A5_5A5A;
            for (n, slot) in cap.iter_mut().enumerate() {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let mut re = ((rng >> 29) as i16) - 4;
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let mut im = ((rng >> 29) as i16) - 4;
                let diff_mhz = 2_424i32 - (lo_khz / 1_000) as i32;
                if diff_mhz.abs() <= 6 {
                    let phase = ((n as i32) * diff_mhz * 16).rem_euclid(256) as usize;
                    re += SIN256_Q15[(phase + 64) & 255] >> 8;
                    im += SIN256_Q15[phase] >> 8;
                }
                *slot = Sample::new(re, im).to_esp_iq10();
            }
            spec.accumulate_capture_iq10(lo_khz, &cap, &mut fft_buf);
        }

        for (b, &cnt) in spec.frames.iter().enumerate() {
            assert!(cnt > 0, "bin {b} unpopulated");
        }
        let (peak_bin, peak_q4) = spec.busiest_bin();
        let (quiet_bin, quiet_q4) = spec.quietest_bin(0, ISM_BINS - 1);
        assert_eq!(peak_bin, 24, "expected peak at 2424 MHz (bin 24)");
        assert!(
            peak_q4 - quiet_q4 >= 20 * 16,
            "expected >= 20 dB SNR contrast, got peak={peak_q4} quiet={quiet_q4} (quiet_bin={quiet_bin})"
        );
    }

    #[test]
    fn spectrum83_80msps_single_shot_detects_2475mhz_tone_zero_hops() {
        let mut spec = Spectrum83::new();
        let mut fft_buf = [Complex32::ZERO; 256];
        let mut cap = [0u32; 1_024];
        let mut rng = 0x51A7_8080u32;
        for (n, slot) in cap.iter_mut().enumerate() {
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let mut re = ((rng >> 29) as i16) - 4;
            rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let mut im = ((rng >> 29) as i16) - 4;
            // +34 MHz above 2441 MHz at 80 MS/s: phase_256 = n * 34 * 256 / 80 = n * 544 / 5.
            let phase = (((n as i32) * 544 + 2) / 5).rem_euclid(256) as usize;
            re += SIN256_Q15[(phase + 64) & 255] >> 8;
            im += SIN256_Q15[phase] >> 8;
            *slot = Sample::new(re, im).to_esp_iq10();
        }
        spec.accumulate_capture_80m_iq10_with(crate::ScalarDsp, 2_441_000, 39, &cap, &mut fft_buf);
        let (peak_bin, peak_q4) = spec.busiest_bin();
        let (quiet_bin, quiet_q4) = spec.quietest_bin(2, 80);
        assert_eq!(peak_bin, 75, "expected peak at 2475 MHz (bin 75)");
        assert!(
            peak_q4 - quiet_q4 >= 20 * 16,
            "expected >= 20 dB contrast, got peak={peak_q4} quiet={quiet_q4} (quiet={quiet_bin})"
        );
    }
}
