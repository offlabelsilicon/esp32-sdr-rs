//! Coherent 64-pulse slow-time Micro-Doppler motion radar tracker.
//!
//! # Fast-Time vs. Slow-Time Axes
//!
//! A pulsed radar organizes received I/Q data into a 2D matrix:
//! - **Fast time** runs across the `256` samples inside a single Zadoff-Chu pulse (`62.5 ns`
//!   or `12.5 ns` spacing), resolving propagation delay / range taps in the CIR.
//! - **Slow time** runs across consecutive radar pulses spaced by `1 / prf_hz` (e.g. `10 ms`
//!   at `100 Hz` PRF), sampling how the complex phase of one fixed CIR tap evolves over time.
//!
//! # Static Clutter Cancellation & Velocity Scaling
//!
//! Stationary reflections (walls, furniture, direct-path leakage) have constant phase from
//! pulse to pulse and therefore sit at DC (`0 Hz`) along the slow-time axis. Subtracting the
//! 64-pulse complex mean before Hann windowing suppresses that static clutter so weaker moving
//! reflectors stand out cleanly in non-DC Doppler bins (`2..=62`).
//!
//! At `2.475 GHz`, the RF wavelength is `λ = c / f ≈ 12.12 cm`. Because a round-trip echo
//! changes path length by `2 * v * t`, the phase advances by one full cycle (`2*pi`) every
//! half-wavelength (`λ/2 ≈ 6.06 cm`) of radial displacement:
//! `v (cm/s) = f_d (Hz) * (λ/2) ≈ f_d * 6.06`.

use sdr_core::{Complex32, DspAccel, SIN256_Q15, ScalarDsp, power_to_db_q4};

/// Number of coherent slow-time pulses in the Micro-Doppler FFT bank.
pub const DOPPLER_PULSES: usize = 64;

/// Result of a 64-pulse coherent Micro-Doppler FFT analysis.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DopplerSummary {
    /// Dominant non-DC Doppler bin (`-31..=+31` signed bin index).
    pub peak_bin: i8,
    /// Dominant Doppler frequency in `dHz` (`0.1 Hz` units) for the configured `prf_hz`.
    pub peak_dhz: i32,
    /// Dominant radial velocity in `cm/s` at `2.475 GHz` (`λ/2 ≈ 6.06 cm`, `v = f_d * 6.06 cm/s`).
    pub velocity_cm_s: i32,
    /// Motion-to-clutter-noise ratio in `Q4 dB` (moving peak vs. average non-DC noise floor).
    pub motion_snr_db_q4: i16,
    /// `true` when the non-DC Doppler peak exceeds `motion_snr_db_q4 >= 128` (`+8 dB` threshold).
    pub motion_detected: bool,
}

/// Coherent 64-pulse slow-time Micro-Doppler motion radar tracker.
pub struct MicroDopplerTracker {
    ring: [Complex32; DOPPLER_PULSES],
    wr: usize,
    filled: usize,
}

impl MicroDopplerTracker {
    /// Creates an empty 64-pulse Micro-Doppler tracker.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ring: [Complex32::ZERO; DOPPLER_PULSES],
            wr: 0,
            filled: 0,
        }
    }

    /// Pushes one coherent CIR complex tap (e.g., `det.peak_tap` or a bistatic phase-referenced
    /// multipath tap) into the slow-time Doppler buffer.
    pub fn push_tap(&mut self, tap: Complex32) {
        self.ring[self.wr] = tap;
        self.wr = (self.wr + 1) & (DOPPLER_PULSES - 1);
        if self.filled < DOPPLER_PULSES {
            self.filled += 1;
        }
    }

    /// Returns `true` once 64 coherent pulses have been collected.
    #[must_use]
    pub const fn is_ready(&self) -> bool {
        self.filled >= DOPPLER_PULSES
    }

    /// Runs a Hann-windowed 64-point coherent Doppler FFT using `accel` and extracts the
    /// dominant moving-target Doppler frequency and radial velocity at `2.475 GHz`.
    pub fn analyze_with<A: DspAccel>(&self, accel: A, prf_hz: u32) -> DopplerSummary {
        if self.filled < DOPPLER_PULSES {
            return DopplerSummary::default();
        }
        // Unwrap ring in chronological order and compute the slow-time complex mean
        // (represents static clutter / direct-path DC offset).
        let mut buf = [Complex32::ZERO; DOPPLER_PULSES];
        let mut mean_re = 0i64;
        let mut mean_im = 0i64;
        for (i, slot) in buf.iter_mut().enumerate() {
            let s = self.ring[(self.wr + i) & (DOPPLER_PULSES - 1)];
            *slot = s;
            mean_re += i64::from(s.re);
            mean_im += i64::from(s.im);
        }
        let mr = (mean_re / (DOPPLER_PULSES as i64)) as i32;
        let mi = (mean_im / (DOPPLER_PULSES as i64)) as i32;

        // Subtract static clutter mean and apply a Hann window (`0.5 - 0.5*cos(2*pi*i/64)`)
        // to suppress spectral leakage from residual low-frequency drift.
        for (i, slot) in buf.iter_mut().enumerate() {
            let ph = (i << 2) & 255;
            let cos_q15 = i32::from(SIN256_Q15[(ph + 64) & 255]);
            let win_q15 = (32_767 - cos_q15) >> 1; // 0..32767
            let re = ((i64::from(slot.re - mr) * i64::from(win_q15)) >> 15) as i32;
            let im = ((i64::from(slot.im - mi) * i64::from(win_q15)) >> 15) as i32;
            *slot = Complex32::new(re, im);
        }

        let _exp = accel.fft_bfp(&mut buf);

        // Search non-DC moving bins `k in 2..=62` (skips static DC residual at bins 0 and ±1).
        let mut peak_k = 2usize;
        let mut peak_pwr = 0u64;
        let mut sum_pwr = 0u64;
        let mut cnt = 0u64;
        for (k, c) in buf.iter().enumerate() {
            if (2..=DOPPLER_PULSES - 2).contains(&k) {
                let p = c.mag_sq();
                sum_pwr = sum_pwr.saturating_add(p);
                cnt += 1;
                if p > peak_pwr {
                    peak_pwr = p;
                    peak_k = k;
                }
            }
        }
        let noise_avg = (sum_pwr.saturating_sub(peak_pwr) / cnt.saturating_sub(1).max(1)).max(1);
        let motion_snr_db_q4 =
            (power_to_db_q4(peak_pwr.max(1), 0) - power_to_db_q4(noise_avg, 0)).clamp(-160, 640);

        let signed_bin = if peak_k <= DOPPLER_PULSES / 2 {
            peak_k as i8
        } else {
            (peak_k as i32 - DOPPLER_PULSES as i32) as i8
        };
        // Doppler frequency in 0.1 Hz = signed_bin * prf_hz * 10 / 64.
        let peak_dhz = (i32::from(signed_bin) * (prf_hz as i32) * 10) / (DOPPLER_PULSES as i32);
        // At 2.475 GHz, λ/2 ≈ 6.06 cm -> v (cm/s) = f_d (Hz) * 6.06 = peak_dhz * 606 / 1000.
        let velocity_cm_s = (peak_dhz * 606) / 1_000;

        DopplerSummary {
            peak_bin: signed_bin,
            peak_dhz,
            velocity_cm_s,
            motion_snr_db_q4,
            motion_detected: motion_snr_db_q4 >= 128, // +8 dB above floor
        }
    }

    /// Convenience scalar wrapper for [`Self::analyze_with`].
    #[must_use]
    pub fn analyze(&self, prf_hz: u32) -> DopplerSummary {
        self.analyze_with(ScalarDsp, prf_hz)
    }
}

impl Default for MicroDopplerTracker {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn micro_doppler_detects_moving_target_over_static_clutter() {
        let mut tracker = MicroDopplerTracker::new();
        // Inject strong static clutter (5000, -3000) + weaker moving target rotating at +7 bins
        // (at 100 Hz PRF, +7/64 * 100 = +10.9 Hz -> +66 cm/s).
        for n in 0..DOPPLER_PULSES {
            let ph = (n * 7 * 4) & 255;
            let mr = (i32::from(SIN256_Q15[(ph + 64) & 255]) * 400) >> 15;
            let mi = (i32::from(SIN256_Q15[ph]) * 400) >> 15;
            tracker.push_tap(Complex32::new(5_000 + mr, -3_000 + mi));
        }
        let s = tracker.analyze(100);
        assert_eq!(s.peak_bin, 7);
        assert!(s.motion_detected);
        assert!(
            s.motion_snr_db_q4 >= 240,
            "expected >= 15 dB motion SNR, got {}",
            s.motion_snr_db_q4
        );
        assert!(
            (s.velocity_cm_s - 66).abs() <= 2,
            "got {} cm/s",
            s.velocity_cm_s
        );
    }
}
