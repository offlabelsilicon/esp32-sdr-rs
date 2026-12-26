//! Frequency-domain Zadoff-Chu Channel Impulse Response (CIR) matched filtering,
//! sub-sample peak interpolation, and bistatic phase-referenced multipath extraction.

use sdr_core::{Complex32, DspAccel, Sample, power_to_db_q4};

use crate::zc::{ZC_CP, ZC_N, ZC256_CONJ_FFT_Q15};

/// Integer square root (`floor(sqrt(x))`) using pure integer shifts (zero float).
#[must_use]
#[inline]
pub fn isqrt_u64(x: u64) -> u32 {
    if x == 0 {
        return 0;
    }
    let mut op = x;
    let mut res = 0u64;
    let mut one = 1u64 << (x.ilog2() & !1);
    while one != 0 {
        if op >= res + one {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }
    res as u32
}

/// Phase-coherent sub-sample peak offset in `Q8` (`[-128..+127]` = `[-0.5..+0.5)` samples)
/// for a Zadoff-Chu matched-filter peak `(c_prev, c_0, c_next)`.
///
/// # Algorithm
///
/// Rather than taking magnitudes (which require square roots and lose sign information across
/// phase inversions), we project each neighbor onto the complex conjugate of the peak tap
/// `conj(c_0)`:
/// - `y0 = |c_0|^2`
/// - `ym = Re(c_prev * conj(c_0))`
/// - `yp = Re(c_next * conj(c_0))`
///
/// Two regimes occur depending on analog bandwidth vs. sample rate:
/// 1. **Oversampled main lobe (`ym > 0.25 * y0 && yp > 0.25 * y0`)**: e.g., a `40 MHz`
///    analog-filtered pulse sampled at `80 MS/s` spans multiple samples around its peak.
///    A continuous 3-point parabola `d = (yp - ym) / (2 * (2*y0 - ym - yp))` fits the
///    rounded peak smoothly with no discontinuity at `d = 0`.
/// 2. **Full-Nyquist `sinc(x)` main lobe (otherwise)**: e.g., at `16 MS/s` the pulse is
///    nearly one sample wide, so one neighbor is small or negative. For an ideal `sinc`
///    peak shifted by `d in [0, 0.5]`, `sinc(1 - d) / sinc(d) = d / (1 - d)`, which solves
///    directly to `d = yp / (y0 + yp)` (or `-ym / (y0 + ym)` when the peak leans left).
#[must_use]
#[inline]
pub fn sinc_offset_q8(c_prev: Complex32, c_0: Complex32, c_next: Complex32) -> i16 {
    let y0 = i64::from(c_0.re) * i64::from(c_0.re) + i64::from(c_0.im) * i64::from(c_0.im);
    if y0 == 0 {
        return 0;
    }
    let ym = i64::from(c_prev.re) * i64::from(c_0.re) + i64::from(c_prev.im) * i64::from(c_0.im);
    let yp = i64::from(c_next.re) * i64::from(c_0.re) + i64::from(c_next.im) * i64::from(c_0.im);
    // Switch to continuous 3-point parabolic interpolation when both neighbors exceed 25% of
    // peak power (indicating an oversampled main lobe rather than a single-bin sinc peak).
    let d_q8 = if ym * 4 > y0 && yp * 4 > y0 {
        let denom = 2 * (2 * y0 - ym - yp);
        if denom > 0 {
            (256 * (yp - ym)) / denom
        } else {
            0
        }
    } else if yp >= ym && yp > 0 {
        (256 * yp) / (y0 + yp)
    } else if ym > yp && ym > 0 {
        -((256 * ym) / (y0 + ym))
    } else {
        0
    };
    d_q8.clamp(-128, 127) as i16
}

/// Output of a single 256-tap Zadoff-Chu matched-filter CIR correlation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CirPeak {
    /// Dominant peak lag bin (`0..256`) within the correlated 256-sample window.
    pub peak_bin: u16,
    /// Sub-sample offset in `Q8` (`[-128..+127]` -> `0.244 ns`/LSB at `16 MS/s`).
    pub frac_q8: i16,
    /// Peak-to-average-sidelobe ratio in `Q4 dB` (`1/16 dB`).
    pub psr_db_q4: i16,
    /// Complex value of the dominant CIR tap (preserves RF carrier phase for Doppler).
    pub peak_tap: Complex32,
    /// Block-floating-point shift exponent of the CIR buffer.
    pub exp: u8,
}

/// Zero-heap caller-owned scratch for [`correlate_zc256_with`] and [`detect_radar_frame_with`].
pub struct RadarScratch {
    /// Working 256-pt frequency/CIR complex buffer (`2 KiB`).
    pub cir: [Complex32; ZC_N],
    /// Secondary 256-pt buffer for Pulse 1 cyclic-shift telemetry decoding (`2 KiB`).
    pub cir1: [Complex32; ZC_N],
}

impl RadarScratch {
    /// Creates zero-initialized radar correlation scratch suitable for a `static`.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            cir: [Complex32::ZERO; ZC_N],
            cir1: [Complex32::ZERO; ZC_N],
        }
    }
}

impl Default for RadarScratch {
    fn default() -> Self {
        Self::new()
    }
}

/// Correlates a 256-sample slice of packed `iq10` words against [`crate::ZC256_Q15`]
/// using [`DspAccel::correlate_fft256_iq10`] (FFT + conjugate multiply + IFFT).
///
/// The full 256-tap complex CIR is written to `cir_out[0..256]`.
pub fn correlate_zc256_with<A: DspAccel>(
    accel: A,
    words: &[u32],
    dc_i: i32,
    dc_q: i32,
    cir_out: &mut [Complex32; ZC_N],
) -> CirPeak {
    debug_assert!(words.len() >= ZC_N);
    let Ok(words_256) = <&[u32; ZC_N]>::try_from(&words[..ZC_N]) else {
        return CirPeak::default();
    };
    let (exp, peak_bin, peak_mag_sq, total_mag_sq) =
        accel.correlate_fft256_iq10(words_256, dc_i, dc_q, &ZC256_CONJ_FFT_Q15, cir_out);

    let mut excl = 0u64;
    for d in [ZC_N - 2, ZC_N - 1, 0, 1, 2] {
        excl = excl.saturating_add(cir_out[(peak_bin + d) & (ZC_N - 1)].mag_sq());
    }
    let avg_noise = (total_mag_sq.saturating_sub(excl) / ((ZC_N - 5) as u64)).max(1);
    let psr_db_q4 =
        (power_to_db_q4(peak_mag_sq.max(1), 0) - power_to_db_q4(avg_noise, 0)).clamp(-160, 640);

    let c_prev = cir_out[(peak_bin + ZC_N - 1) & (ZC_N - 1)];
    let c_0 = cir_out[peak_bin];
    let c_next = cir_out[(peak_bin + 1) & (ZC_N - 1)];
    let frac_q8 = sinc_offset_q8(c_prev, c_0, c_next);

    CirPeak {
        peak_bin: peak_bin as u16,
        frac_q8,
        psr_db_q4,
        peak_tap: cir_out[peak_bin],
        exp,
    }
}

/// Decoded dual-pulse Zadoff-Chu radar burst measurement.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RadarDetection {
    /// Integer sample offset of Pulse 0 start within the input `words` slice.
    pub sample_offset: usize,
    /// Sub-sample offset in `Q8` (`[-128..+127]`, `0.244 ns`/LSB at `16 MS/s`).
    pub frac_q8: i16,
    /// Encoded 8-bit cyclic-shift telemetry byte recovered from Pulse 1 (`0..=255`).
    pub telemetry_byte: u8,
    /// Pulse 0 peak-to-sidelobe ratio in `Q4 dB`.
    pub psr_db_q4: i16,
    /// Pulse 1 peak-to-sidelobe ratio in `Q4 dB`.
    pub psr1_db_q4: i16,
    /// Complex value of the dominant CIR tap (carrier-phase coherent for LO CFO tracking).
    pub peak_tap: Complex32,
    /// Direct-path phase-referenced multipath tap (`sum_{k=1..=3} cir[p+k] * conj(cir[p]) / |cir[p]|`),
    /// cancelling shared inter-board LO CFO and phase drift for `16 MS/s` bistatic Doppler.
    pub mp_tap_ref: Complex32,
    /// Wideband (`80 MS/s`, `40 MHz` filter) phase-referenced multipath tap (`sum_{k=5..=8}`)
    /// sitting outside the `40 MHz` analog main lobe (`62.5..100 ns` physical excess delay).
    pub mp_tap_ref_wide: Complex32,
    /// Relative multipath delay profile (`16` taps starting at `peak_bin - 2`, scaled `0..=255`).
    pub cir_profile_16: [u8; 16],
}

#[inline]
fn block_energy_strided(words: &[u32], dc_i: i32, dc_q: i32) -> u32 {
    // 8 strided samples out of 32 (4-sample stride = 250 ns at 16 MS/s): scans 16k-sample
    // windows 4x faster while still sampling 144 points across a 576-sample dual-pulse frame.
    let mut e = 0u32;
    let mut i = 0usize;
    while i < 32 {
        let s = Sample::from_esp_iq10(words[i]);
        let re = i32::from(s.re) - dc_i;
        let im = i32::from(s.im) - dc_q;
        e = e.saturating_add((re * re + im * im) as u32);
        i += 4;
    }
    e
}

fn find_burst_onset(words: &[u32]) -> Option<(i32, i32, usize)> {
    let step = (words.len() >> 6).max(1);
    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut cnt = 0i32;
    let mut idx = 0usize;
    while cnt < 64 && idx < words.len() {
        let s = Sample::from_esp_iq10(words[idx]);
        sum_i += i32::from(s.re);
        sum_q += i32::from(s.im);
        cnt += 1;
        idx += step;
    }
    let dc_i = sum_i / cnt.max(1);
    let dc_q = sum_q / cnt.max(1);

    let mut max_blk_pwr = 0u32;
    let mut blk_pos = 0usize;
    let mut p = 0usize;
    while p + 32 <= words.len() {
        let e = block_energy_strided(&words[p..p + 32], dc_i, dc_q);
        if e > max_blk_pwr {
            max_blk_pwr = e;
            blk_pos = p;
        }
        p += 32;
    }
    if max_blk_pwr < 1_024 {
        return None;
    }

    // Scan forward from start to `blk_pos` for the leading edge (>= 1/8 of peak energy),
    // avoiding false triggers on internal amplitude dips inside analog-filtered ZC pulses.
    let mut onset = blk_pos;
    let mut q = 0usize;
    while q <= blk_pos {
        if block_energy_strided(&words[q..q + 32], dc_i, dc_q) * 8 >= max_blk_pwr {
            onset = q;
            break;
        }
        q += 32;
    }
    Some((dc_i, dc_q, onset))
}

/// Extracts the 16-tap normalized CIR delay profile and bistatic phase-referenced multipath taps.
///
/// # Bistatic Reference-Channel Phase Subtraction
///
/// When TX and RX run on separate boards, their independent crystals introduce carrier frequency
/// offset (CFO) and phase drift that rotate every CIR tap by a common phase `exp(j * phi_LO)`.
/// Multiplying each delayed multipath tap `cir[p + k]` by `conj(cir[p]) / |cir[p]|` removes that
/// shared `phi_LO` rotation, leaving only the excess-path phase change caused by moving targets:
/// - `k = 1..=3` (`mp_tap_ref`): at `16 MS/s` (`62.5 ns`/tap), the direct-path peak is ~1 tap
///   wide, so taps `+1..=+3` (`62.5..187.5 ns` excess delay) capture nearby room reflections.
/// - `k = 5..=8` (`mp_tap_ref_wide`): at `80 MS/s` (`12.5 ns`/tap) behind the `40 MHz` analog
///   filter, the direct-path main lobe spills across taps `+1..=+4`; starting at `k = 5`
///   (`62.5..100 ns` excess delay) isolates genuine multipath cleanly outside direct-path leakage.
fn extract_cir_metrics(
    cir: &[Complex32; ZC_N],
    pk_b: usize,
    peak_tap: Complex32,
) -> (Complex32, Complex32, [u8; 16]) {
    let pk_mag = isqrt_u64(peak_tap.mag_sq()).max(1);
    let mut cir_profile_16 = [0u8; 16];
    for (i, slot) in cir_profile_16.iter_mut().enumerate() {
        let bin = (pk_b + ZC_N - 2 + i) & (ZC_N - 1);
        let m = isqrt_u64(cir[bin].mag_sq());
        *slot = ((u64::from(m) * 255) / u64::from(pk_mag)).min(255) as u8;
    }

    let p0_re = i64::from(peak_tap.re);
    let p0_im = i64::from(peak_tap.im);
    let p0_norm = i64::from(pk_mag).max(1);
    let sum_ref = |lo: usize, hi: usize| -> Complex32 {
        let mut mr = 0i64;
        let mut mi = 0i64;
        for off in lo..=hi {
            let t = cir[(pk_b + off) & (ZC_N - 1)];
            let tr = i64::from(t.re);
            let ti = i64::from(t.im);
            mr += (tr * p0_re + ti * p0_im) / p0_norm;
            mi += (ti * p0_re - tr * p0_im) / p0_norm;
        }
        Complex32::new(
            mr.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32,
            mi.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32,
        )
    };
    (sum_ref(1, 3), sum_ref(5, 8), cir_profile_16)
}

/// Resolves the `mod ZC_N` circular-correlation ambiguity between `cand = w0_start + peak_bin`
/// and `cand - ZC_N` by comparing strided IQ energy across both 256-sample intervals.
#[inline]
fn resolve_zc256_start(
    words: &[u32],
    dc_i: i32,
    dc_q: i32,
    w0_start: usize,
    peak_bin: usize,
) -> usize {
    let cand = w0_start + peak_bin;
    if cand < ZC_N {
        return cand;
    }
    let alt = cand - ZC_N;
    let span_energy = |start: usize| -> u64 {
        if start + ZC_N > words.len() {
            return 0;
        }
        let mut e = 0u64;
        let mut i = 0usize;
        while i < ZC_N {
            let s = Sample::from_esp_iq10(words[start + i]);
            let re = i64::from(i32::from(s.re) - dc_i);
            let im = i64::from(i32::from(s.im) - dc_q);
            e = e.saturating_add((re * re + im * im) as u64);
            i += 16;
        }
        e
    };
    if span_energy(alt) > span_energy(cand) {
        alt
    } else {
        cand
    }
}

/// Searches a captured `iq10` burst for a dual-pulse Zadoff-Chu radar frame,
/// returning sub-sample arrival timing, 8-bit cyclic-shift telemetry, complex CIR tap,
/// and 16-tap delay profile (`62.5 ns`/tap at `16 MS/s`, `12.5 ns`/tap at `80 MS/s`).
pub fn detect_radar_frame_with<A: DspAccel>(
    accel: A,
    words: &[u32],
    min_psr_db_q4: i16,
    scratch: &mut RadarScratch,
) -> Option<RadarDetection> {
    if words.len() < ZC_N * 2 + ZC_CP {
        return None;
    }

    let (dc_i, dc_q, onset) = find_burst_onset(words)?;

    // Center the 256-sample correlation window inside `[onset + 16 .. onset + 272]`, which
    // spans one full cyclic period of Pulse 0 (CP=32 + Body=256 = 288 samples).
    let w0_start = (onset + 16).min(words.len() - ZC_N);
    let p0 = correlate_zc256_with(accel, &words[w0_start..], dc_i, dc_q, &mut scratch.cir);
    if p0.psr_db_q4 < min_psr_db_q4 {
        return None;
    }

    let pulse0_start = resolve_zc256_start(words, dc_i, dc_q, w0_start, usize::from(p0.peak_bin));

    // Because `w0_start = onset + 16` lies inside Pulse 0's 32-sample cyclic prefix, `p0`
    // is already circularly complete with no CP edge leakage (saving a second 256-pt FFT).
    let (mp_tap_ref, mp_tap_ref_wide, cir_profile_16) =
        extract_cir_metrics(&scratch.cir, usize::from(p0.peak_bin), p0.peak_tap);

    let p1_start = pulse0_start + ZC_N + ZC_CP;
    let (telemetry_byte, psr1_db_q4) = if p1_start + ZC_N <= words.len() {
        let p1 = correlate_zc256_with(accel, &words[p1_start..], dc_i, dc_q, &mut scratch.cir1);
        ((p1.peak_bin & 0xFF) as u8, p1.psr_db_q4)
    } else {
        (0, 0)
    };

    Some(RadarDetection {
        sample_offset: pulse0_start,
        frac_q8: p0.frac_q8,
        telemetry_byte,
        psr_db_q4: p0.psr_db_q4,
        psr1_db_q4,
        peak_tap: p0.peak_tap,
        mp_tap_ref,
        mp_tap_ref_wide,
        cir_profile_16,
    })
}

/// Single-FFT responder-side Pulse 0 detector: because `w0_start = onset + 16` lies
/// inside Pulse 0's cyclic prefix, one circular 256-pt ZC correlation plus energy
/// `mod-256` disambiguation recovers exact sample timing and `frac_q8`.
pub fn detect_radar_pulse0_with<A: DspAccel>(
    accel: A,
    words: &[u32],
    min_psr_db_q4: i16,
    scratch: &mut RadarScratch,
) -> Option<(usize, i16, i16)> {
    if words.len() < ZC_N + ZC_CP {
        return None;
    }
    let (dc_i, dc_q, onset) = find_burst_onset(words)?;
    let w0_start = (onset + 16).min(words.len() - ZC_N);
    let p0 = correlate_zc256_with(accel, &words[w0_start..], dc_i, dc_q, &mut scratch.cir);
    if p0.psr_db_q4 < min_psr_db_q4 {
        return None;
    }
    let pulse0_start = resolve_zc256_start(words, dc_i, dc_q, w0_start, usize::from(p0.peak_bin));
    Some((pulse0_start, p0.frac_q8, p0.psr_db_q4))
}

#[cfg(test)]
mod tests {
    use sdr_core::ScalarDsp;

    use super::*;
    use crate::zc::{RADAR_FRAME_DAC_40M, ZC256_Q15, build_radar_frame_dac_40m};

    /// Simulates a fractional-sample delay (`delay_q8` in 1/256 of a 16 MS/s sample)
    /// when resampling 40 MS/s DAC words down to 16 MS/s RX `iq10` words.
    fn channel_40m_to_16m_frac(
        dac_40m: &[u32],
        pre_pad: usize,
        delay_q8: usize,
        out_rx: &mut [u32],
    ) {
        out_rx.fill(Sample::ZERO.to_esp_iq10());
        for (i, slot) in out_rx.iter_mut().enumerate().skip(pre_pad) {
            // Exact 40 MS/s fractional position: ((i - pre_pad)*256 - delay_q8) * 5 / 2
            let rx_q8 = ((i - pre_pad) * 256) as i64 - (delay_q8 as i64);
            if rx_q8 < 0 {
                continue;
            }
            let tx_q8 = (rx_q8 * 5) / 2;
            let idx = (tx_q8 >> 8) as usize;
            let frac = (tx_q8 & 255) as i32;
            if idx + 1 >= dac_40m.len() {
                break;
            }
            let s0 = Sample::from_esp_dac_iq10(dac_40m[idx]);
            let s1 = Sample::from_esp_dac_iq10(dac_40m[idx + 1]);
            let re = (i32::from(s0.re) * (256 - frac) + i32::from(s1.re) * frac + 128) >> 8;
            let im = (i32::from(s0.im) * (256 - frac) + i32::from(s1.im) * frac + 128) >> 8;
            *slot = Sample::new(re as i16, im as i16).to_esp_iq10();
        }
    }

    #[test]
    fn zc256_autocorrelation_is_ideal_cazac() {
        let mut words = [0u32; ZC_N];
        for (i, slot) in words.iter_mut().enumerate() {
            let s = ZC256_Q15[(i + ZC_N - 42) & (ZC_N - 1)];
            *slot = Sample::new(s.re >> 7, s.im >> 7).to_esp_iq10();
        }
        let mut scratch = RadarScratch::new();
        let pk = correlate_zc256_with(ScalarDsp, &words, 0, 0, &mut scratch.cir);
        assert_eq!(pk.peak_bin, 42);
        assert!(
            pk.psr_db_q4 >= 320, // >= 20 dB CAZAC PSR
            "expected PSR >= 20 dB, got {}.{} dB",
            pk.psr_db_q4 >> 4,
            ((pk.psr_db_q4 & 15) * 10) >> 4
        );
    }

    #[test]
    fn zc256_dual_pulse_telemetry_and_subsample_timing_roundtrip() {
        let mut dac = [0u32; RADAR_FRAME_DAC_40M];
        let mut rx = [0u32; 1_024];
        let mut scratch = RadarScratch::new();

        for &telem in &[0u8, 1, 73, 128, 219, 255] {
            let n = build_radar_frame_dac_40m(telem, 200, &mut dac);
            assert_eq!(n, RADAR_FRAME_DAC_40M);
            channel_40m_to_16m_frac(&dac, 128, 0, &mut rx);
            let det = detect_radar_frame_with(ScalarDsp, &rx, 160, &mut scratch)
                .expect("detect radar frame");
            assert_eq!(det.telemetry_byte, telem, "cyclic-shift telemetry mismatch");
            assert!(
                det.psr_db_q4 >= 240,
                "Pulse 0 PSR too low: {}",
                det.psr_db_q4
            );
            assert!(
                det.psr1_db_q4 >= 240,
                "Pulse 1 PSR too low: {}",
                det.psr1_db_q4
            );
            assert_eq!(det.sample_offset, 128 + 64);
        }

        // Verify phase-coherent sinc interpolation tracks sub-sample delays (0.25, 0.50, 0.75
        // samples) within <= 16/256 samples (<= 3.9 ns at 16 MS/s).
        let _ = build_radar_frame_dac_40m(128, 200, &mut dac);
        channel_40m_to_16m_frac(&dac, 128, 0, &mut rx);
        let d0 = detect_radar_frame_with(ScalarDsp, &rx, 160, &mut scratch).unwrap();
        let t0_q8 = (d0.sample_offset as i32) * 256 + i32::from(d0.frac_q8);

        for &shift_q8 in &[64usize, 128, 192] {
            channel_40m_to_16m_frac(&dac, 128, shift_q8, &mut rx);
            let d1 = detect_radar_frame_with(ScalarDsp, &rx, 160, &mut scratch).unwrap();
            let t1_q8 = (d1.sample_offset as i32) * 256 + i32::from(d1.frac_q8);
            let err_q8 = ((t1_q8 - t0_q8) - (shift_q8 as i32)).abs();
            assert!(
                err_q8 <= 16,
                "sub-sample interpolation error too high for shift={shift_q8}: delta={}",
                t1_q8 - t0_q8
            );
        }
    }
}
