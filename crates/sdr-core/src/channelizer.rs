//! Wideband multi-channel digital downconverter ([`DdcChannel`]) and FFT spectral energy
//! router ([`spectral_router_64`]) for simultaneous multi-protocol SDR reception (`#![no_std]`,
//! `#![forbid(unsafe_code)]`, zero-heap, zero-float).
//!
//! Allows a single fixed-LO wideband receiver (e.g., `16 MS/s` covering `±8 MHz`) to
//! simultaneously extract and demodulate multiple independent protocols/channels from the
//! exact same IQ capture without retuning or time-slicing.

use crate::accel::DspAccel;
use crate::fft::Complex32;
use crate::sample::Sample;

/// Stateful Digital Downconverter + 4-tap moving-average channel low-pass filter.
///
/// Shifts a `16 MS/s` (or arbitrary `rx_rate_hz`) wideband `iq10` stream by `-offset_khz`
/// into baseband (`0 Hz`) with `> 15 dB` out-of-channel rejection so any standard
/// baseband [`crate::BurstRxModem`] or [`crate::StreamingRxModem`] can decode it untouched.
#[derive(Clone, Copy, Debug)]
pub struct DdcChannel {
    /// Center frequency offset from receiver LO in kHz (e.g. `-5_000`, `0`, `+5_000`).
    pub offset_khz: i32,
    nco_step: i32,
    phase: u32,
    lpf_state: [(i16, i16); 3],
}

impl DdcChannel {
    /// Creates a new DDC channel tuned to `offset_khz` relative to the hardware LO
    /// at sample rate `rx_rate_hz` (e.g., `16_000_000`).
    #[must_use]
    pub const fn new(offset_khz: i32, rx_rate_hz: u32) -> Self {
        let num = (offset_khz as i64) * 1_000 * (1i64 << 32);
        let nco_step = if rx_rate_hz == 0 {
            0
        } else {
            (num / (rx_rate_hz as i64)) as i32
        };
        Self {
            offset_khz,
            nco_step,
            phase: 0,
            lpf_state: [(0, 0); 3],
        }
    }

    /// Resets NCO phase and LPF delay line at the start of an isolated wideband burst.
    pub fn reset(&mut self) {
        self.phase = 0;
        self.lpf_state = [(0, 0); 3];
    }

    /// Frequency-shifts and low-pass-filters `wideband_iq10` into `out_iq10` using `accel`.
    ///
    /// When `offset_khz == 0`, applies the 4-tap baseband LPF with zero NCO rotation (or
    /// copies cleanly when `nco_step == 0`). Returns words written.
    #[inline]
    pub fn process_iq10<A: DspAccel>(
        &mut self,
        accel: A,
        wideband_iq10: &[u32],
        out_iq10: &mut [u32],
    ) -> usize {
        accel.ddc_shift_lpf4_iq10(
            wideband_iq10,
            self.nco_step,
            &mut self.phase,
            &mut self.lpf_state,
            out_iq10,
        )
    }
}

/// Computes a 64-pt BFP FFT spectral snapshot over `words[..64]` (at `16 MS/s`, each bin
/// is `250 kHz`, spanning `-8 MHz..+7.75 MHz`), writes per-bin squared magnitude into
/// `bin_pwr`, and returns the mean non-DC bin power so a multi-channel receiver can
/// quickly detect which sub-channels contain active bursts.
pub fn spectral_router_64<A: DspAccel>(accel: A, words: &[u32], bin_pwr: &mut [u64; 64]) -> u64 {
    if words.len() < 64 {
        bin_pwr.fill(0);
        return 1;
    }
    let mut sum_i = 0i32;
    let mut sum_q = 0i32;
    let mut fft = [Complex32::ZERO; 64];
    for (slot, &w) in fft.iter_mut().zip(&words[..64]) {
        let s = Sample::from_esp_iq10(w);
        sum_i += i32::from(s.re);
        sum_q += i32::from(s.im);
        *slot = Complex32::new(i32::from(s.re), i32::from(s.im));
    }
    let dc_i = sum_i >> 6;
    let dc_q = sum_q >> 6;
    for slot in &mut fft {
        slot.re -= dc_i;
        slot.im -= dc_q;
    }
    let _exp = accel.fft_bfp(&mut fft);
    let mut total = 0u64;
    for (dst, &c) in bin_pwr.iter_mut().zip(&fft) {
        let p = c.mag_sq();
        *dst = p;
        total = total.saturating_add(p);
    }
    // Average bin power (skipping DC bin 0).
    (total.saturating_sub(bin_pwr[0]) / 63).max(1)
}

/// Returns the peak spectral power inside `[offset_khz - half_bw_khz ..= offset_khz + half_bw_khz]`
/// from a `16 MS/s` 64-pt FFT spectrum (`250 kHz/bin`) computed by [`spectral_router_64`].
#[must_use]
pub fn channel_band_peak_64(bin_pwr: &[u64; 64], offset_khz: i32, half_bw_khz: i32) -> u64 {
    let center_bin = (offset_khz + if offset_khz >= 0 { 125 } else { -125 }) / 250;
    let radius = (half_bw_khz.max(250) + 125) / 250;
    let mut peak = 0u64;
    let mut b = center_bin - radius;
    while b <= center_bin + radius {
        let idx = b.rem_euclid(64) as usize;
        // Skip bin 0 when measuring off-DC channels to ignore Zero-IF LO leakage.
        if (idx != 0 || offset_khz == 0) && bin_pwr[idx] > peak {
            peak = bin_pwr[idx];
        }
        b += 1;
    }
    peak
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::accel::ScalarDsp;
    use crate::fft::SIN256_Q15;

    #[test]
    fn simultaneous_dual_channel_separation_and_spectral_router() {
        // Synthesize one wideband 16 MS/s capture containing two simultaneous signals:
        // Ch A at -5 MHz (bin -20 = 44) and Ch B at +5 MHz (bin +20 = 20),
        // while 0 MHz and -3 MHz are silent.
        let mut wb = [0u32; 256];
        for (n, slot) in wb.iter_mut().enumerate() {
            // -5 MHz @ 16 MS/s -> -5/16 turn/sample = -80/256 turn/sample
            let ph_a = ((-(n as i32) * 80) & 255) as usize;
            // +5 MHz @ 16 MS/s -> +80/256 turn/sample
            let ph_b = (n * 80) & 255;
            let re = ((i32::from(SIN256_Q15[(ph_a + 64) & 255]) * 160) >> 15)
                + ((i32::from(SIN256_Q15[(ph_b + 64) & 255]) * 160) >> 15);
            let im = ((i32::from(SIN256_Q15[ph_a]) * 160) >> 15)
                + ((i32::from(SIN256_Q15[ph_b]) * 160) >> 15);
            *slot = Sample::new(re as i16, im as i16).to_esp_iq10();
        }

        let mut pwr = [0u64; 64];
        let avg = spectral_router_64(ScalarDsp, &wb, &mut pwr);
        let p_neg5 = channel_band_peak_64(&pwr, -5_000, 750);
        let p_pos5 = channel_band_peak_64(&pwr, 5_000, 750);
        let p_zero = channel_band_peak_64(&pwr, 0, 750);
        assert!(
            p_neg5 > avg * 10,
            "-5 MHz channel should be strongly active"
        );
        assert!(
            p_pos5 > avg * 10,
            "+5 MHz channel should be strongly active"
        );
        assert!(p_zero < avg, "0 MHz channel should be quiet");

        // Downconvert -5 MHz and +5 MHz independently from the same capture.
        let mut ch_a = DdcChannel::new(-5_000, 16_000_000);
        let mut ch_b = DdcChannel::new(5_000, 16_000_000);
        let mut out_a = [0u32; 256];
        let mut out_b = [0u32; 256];
        ch_a.process_iq10(ScalarDsp, &wb, &mut out_a);
        ch_b.process_iq10(ScalarDsp, &wb, &mut out_b);

        let dc_re = |buf: &[u32]| -> i32 {
            let mut s = 0i32;
            for &w in &buf[16..] {
                s += i32::from(Sample::from_esp_iq10(w).re);
            }
            s / ((buf.len() - 16) as i32)
        };
        assert!(dc_re(&out_a) > 130, "Ch A DC recovery = {}", dc_re(&out_a));
        assert!(dc_re(&out_b) > 130, "Ch B DC recovery = {}", dc_re(&out_b));
    }
}
