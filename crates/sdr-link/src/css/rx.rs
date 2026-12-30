//! Streaming sub-noise CSS receiver (`SF7` / `SF8`) with preamble/SFD sync,
//! Dirichlet sub-bin CFO estimation, and `DspAccel` FFT/AES acceleration.

use sdr_core::{
    Complex32, DspAccel, RxMeta, SIN256_Q15, Sample, ScalarDsp, StreamingRxModem, power_to_db_q4,
};

use crate::css_common::decimator::CssDecimatorCore;
use crate::css_common::{parabolic_offset_q8, signed_mod};
use crate::frame::{LinkFrame, decode_frame_with, pn9_xor_seeded};

use super::encode::{unpack_header_len, unpack_wire_bytes};
use super::{CssProfile, CssSf, DEFAULT_CSS_RING_CHIPS, MAX_CSS_SYMS, MAX_CSS_WIRE_LEN};

/// Computes the exact Q15 reference chirp sample for `k in 0..M`, optionally
/// including a linear CFO derotation `-cfo_q8 * k / (M * 256)` in `1/256`-turn units.
#[inline]
fn ref_chirp_q15(sf: CssSf, k: usize, down: bool, cfo_q8: i32) -> (i32, i32) {
    let ki = k as i32;
    // Periodic base up-chirp `phi(k) = -0.5*k + k^2 / (2*M)` (`phi(M) == phi(0) mod 1`).
    let base_idx = match sf {
        CssSf::Sf7 => (-128 * ki + ki * ki) & 255,
        CssSf::Sf8 => ((-256 * ki + ki * ki) & 511) >> 1,
    };
    let base_signed = if down { -base_idx } else { base_idx };
    let idx = if cfo_q8 == 0 {
        (base_signed & 255) as usize
    } else {
        let derot = match sf {
            CssSf::Sf7 => -((cfo_q8 * ki + 64) >> 7),
            CssSf::Sf8 => -((cfo_q8 * ki + 128) >> 8),
        };
        ((base_signed + derot) & 255) as usize
    };
    let re = i32::from(SIN256_Q15[(idx + 64) & 255]);
    let im = i32::from(SIN256_Q15[idx]);
    (re, im)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum RxPhase {
    SearchPreamble,
    WaitSfd {
        up_pk: usize,
        wait_syms: u8,
    },
    TrackSfd {
        up_pk: usize,
        first_dn_win: u32,
        best_dn_pk: usize,
        best_dn_pwr: u64,
        prev_pwr: u64,
        next_pwr: u64,
        hits: u8,
        /// `1` = check `w0-M`; `2` = check `w0+M`; `3` = optional check `w0+2M`.
        probe_step: u8,
        w0: u32,
    },
    MeasureCfo {
        shift: u32,
        stepped_back: bool,
    },
    MeasureTiming {
        shift: u32,
        up_q8: i32,
    },
    DecodePayload,
}

/// Caller-owned static state for sub-noise streaming CSS reception.
///
/// `RING_CHIPS` must be a power of two (`>= 4096`), storing `2 MS/s` half-chip
/// samples (`2 * RING_CHIPS` bytes, `RING_CHIPS / 2` full chips of lookback) so
/// fractional sub-chip arrival offsets (`|dt| <= 0.5` chips) are cancelled via
/// joint up/down chirp timing estimation and `2x` linear interpolation.
pub struct CssState<const RING_CHIPS: usize = DEFAULT_CSS_RING_CHIPS> {
    decim: CssDecimatorCore,
    chips: [(i8, i8); RING_CHIPS],
    pub(super) half_wr: u32,
    pub(super) chip_wr: u32,
    chips_since_step: usize,

    pub(super) rx_phase: RxPhase,
    pub(super) last_up_pk: usize,
    pub(super) up_streak: u8,
    pub(super) cfo_q8: i32,
    pub(super) payload_read_pos: u32,
    payload_read_half: u32,
    payload_frac_q7: i32,
    sym_count: usize,
    expected_syms: usize,
    expected_wire_len: usize,
    snr_acc_q4: i32,
    snr_cnt: u16,

    hdr_retried: bool,
    payload_shift_base_half: u32,

    fft_buf: [Complex32; 256],
    chip_tmp: [Sample; 256],
    ref_buf: [Sample; 256],
    ref_tag: u64,
    pub(super) syms: [u8; MAX_CSS_SYMS],
    wire: [u8; MAX_CSS_WIRE_LEN],
}

impl<const RING_CHIPS: usize> CssState<RING_CHIPS> {
    const RING_MASK: usize = RING_CHIPS - 1;

    /// Creates zero-initialized CSS streaming state suitable for a `static` (`.bss`).
    #[must_use]
    #[allow(clippy::large_stack_arrays)] // Intended for static `.bss` placement via ConstStaticCell.
    pub const fn new() -> Self {
        const {
            assert!(
                RING_CHIPS.is_power_of_two() && RING_CHIPS >= 1024,
                "CssState RING_CHIPS must be a power of two >= 1024"
            );
        }
        Self {
            decim: CssDecimatorCore::new(),
            chips: [(0, 0); RING_CHIPS],
            half_wr: 0,
            chip_wr: 0,
            chips_since_step: 0,
            rx_phase: RxPhase::SearchPreamble,
            last_up_pk: 0,
            up_streak: 0,
            cfo_q8: 0,
            payload_read_pos: 0,
            payload_read_half: 0,
            payload_frac_q7: 0,
            sym_count: 0,
            expected_syms: 0,
            expected_wire_len: 0,
            snr_acc_q4: 0,
            snr_cnt: 0,
            hdr_retried: false,
            payload_shift_base_half: 0,
            fft_buf: [Complex32::ZERO; 256],
            chip_tmp: [Sample::ZERO; 256],
            ref_buf: [Sample::ZERO; 256],
            ref_tag: u64::MAX,
            syms: [0; MAX_CSS_SYMS],
            wire: [0; MAX_CSS_WIRE_LEN],
        }
    }

    /// Returns `true` while the CSS receiver is locked onto an active preamble/SFD/payload.
    #[must_use]
    pub const fn is_active(&self) -> bool {
        !matches!(self.rx_phase, RxPhase::SearchPreamble)
    }

    fn reset_sync(&mut self) {
        self.rx_phase = RxPhase::SearchPreamble;
        self.up_streak = 0;
        self.sym_count = 0;
        self.expected_syms = 0;
        self.expected_wire_len = 0;
        self.snr_acc_q4 = 0;
        self.snr_cnt = 0;
    }

    #[inline(never)]
    fn decimate_into_ring(&mut self, words: &[u32]) -> usize {
        let old_half = self.half_wr;
        let mut half_wr = old_half;
        let chips = &mut self.chips;
        let _ = self.decim.decimate_words_2x(words, |ci, cq| {
            chips[(half_wr as usize) & Self::RING_MASK] = (ci, cq);
            half_wr = half_wr.wrapping_add(1);
        });
        self.half_wr = half_wr;
        // Derive whole-chip count from the wrapping 32-bit half-chip delta so
        // `half_wr` crossing `u32::MAX -> 0` (~36 min at 2 MS/s) never wraps `new_chips`.
        let new_chips = u32::midpoint(half_wr.wrapping_sub(old_half), old_half & 1);
        self.chip_wr = self.chip_wr.wrapping_add(new_chips);
        new_chips as usize
    }

    /// Fused de-chirp + BFP FFT + peak search at integer chip index `start` (even half-chips).
    #[inline]
    fn dechirp_fft<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        start: u32,
        dechirp_down: bool,
        cfo_q8: i32,
    ) -> (usize, u64, u64) {
        self.dechirp_fft_half(accel, sf, start.wrapping_shl(1), 0, dechirp_down, cfo_q8)
    }

    /// Fused de-chirp + BFP FFT + peak search starting at half-chip index `start_half`
    /// with optional Q7 linear interpolation (`frac_q7 in 0..=127`) between adjacent
    /// `2 MS/s` half-chips, cancelling sub-chip timing destructive interference on `s ~ M/2`.
    #[inline(never)]
    fn dechirp_fft_half<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        start_half: u32,
        frac_q7: i32,
        dechirp_down: bool,
        cfo_q8: i32,
    ) -> (usize, u64, u64) {
        let m = sf.chips();
        let tag = ((sf as u64) << 33) | (u64::from(dechirp_down) << 32) | u64::from(cfo_q8 as u32);
        if self.ref_tag != tag {
            for (k, slot) in self.ref_buf.iter_mut().enumerate().take(m) {
                let (cr, ci) = ref_chirp_q15(sf, k, dechirp_down, cfo_q8);
                *slot = Sample::new(cr as i16, ci as i16);
            }
            self.ref_tag = tag;
        }
        let mask = Self::RING_MASK;
        let base = start_half as usize;
        if frac_q7 == 0 {
            for (k, dst) in self.chip_tmp.iter_mut().enumerate().take(m) {
                let (s_re, s_im) = self.chips[base.wrapping_add(k << 1) & mask];
                *dst = Sample::new(i16::from(s_re) << 3, i16::from(s_im) << 3);
            }
        } else {
            let w0 = 128 - frac_q7;
            let w1 = frac_q7;
            for (k, dst) in self.chip_tmp.iter_mut().enumerate().take(m) {
                let idx = base.wrapping_add(k << 1);
                let (r0, i0) = self.chips[idx & mask];
                let (r1, i1) = self.chips[idx.wrapping_add(1) & mask];
                let re = (w0 * i32::from(r0) + w1 * i32::from(r1)) >> 4;
                let im = (w0 * i32::from(i0) + w1 * i32::from(i1)) >> 4;
                *dst = Sample::new(re as i16, im as i16);
            }
        }
        let (_exp, peak_bin, peak_mag, total_mag) = accel.dechirp_and_fft_peak_bfp(
            &self.chip_tmp[..m],
            &self.ref_buf[..m],
            &mut self.fft_buf[..m],
        );
        // 2-bin scalloped peak eliminates -3.9 dB half-bin CFO loss during sync/tracking.
        let prev = self.fft_buf[(peak_bin + m - 1) & (m - 1)].mag_sq();
        let next = self.fft_buf[(peak_bin + 1) & (m - 1)].mag_sq();
        let peak2 = peak_mag.saturating_add(prev.max(next));
        let other = total_mag.saturating_sub(peak2);
        let avg_other = (other >> m.trailing_zeros()).max(1);
        (peak_bin, peak2, avg_other)
    }

    fn step_search_preamble<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        cursor: u32,
        peak_thresh: u64,
    ) {
        let m = sf.chips();
        let win_start = cursor.wrapping_sub(m as u32);
        let (pk, pwr, avg) = self.dechirp_fft(accel, sf, win_start, true, 0);
        if pwr >= avg.saturating_mul(peak_thresh) {
            let diff = signed_mod((pk as i32) - (self.last_up_pk as i32), m as i32).abs();
            if self.up_streak > 0 && diff <= 2 {
                self.up_streak += 1;
                if self.up_streak >= 2 {
                    self.rx_phase = RxPhase::WaitSfd {
                        up_pk: pk,
                        wait_syms: 0,
                    };
                }
            } else {
                self.last_up_pk = pk;
                self.up_streak = 1;
            }
        } else {
            self.up_streak = 0;
        }
    }

    fn step_wait_sfd<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        cursor: u32,
        peak_thresh: u64,
        up_pk: usize,
        wait_syms: u8,
    ) {
        let m = sf.chips();
        let win_start = cursor.wrapping_sub(m as u32);
        let (dn_pk, dn_pwr, dn_avg) = self.dechirp_fft(accel, sf, win_start, false, 0);
        if dn_pwr >= dn_avg.saturating_mul(peak_thresh) {
            self.rx_phase = RxPhase::TrackSfd {
                up_pk,
                first_dn_win: win_start,
                best_dn_pk: dn_pk,
                best_dn_pwr: dn_pwr,
                prev_pwr: 0,
                next_pwr: 0,
                hits: 1,
                probe_step: 1,
                w0: win_start,
            };
        } else if wait_syms >= 14 {
            self.reset_sync();
        } else {
            self.rx_phase = RxPhase::WaitSfd {
                up_pk,
                wait_syms: wait_syms + 1,
            };
        }
    }

    fn step_track_sfd<A: DspAccel>(&mut self, accel: A, sf: CssSf, peak_thresh: u64) {
        let RxPhase::TrackSfd {
            up_pk,
            mut first_dn_win,
            mut best_dn_pk,
            mut best_dn_pwr,
            mut prev_pwr,
            mut next_pwr,
            mut hits,
            probe_step,
            w0,
        } = self.rx_phase
        else {
            return;
        };
        let m = sf.chips();
        let mu = m as u32;
        let mi = m as i32;
        let win_start = match probe_step {
            1 => w0.wrapping_sub(mu),
            2 => w0.wrapping_add(mu),
            _ => w0.wrapping_add(2 * mu),
        };
        let (dn_pk, dn_pwr, dn_avg) = self.dechirp_fft(accel, sf, win_start, false, 0);
        let is_sfd = dn_pwr >= dn_avg.saturating_mul(peak_thresh);
        let rel_pwr = dn_pwr / dn_avg.max(1);
        if probe_step == 1 {
            prev_pwr = rel_pwr;
        } else if probe_step == 2 {
            next_pwr = rel_pwr;
        }
        if is_sfd {
            if probe_step == 1 {
                first_dn_win = win_start;
            }
            if dn_pwr > best_dn_pwr {
                best_dn_pwr = dn_pwr;
                best_dn_pk = dn_pk;
            }
            hits += 1;
        }
        if probe_step == 1 || (probe_step == 2 && first_dn_win == w0 && is_sfd) {
            self.rx_phase = RxPhase::TrackSfd {
                up_pk,
                first_dn_win,
                best_dn_pk,
                best_dn_pwr,
                prev_pwr,
                next_pwr,
                hits,
                probe_step: probe_step + 1,
                w0,
            };
            return;
        }
        if hits < 2 {
            self.reset_sync();
            return;
        }
        let sum = signed_mod((up_pk as i32) + (best_dn_pk as i32), mi);
        let cfo_coarse = i32::midpoint(sum, if sum >= 0 { 1 } else { -1 });
        let tau = ((best_dn_pk as i32) - cfo_coarse).rem_euclid(mi);
        let offset = if hits >= 3 {
            tau
        } else if first_dn_win == w0 {
            if tau > (mi >> 1) && rel_pwr > prev_pwr {
                tau
            } else {
                signed_mod(tau, mi)
            }
        } else if tau > (mi >> 1) && next_pwr > 3 {
            tau
        } else {
            signed_mod(tau, mi)
        };
        let shift = first_dn_win
            .wrapping_add(2 * mu)
            .wrapping_add(offset as u32);
        self.rx_phase = RxPhase::MeasureCfo {
            shift,
            stepped_back: false,
        };
    }

    /// Step 1 of joint CFO/timing estimation (1 FFT per callback): measures the last
    /// preamble up-chirp at `shift - 3*M`. If `shift` landed 1 symbol late (`shift - 3*M`
    /// hit the SFD down-chirp), steps back by `M` for one retry on the next paced tick.
    fn step_measure_cfo<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        shift: u32,
        stepped_back: bool,
        peak_thresh: u64,
    ) {
        let m = sf.chips();
        let mu = m as u32;
        let mi = m as i32;
        let (ref_pk, ref_pwr, ref_avg) =
            self.dechirp_fft(accel, sf, shift.wrapping_sub(3 * mu), true, 0);
        if !stepped_back && ref_pwr < ref_avg.saturating_mul(peak_thresh) {
            self.rx_phase = RxPhase::MeasureCfo {
                shift: shift.wrapping_sub(mu),
                stepped_back: true,
            };
            return;
        }
        let up_frac_q8 = parabolic_offset_q8(&self.fft_buf[..m], ref_pk);
        let up_q8 = (signed_mod(ref_pk as i32, mi) << 8) + up_frac_q8;
        self.rx_phase = RxPhase::MeasureTiming { shift, up_q8 };
    }

    /// Step 2 of joint CFO/timing estimation (1 FFT per callback): measures the first
    /// SFD down-chirp at `shift - 2*M` to separate pure CFO (`(up + dn) / 2`) from
    /// sub-chip timing error (`dt = (up - dn) / 2`), cancelling the `180 deg` phase-wrap
    /// null on symbols near `M/2` at `|dt| ~ 0.5`.
    fn step_measure_timing<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        shift: u32,
        up_q8: i32,
        peak_thresh: u64,
    ) {
        let m = sf.chips();
        let mu = m as u32;
        let mi = m as i32;
        let (dn_pk, dn_pwr, dn_avg) =
            self.dechirp_fft(accel, sf, shift.wrapping_sub(2 * mu), false, 0);
        let (cfo_q8, dt_q8) = if dn_pwr >= dn_avg.saturating_mul(peak_thresh) {
            let dn_frac_q8 = parabolic_offset_q8(&self.fft_buf[..m], dn_pk);
            let dn_q8 = (signed_mod(dn_pk as i32, mi) << 8) + dn_frac_q8;
            let cfo = (up_q8 + dn_q8) >> 1;
            let dt = ((up_q8 - dn_q8) >> 1).clamp(-512, 512);
            (cfo, dt)
        } else {
            (up_q8, 0)
        };

        // `dt_q8` is in `1/256`-chip units = `1/128`-half-chip units (Q7).
        // Shifting read position by `-dt` removes the sub-chip timing offset.
        let adj_q7 = -dt_q8;
        let half_delta = adj_q7.div_euclid(128);
        let frac_q7 = adj_q7.rem_euclid(128);
        let base_half = shift.wrapping_shl(1).wrapping_add(half_delta as u32);

        self.cfo_q8 = cfo_q8;
        self.payload_shift_base_half = base_half;
        self.payload_read_half = base_half;
        self.payload_frac_q7 = frac_q7;
        self.payload_read_pos = base_half >> 1;
        self.hdr_retried = false;
        self.sym_count = 0;
        self.expected_syms = 0;
        self.expected_wire_len = 0;
        self.snr_acc_q4 = 0;
        self.snr_cnt = 0;
        self.rx_phase = RxPhase::DecodePayload;
    }

    fn step_decode_payload<A: DspAccel>(
        &mut self,
        accel: A,
        profile: CssProfile,
        on_frame: &mut impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        let m = profile.sf.chips();
        let mi = m as i32;
        let hdr_syms = match profile.sf {
            CssSf::Sf8 => 2,
            CssSf::Sf7 => 3,
        };
        let mut decoded = 0usize;

        // Decode at most one symbol per paced step so every `stream_gapless` callback
        // stays bounded to one FFT (< 100 us on PIE) instead of stalling for 30+ FFTs.
        let avail_half = self.half_wr.wrapping_sub(self.payload_read_half) as i32;
        if avail_half < ((m << 1) + 2) as i32 {
            return 0;
        }
        let start_half = self.payload_read_half;
        self.payload_read_half = self.payload_read_half.wrapping_add((m as u32) << 1);
        self.payload_read_pos = self.payload_read_half >> 1;
        let (pk, pwr, avg) = self.dechirp_fft_half(
            accel,
            profile.sf,
            start_half,
            self.payload_frac_q7,
            true,
            self.cfo_q8,
        );
        let sym = (pk & (m - 1)) as u8;
        if self.sym_count < MAX_CSS_SYMS {
            self.syms[self.sym_count] = sym;
            self.sym_count += 1;
        }
        // Sub-noise RF SNR = (FFT peak / avg_other) - processing_gain_db.
        let fft_snr_q4 = power_to_db_q4(pwr, 0) - power_to_db_q4(avg, 0);
        self.snr_acc_q4 += i32::from(fft_snr_q4 - profile.sf.proc_gain_q4());
        self.snr_cnt = self.snr_cnt.saturating_add(1);

        if self.expected_syms == 0 && self.sym_count == hdr_syms {
            if let Some(wlen) = unpack_header_len(profile.sf, &self.syms[..self.sym_count]) {
                self.expected_wire_len = wlen;
                self.expected_syms = match profile.sf {
                    CssSf::Sf8 => wlen + 2,
                    CssSf::Sf7 => ((wlen + 2) * 8).div_ceil(7),
                };
            } else if !self.hdr_retried {
                self.hdr_retried = true;
                self.payload_read_half = self.payload_shift_base_half.wrapping_add((m as u32) << 1);
                self.payload_read_pos = self.payload_read_half >> 1;
                self.sym_count = 0;
                self.snr_acc_q4 = 0;
                self.snr_cnt = 0;
            } else {
                self.reset_sync();
            }
            return 0;
        }

        if self.expected_syms > 0 && self.sym_count >= self.expected_syms {
            let wlen = self.expected_wire_len;
            unpack_wire_bytes(
                profile.sf,
                &self.syms[..self.sym_count],
                wlen,
                &mut self.wire,
            );
            pn9_xor_seeded(profile.net_id, &mut self.wire[..wlen]);
            if let Ok(frame) = decode_frame_with(accel, &self.wire[..wlen], profile.key.as_ref())
                && frame.hdr.net_id == profile.net_id
            {
                let avg_snr_q4 = (self.snr_acc_q4 / i32::from(self.snr_cnt.max(1))) as i16;
                let cfo_khz = ((self.cfo_q8 * 1_000) / (mi << 8)) as i16;
                on_frame(
                    &frame,
                    RxMeta {
                        snr_db_q4: avg_snr_q4,
                        cfo_khz,
                        ..RxMeta::default()
                    },
                );
                decoded += 1;
            }
            self.reset_sync();
        }
        decoded
    }
}

impl<const RING_CHIPS: usize> Default for CssState<RING_CHIPS> {
    fn default() -> Self {
        Self::new()
    }
}

/// Zero-sized sub-noise CSS modem (`MCS 0` SF8 / `MCS 1` SF7) implementing
/// [`StreamingRxModem`] (no energy gate) and [`sdr_core::TxModem`] (`40 MS/s` streaming DAC).
#[derive(Clone, Copy, Debug, Default)]
pub struct CssModem<const RING_CHIPS: usize = DEFAULT_CSS_RING_CHIPS>;

impl<const RING_CHIPS: usize> CssModem<RING_CHIPS> {
    /// Hardware-accelerated variant of [`StreamingRxModem::push_iq10`] using `accel`
    /// (accelerates FFT and AES-128-CCM on targets implementing [`DspAccel`]).
    pub fn push_iq10_with<A: DspAccel>(
        &self,
        accel: A,
        profile: CssProfile,
        words: &[u32],
        state: &mut CssState<RING_CHIPS>,
        mut on_frame: impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        let m = profile.sf.chips();
        // 2-bin scalloped `peak2 / avg_other` thresholds: keep pure-noise false-alarm
        // rate <= 1.5% (SF7) / <= 0.2% (SF8) during WaitSfd while still detecting down
        // to -9 dB (SF7) / -12 dB (SF8).
        let peak_thresh: u64 = match profile.sf {
            CssSf::Sf7 => 12,
            CssSf::Sf8 => 14,
        };
        let mut decoded = 0usize;

        let new_chips = state.decimate_into_ring(words);
        if new_chips == 0 {
            return 0;
        }
        let end_wr = state.chip_wr;
        let mut cursor = end_wr.wrapping_sub(new_chips as u32);
        let mut rem_chips = new_chips;

        let pre_stride = match profile.sf {
            CssSf::Sf7 => m * profile.pacing.preamble_stride_sf7.max(1),
            CssSf::Sf8 => m * profile.pacing.preamble_stride_sf8.max(1),
        };
        let sfd_stride = m * profile.pacing.sfd_stride_syms.max(1);
        let hdr_pace = m * profile.pacing.header_pace_syms.max(1);

        while rem_chips > 0 {
            let step_need = match state.rx_phase {
                RxPhase::SearchPreamble => pre_stride,
                RxPhase::WaitSfd { .. } | RxPhase::TrackSfd { .. } => sfd_stride,
                RxPhase::MeasureCfo { .. } | RxPhase::MeasureTiming { .. } => hdr_pace,
                RxPhase::DecodePayload if state.expected_syms == 0 => hdr_pace,
                // Pace at `M / 2` chips/symbol so `DecodePayload` drains any SFD/CFO
                // lookback at 2x real-time across both `FULL_RATE` and constrained pacing.
                RxPhase::DecodePayload => m >> 1,
            };

            let need = step_need.saturating_sub(state.chips_since_step);
            if rem_chips < need {
                state.chips_since_step += rem_chips;
                break;
            }
            cursor = cursor.wrapping_add(need as u32);
            rem_chips -= need;
            state.chips_since_step = 0;

            match state.rx_phase {
                RxPhase::SearchPreamble => {
                    state.step_search_preamble(accel, profile.sf, cursor, peak_thresh);
                }
                RxPhase::WaitSfd { up_pk, wait_syms } => {
                    state.step_wait_sfd(accel, profile.sf, cursor, peak_thresh, up_pk, wait_syms);
                }
                RxPhase::TrackSfd { .. } => {
                    state.step_track_sfd(accel, profile.sf, peak_thresh);
                }
                RxPhase::MeasureCfo {
                    shift,
                    stepped_back,
                } => {
                    state.step_measure_cfo(accel, profile.sf, shift, stepped_back, peak_thresh);
                }
                RxPhase::MeasureTiming { shift, up_q8 } => {
                    state.step_measure_timing(accel, profile.sf, shift, up_q8, peak_thresh);
                }
                RxPhase::DecodePayload => {
                    decoded += state.step_decode_payload(accel, profile, &mut on_frame);
                }
            }
        }
        decoded
    }
}

impl<const RING_CHIPS: usize> StreamingRxModem for CssModem<RING_CHIPS> {
    type Profile = CssProfile;
    type State = CssState<RING_CHIPS>;
    type Frame = LinkFrame;

    #[inline]
    fn reset(&self, state: &mut Self::State) {
        state.decim.reset_alignment();
        state.chips_since_step = 0;
        state.reset_sync();
    }

    #[inline]
    fn push_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        state: &mut Self::State,
        on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        self.push_iq10_with(ScalarDsp, profile, words, state, on_frame)
    }
}
