//! Streaming sub-noise CSS receiver (`SF7` / `SF8`) with preamble/SFD sync,
//! Dirichlet sub-bin CFO estimation, and `DspAccel` FFT/AES acceleration.

use sdr_core::{
    Complex32, DspAccel, RxMeta, SIN256_Q15, ScalarDsp, StreamingRxModem, power_to_db_q4,
};

use crate::css_common::decimator::CssDecimatorCore;
use crate::css_common::{parabolic_offset_q8, signed_mod};
use crate::frame::{LinkFrame, MAX_WIRE_LEN, decode_frame_with, pn9_xor_seeded};

use super::encode::{unpack_header_len, unpack_wire_bytes};
use super::{CssProfile, CssSf, DEFAULT_CSS_RING_CHIPS, MAX_CSS_SYMS};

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
        first_dn_win: usize,
        best_dn_pk: usize,
        best_dn_pwr: u64,
        prev_pwr: u64,
        next_pwr: u64,
        hits: u8,
        /// `1` = check `w0-M`; `2` = check `w0+M`; `3` = optional check `w0+2M`.
        probe_step: u8,
        w0: usize,
    },
    MeasureCfo {
        shift: usize,
    },
    DecodePayload,
}

/// Caller-owned static state for sub-noise streaming CSS reception.
///
/// `RING_CHIPS` must be a power of two (`>= 1024`) balancing internal SRAM
/// (`2 * RING_CHIPS` bytes) against buffered payload depth (`RING_CHIPS` us @ `1 MS/s`).
pub struct CssState<const RING_CHIPS: usize = DEFAULT_CSS_RING_CHIPS> {
    decim: CssDecimatorCore,
    chips: [(i8, i8); RING_CHIPS],
    pub(super) chip_wr: usize,
    chips_since_step: usize,

    pub(super) rx_phase: RxPhase,
    pub(super) last_up_pk: usize,
    pub(super) up_streak: u8,
    pub(super) cfo_q8: i32,
    pub(super) payload_read_pos: usize,
    sym_count: usize,
    expected_syms: usize,
    expected_wire_len: usize,
    snr_acc_q4: i32,
    snr_cnt: u16,

    hdr_retried: bool,
    payload_shift_base: usize,

    fft_buf: [Complex32; 256],
    pub(super) syms: [u8; MAX_CSS_SYMS],
    wire: [u8; MAX_WIRE_LEN],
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
            chip_wr: 0,
            chips_since_step: 0,
            rx_phase: RxPhase::SearchPreamble,
            last_up_pk: 0,
            up_streak: 0,
            cfo_q8: 0,
            payload_read_pos: 0,
            sym_count: 0,
            expected_syms: 0,
            expected_wire_len: 0,
            snr_acc_q4: 0,
            snr_cnt: 0,
            hdr_retried: false,
            payload_shift_base: 0,
            fft_buf: [Complex32::ZERO; 256],
            syms: [0; MAX_CSS_SYMS],
            wire: [0; MAX_WIRE_LEN],
        }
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
        let mut chip_wr = self.chip_wr;
        let chips = &mut self.chips;
        let written = self.decim.decimate_words(words, |ci, cq| {
            chips[chip_wr & Self::RING_MASK] = (ci, cq);
            chip_wr = chip_wr.wrapping_add(1);
        });
        self.chip_wr = chip_wr;
        written
    }

    /// De-chirps `m` chips starting at `start` (down-chirp when `dechirp_down == true`,
    /// up-chirp when `false` for SFD detection), runs `accel.fft_bfp`, and returns
    /// `(peak_bin, peak_pwr, avg_other_pwr)`.
    #[inline(never)]
    fn dechirp_fft<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        start: usize,
        dechirp_down: bool,
        cfo_q8: i32,
    ) -> (usize, u64, u64) {
        let m = sf.chips();
        for k in 0..m {
            let (s_re, s_im) = self.chips[(start + k) & Self::RING_MASK];
            let (cr, ci) = ref_chirp_q15(sf, k, dechirp_down, cfo_q8);
            let sr = i32::from(s_re) << 3;
            let si = i32::from(s_im) << 3;
            self.fft_buf[k] = Complex32::new(
                (sr * cr - si * ci + 16_384) >> 15,
                (sr * ci + si * cr + 16_384) >> 15,
            );
        }
        let _exp = accel.fft_bfp(&mut self.fft_buf[..m]);

        let mut or_all = 0u32;
        for c in &self.fft_buf[..m] {
            or_all |= c.re.unsigned_abs() | c.im.unsigned_abs();
        }
        let sh = (32 - or_all.leading_zeros()).saturating_sub(14);
        let mut peak_bin = 0usize;
        let mut peak_pwr = 0u32;
        let mut total_pwr = 0u64;
        for (k, c) in self.fft_buf[..m].iter().enumerate() {
            let r = c.re >> sh;
            let im = c.im >> sh;
            let p = ((r * r) + (im * im)) as u32;
            total_pwr = total_pwr.wrapping_add(u64::from(p));
            if p > peak_pwr {
                peak_pwr = p;
                peak_bin = k;
            }
        }
        let peak_u64 = u64::from(peak_pwr);
        let other = total_pwr.saturating_sub(peak_u64);
        let avg_other = (other / ((m - 1) as u64)).max(1);
        (peak_bin, peak_u64, avg_other)
    }

    fn step_search_preamble<A: DspAccel>(
        &mut self,
        accel: A,
        sf: CssSf,
        cursor: usize,
        peak_thresh: u64,
    ) {
        let m = sf.chips();
        let win_start = cursor.wrapping_sub(m);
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
        cursor: usize,
        peak_thresh: u64,
        up_pk: usize,
        wait_syms: u8,
    ) {
        let m = sf.chips();
        let win_start = cursor.wrapping_sub(m);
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
        let mi = m as i32;
        let win_start = match probe_step {
            1 => w0.wrapping_sub(m),
            2 => w0.wrapping_add(m),
            _ => w0.wrapping_add(2 * m),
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
        let cfo_coarse = (sum + if sum >= 0 { 1 } else { -1 }) / 2;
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
            .wrapping_add(2 * m)
            .wrapping_add(offset as usize);
        self.rx_phase = RxPhase::MeasureCfo { shift };
    }

    fn step_measure_cfo<A: DspAccel>(&mut self, accel: A, sf: CssSf, mut shift: usize) {
        let m = sf.chips();
        let mi = m as i32;
        let (mut ref_pk, ref_pwr, ref_avg) =
            self.dechirp_fft(accel, sf, shift.wrapping_sub(3 * m), true, 0);
        // If `shift` landed 1 symbol late (`shift - 3*M` hit the SFD down-chirp instead of
        // the last preamble up-chirp), step back by `M` and re-measure.
        if ref_pwr < ref_avg.saturating_mul(6) {
            shift = shift.wrapping_sub(m);
            let (pk2, _, _) = self.dechirp_fft(accel, sf, shift.wrapping_sub(3 * m), true, 0);
            ref_pk = pk2;
        }
        let frac_q8 = parabolic_offset_q8(&self.fft_buf[..m], ref_pk);
        self.cfo_q8 = (signed_mod(ref_pk as i32, mi) << 8) + frac_q8;
        self.payload_shift_base = shift;
        self.payload_read_pos = shift;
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
        cursor: usize,
        on_frame: &mut impl FnMut(&LinkFrame, RxMeta),
    ) -> usize {
        let m = profile.sf.chips();
        let mi = m as i32;
        let hdr_syms = match profile.sf {
            CssSf::Sf8 => 2,
            CssSf::Sf7 => 3,
        };
        let mut decoded = 0usize;

        while self.rx_phase == RxPhase::DecodePayload {
            let avail_chips = cursor.wrapping_sub(self.payload_read_pos) as isize;
            if self.expected_syms > 0 {
                let rem_syms = self.expected_syms.saturating_sub(self.sym_count);
                let need_chips = (rem_syms * m) as isize;
                if need_chips <= ((RING_CHIPS - 2 * m) as isize) && avail_chips < need_chips {
                    break;
                }
            }
            if avail_chips < (m as isize) {
                break;
            }
            let start = self.payload_read_pos;
            self.payload_read_pos = self.payload_read_pos.wrapping_add(m);
            let (pk, pwr, avg) = self.dechirp_fft(accel, profile.sf, start, true, self.cfo_q8);
            let was_hdr = self.expected_syms == 0;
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
                    self.payload_read_pos = self.payload_shift_base.wrapping_add(m);
                    self.sym_count = 0;
                    self.snr_acc_q4 = 0;
                    self.snr_cnt = 0;
                    break;
                } else {
                    self.reset_sync();
                    break;
                }
            }
            if was_hdr {
                break;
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
                if let Ok(frame) =
                    decode_frame_with(accel, &self.wire[..wlen], profile.key.as_ref())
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
                break;
            }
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
        let peak_thresh: u64 = match profile.sf {
            CssSf::Sf7 => 8,
            CssSf::Sf8 => 9,
        };
        let mut decoded = 0usize;

        let new_chips = state.decimate_into_ring(words);
        if new_chips == 0 {
            return 0;
        }
        let end_wr = state.chip_wr;
        let mut cursor = end_wr.wrapping_sub(new_chips);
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
                RxPhase::MeasureCfo { .. } => hdr_pace,
                RxPhase::DecodePayload if state.expected_syms == 0 => hdr_pace,
                RxPhase::DecodePayload => rem_chips,
            };

            if state.rx_phase == RxPhase::DecodePayload && state.expected_syms > 0 {
                cursor = end_wr;
                rem_chips = 0;
            } else {
                let need = step_need.saturating_sub(state.chips_since_step);
                if rem_chips < need {
                    state.chips_since_step += rem_chips;
                    break;
                }
                cursor = cursor.wrapping_add(need);
                rem_chips -= need;
                state.chips_since_step = 0;
            }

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
                RxPhase::MeasureCfo { shift } => {
                    state.step_measure_cfo(accel, profile.sf, shift);
                }
                RxPhase::DecodePayload => {
                    decoded += state.step_decode_payload(accel, profile, cursor, &mut on_frame);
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
