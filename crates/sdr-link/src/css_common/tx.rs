//! Shared `40.0 MS/s` 8x zero-order-hold streaming CSS DAC modulator core.
//!
//! Generates continuous-phase up-chirps and down-chirps across arbitrary DMA
//! bank boundaries by stepping instantaneous frequency at `5.0 MS/s` (holding
//! each DAC sample for 8 clocks at `40.0 MS/s`, giving `-0.14 dB` passband droop
//! with the first spectral image at `4.5..5.5 MHz` rejected by the `1.0 MHz` RX
//! decimator).

use sdr_core::{SIN256_Q15, Sample, TxChunk};

use super::{PREAMBLE_SYMS, TX_OSR};

/// Q2 phase-step floor for `-0.5 MHz` at `5.0 MS/s` (`-round(2^34 / 10)`).
const DPHI_MIN_Q2: i32 = -1_717_986_918;

/// Static chirp timing parameters for a given spreading factor and SFD length.
#[derive(Clone, Copy)]
pub(crate) struct CssTxParams {
    /// Chips per symbol (`128`, `256`, `512`, or `1024`).
    pub chips: usize,
    /// Number of SFD down-chirps (`2` for `css`, `3` for `css_deep`).
    pub sfd_syms: usize,
    /// Frequency slope per `5.0 MS/s` step in Q2 units (`round(2^34 / (25 * M))`).
    pub df_q2: i32,
}

/// Sealed abstraction over `&[u8]` (SF7/SF8) and `&[u16]` (SF8/SF9/SF10) symbol slices.
pub(crate) trait CssSymSlice {
    fn len(&self) -> usize;
    fn get_sym(&self, idx: usize) -> usize;
}

impl CssSymSlice for &[u8] {
    #[inline]
    fn len(&self) -> usize {
        <[u8]>::len(self)
    }

    #[inline]
    fn get_sym(&self, idx: usize) -> usize {
        usize::from(self[idx])
    }
}

impl CssSymSlice for &[u16] {
    #[inline]
    fn len(&self) -> usize {
        <[u16]>::len(self)
    }

    #[inline]
    fn get_sym(&self, idx: usize) -> usize {
        usize::from(self[idx])
    }
}

/// Shared continuous-phase `40.0 MS/s` streaming DAC CSS generator.
pub(crate) struct CssChirpTxCore<S: CssSymSlice> {
    params: CssTxParams,
    syms: S,
    lut: [u32; 64],
    sym_idx: usize,
    samp_in_sym: usize,
    phase: u32,
    pending_word: u32,
    pending_rem: u8,
}

impl<S: CssSymSlice> CssChirpTxCore<S> {
    #[must_use]
    pub fn new(params: CssTxParams, syms: S, amp: i16) -> Self {
        let a = i32::from(amp.clamp(1, 240));
        let mut lut = [0u32; 64];
        for (idx, slot) in lut.iter_mut().enumerate() {
            let re = ((i32::from(SIN256_Q15[((idx << 2) + 64) & 255]) * a) >> 15) as i16;
            let im = ((i32::from(SIN256_Q15[idx << 2]) * a) >> 15) as i16;
            *slot = Sample::new(re, im).to_esp_dac_iq10();
        }
        Self {
            params,
            syms,
            lut,
            sym_idx: 0,
            samp_in_sym: 0,
            phase: 0,
            pending_word: 0,
            pending_rem: 0,
        }
    }

    #[inline]
    fn emit_octs(
        &self,
        is_down: bool,
        shift_steps: usize,
        step_pos: &mut usize,
        ph: &mut u32,
        mut rem_octs: usize,
        out: &mut [u32],
    ) -> usize {
        let sym_steps = self.params.chips * (TX_OSR / 8);
        let df_q2 = self.params.df_q2;
        let mut written = 0usize;
        while rem_octs > 0 {
            let u0 = if is_down {
                *step_pos
            } else {
                let s = *step_pos + shift_steps;
                if s >= sym_steps { s - sym_steps } else { s }
            };
            let seg_octs = rem_octs.min(sym_steps - u0);
            let mut dphi_q2 = if is_down {
                (-i64::from(DPHI_MIN_Q2) - (u0 as i64) * i64::from(df_q2)) as i32
            } else {
                (i64::from(DPHI_MIN_Q2) + (u0 as i64) * i64::from(df_q2)) as i32
            };
            let step_df = if is_down { -df_q2 } else { df_q2 };
            let slice = &mut out[written..written + seg_octs * 8];
            for o in slice.chunks_exact_mut(8) {
                *ph = ph.wrapping_add((dphi_q2 >> 2) as u32);
                let w = self.lut[((*ph >> 26) as usize) & 63];
                if let [a0, a1, a2, a3, a4, a5, a6, a7] = o {
                    *a0 = w;
                    *a1 = w;
                    *a2 = w;
                    *a3 = w;
                    *a4 = w;
                    *a5 = w;
                    *a6 = w;
                    *a7 = w;
                }
                dphi_q2 += step_df;
            }
            written += seg_octs * 8;
            *step_pos += seg_octs;
            rem_octs -= seg_octs;
        }
        written
    }

    #[inline(never)]
    pub fn next_chunk(&mut self, out: &mut [u32]) -> TxChunk {
        let total_syms = PREAMBLE_SYMS + self.params.sfd_syms + self.syms.len();
        if self.syms.len() == 0 || out.is_empty() || self.sym_idx >= total_syms {
            return TxChunk {
                written: 0,
                done: self.sym_idx >= total_syms && self.pending_rem == 0,
            };
        }

        let m = self.params.chips;
        let sym_samps = m * TX_OSR;
        let sym_steps = m * (TX_OSR / 8);
        let df_q2 = self.params.df_q2;

        let mut written = 0usize;
        while self.pending_rem > 0 && written < out.len() {
            out[written] = self.pending_word;
            written += 1;
            self.pending_rem -= 1;
            self.samp_in_sym += 1;
            if self.samp_in_sym >= sym_samps {
                self.samp_in_sym = 0;
                self.sym_idx += 1;
                self.pending_rem = 0;
            }
        }

        while self.sym_idx < total_syms && written < out.len() {
            let (is_down, shift_steps) = if self.sym_idx < PREAMBLE_SYMS {
                (false, 0usize)
            } else if self.sym_idx < PREAMBLE_SYMS + self.params.sfd_syms {
                (true, 0usize)
            } else {
                let s = self
                    .syms
                    .get_sym(self.sym_idx - PREAMBLE_SYMS - self.params.sfd_syms)
                    & (m - 1);
                (false, s * (TX_OSR / 8))
            };

            let take_samps = (sym_samps - self.samp_in_sym).min(out.len() - written);
            let mut step_pos = self.samp_in_sym >> 3;
            let mut ph = self.phase;
            let octs = take_samps >> 3;
            written += self.emit_octs(
                is_down,
                shift_steps,
                &mut step_pos,
                &mut ph,
                octs,
                &mut out[written..],
            );
            self.samp_in_sym += octs * 8;

            let tail = take_samps & 7;
            if tail > 0 {
                let u = if is_down {
                    step_pos
                } else {
                    let s = step_pos + shift_steps;
                    if s >= sym_steps { s - sym_steps } else { s }
                };
                let dphi_q2 = if is_down {
                    (-i64::from(DPHI_MIN_Q2) - (u as i64) * i64::from(df_q2)) as i32
                } else {
                    (i64::from(DPHI_MIN_Q2) + (u as i64) * i64::from(df_q2)) as i32
                };
                ph = ph.wrapping_add((dphi_q2 >> 2) as u32);
                let w = self.lut[(ph >> 26) as usize];
                for _ in 0..tail {
                    out[written] = w;
                    written += 1;
                    self.samp_in_sym += 1;
                }
                if self.samp_in_sym < sym_samps {
                    self.pending_word = w;
                    self.pending_rem = (8 - tail) as u8;
                }
            }

            self.phase = ph;
            if self.samp_in_sym >= sym_samps {
                self.samp_in_sym = 0;
                self.sym_idx += 1;
            }
        }

        TxChunk {
            written,
            done: self.sym_idx >= total_syms && self.pending_rem == 0,
        }
    }
}
