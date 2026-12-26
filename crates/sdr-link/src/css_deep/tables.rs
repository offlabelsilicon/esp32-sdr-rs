//! Precomputed `.rodata` Q15 reference up-chirps and down-chirps for `SF8/SF9/SF10`.

use sdr_core::Sample;

use crate::css_common::sin_cos_q15_1024;

use super::CssDeepSf;

/// Exact periodic `Q15` reference chirp sample for `k in 0..M` (`M = 256, 512, 1024`)
/// with optional fractional-CFO derotation `cfo_q8` (`1/256` bin units).
#[inline]
pub(crate) const fn ref_chirp_q15(sf: CssDeepSf, k: usize, down: bool, cfo_q8: i32) -> (i32, i32) {
    let ki = k as i32;
    // Periodic phase in 1/1024-turn units: `phi(k) = -0.5*k + k^2 / (2*M)`.
    let base_1024 = match sf {
        CssDeepSf::Sf8 => (-512 * ki + 2 * ki * ki) & 1023,
        CssDeepSf::Sf9 => (-512 * ki + ki * ki) & 1023,
        CssDeepSf::Sf10 => (((-1024 * ki + ki * ki) + 1) >> 1) & 1023,
    };
    let signed_base = if down { -base_1024 } else { base_1024 };
    let p1024 = if cfo_q8 == 0 {
        signed_base
    } else {
        let derot = match sf {
            CssDeepSf::Sf8 => -((cfo_q8 * ki + 32) >> 6),
            CssDeepSf::Sf9 => -((cfo_q8 * ki + 64) >> 7),
            CssDeepSf::Sf10 => -((cfo_q8 * ki + 128) >> 8),
        };
        signed_base + derot
    };
    sin_cos_q15_1024(p1024)
}

const fn build_ref_chirp_table<const M: usize>(sf: CssDeepSf, down: bool) -> [Sample; M] {
    let mut out = [Sample::ZERO; M];
    let mut k = 0usize;
    while k < M {
        let (re, im) = ref_chirp_q15(sf, k, down, 0);
        out[k] = Sample::new(re as i16, im as i16);
        k += 1;
    }
    out
}

static DOWNCHIRP_SF8: [Sample; 256] = build_ref_chirp_table::<256>(CssDeepSf::Sf8, true);
static UPCHIRP_SF8: [Sample; 256] = build_ref_chirp_table::<256>(CssDeepSf::Sf8, false);
static DOWNCHIRP_SF9: [Sample; 512] = build_ref_chirp_table::<512>(CssDeepSf::Sf9, true);
static UPCHIRP_SF9: [Sample; 512] = build_ref_chirp_table::<512>(CssDeepSf::Sf9, false);
static DOWNCHIRP_SF10: [Sample; 1_024] = build_ref_chirp_table::<1_024>(CssDeepSf::Sf10, true);
static UPCHIRP_SF10: [Sample; 1_024] = build_ref_chirp_table::<1_024>(CssDeepSf::Sf10, false);

#[inline]
pub(crate) fn static_ref_chirp(sf: CssDeepSf, down: bool) -> &'static [Sample] {
    match (sf, down) {
        (CssDeepSf::Sf8, true) => &DOWNCHIRP_SF8,
        (CssDeepSf::Sf8, false) => &UPCHIRP_SF8,
        (CssDeepSf::Sf9, true) => &DOWNCHIRP_SF9,
        (CssDeepSf::Sf9, false) => &UPCHIRP_SF9,
        (CssDeepSf::Sf10, true) => &DOWNCHIRP_SF10,
        (CssDeepSf::Sf10, false) => &UPCHIRP_SF10,
    }
}
