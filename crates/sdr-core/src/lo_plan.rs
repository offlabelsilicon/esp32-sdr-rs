//! Pure-integer `ESP32-S3` fractional-N RF PLL and `5/6` LO extension planner.
//!
//! Computes exact `24-bit` sigma-delta modulator (`I2C_SDM` block `0x63`) words
//! assuming a nominal `40.000 MHz` crystal reference:
//! - **Normal mode** (`2,210–2,790 MHz`): the RF PLL runs with a `30 MHz` step
//!   (`40 MHz * 3/4`), giving `30 MHz / 65536 ≈ 457.76 Hz` tuning resolution.
//! - **`5/6` divider mode** (`1,841.67–2,325 MHz`): enabling `CKGEN` (`0x65:0[4]`)
//!   scales the mixer LO by `5/6` (`25 MHz` step, `≈ 381.47 Hz` resolution),
//!   extending reception down to 1.9 GHz DECT and sub-2.2 GHz bands while keeping
//!   the underlying VCO inside its locked `2.21–2.79 GHz` range.
//!
//! Algorithm derived from `eSpDR`'s 0BSD `esp32s3_plan_lo` specification; zero
//! floating-point, zero allocation, `#![forbid(unsafe_code)]`.

/// Minimum nominal PLL frequency in normal mode (`Hz`).
pub const ESP32S3_PLL_MIN_HZ: u32 = 2_210_000_000;
/// Maximum nominal PLL frequency in normal mode (`Hz`).
pub const ESP32S3_PLL_MAX_HZ: u32 = 2_790_000_000;
/// Minimum effective RX LO frequency using the `5/6` divider (`ceil(2210 MHz * 5/6)`).
pub const ESP32S3_LO_MIN_HZ: u32 = 1_841_666_667;
/// Maximum effective RX LO frequency using the `5/6` divider (`2790 MHz * 5/6`).
pub const ESP32S3_LO_5_6_MAX_HZ: u32 = 2_325_000_000;

/// Receive local-oscillator conversion mode on `ESP32-S3`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoMode {
    /// Automatically selects `Normal` for `>= 2,210 MHz` and `FiveSixths` below it.
    Auto,
    /// Standard conversion (`2,210–2,790 MHz`, `LO = 30 MHz * (32 + W/65536)`).
    Normal,
    /// `5/6` CKGEN divider (`1,841.67–2,325 MHz`, `LO = 25 MHz * (32 + W/65536)`).
    FiveSixths,
}

/// Planned `ESP32-S3` RF PLL tuning parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoPlan {
    /// 24-bit sigma-delta word written to `I2C_SDM` (`0x63`) registers `3, 4, 5`.
    pub sdm_word: u32,
    /// Underlying normal-mode PLL coordinate (`Hz`).
    pub pll_hz: u32,
    /// Effective quantized receive LO frequency (`Hz`).
    pub lo_hz: u32,
    /// Resolved mode (`Normal` or `FiveSixths`, never `Auto`).
    pub mode: LoMode,
}

/// Plans the exact `I2C_SDM` word and `CKGEN` mode for `target_hz` on `ESP32-S3`.
///
/// Returns `None` if `target_hz` is outside the valid range for `mode`.
#[must_use]
pub const fn plan_esp32s3_lo(target_hz: u32, mode: LoMode) -> Option<LoPlan> {
    let resolved = match mode {
        LoMode::Auto => {
            if target_hz < ESP32S3_PLL_MIN_HZ {
                LoMode::FiveSixths
            } else {
                LoMode::Normal
            }
        }
        other => other,
    };

    let step_hz: u64 = match resolved {
        LoMode::Normal => {
            if target_hz < ESP32S3_PLL_MIN_HZ || target_hz > ESP32S3_PLL_MAX_HZ {
                return None;
            }
            30_000_000
        }
        LoMode::FiveSixths => {
            if target_hz < ESP32S3_LO_MIN_HZ || target_hz > ESP32S3_LO_5_6_MAX_HZ {
                return None;
            }
            25_000_000
        }
        LoMode::Auto => return None,
    };

    // LO = step_hz * (32 + sdm_word / 65536), rounded to nearest SDM LSB.
    let scaled = ((target_hz as u64) * 65_536 + step_hz / 2) / step_hz;
    let base = 32u64 * 65_536;
    if scaled < base {
        return None;
    }
    let sdm_word = (scaled - base) as u32;
    let pll_hz = ((30_000_000u64 * scaled + 32_768) / 65_536) as u32;
    let lo_hz = ((step_hz * scaled + 32_768) / 65_536) as u32;

    Some(LoPlan {
        sdm_word,
        pll_hz,
        lo_hz,
        mode: resolved,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plans_ism_2442mhz_normal_within_half_lsb() {
        let p = plan_esp32s3_lo(2_442_000_000, LoMode::Auto).unwrap();
        assert_eq!(p.mode, LoMode::Normal);
        assert_eq!(p.pll_hz, p.lo_hz);
        assert!(p.lo_hz.abs_diff(2_442_000_000) <= 230);
    }

    #[test]
    fn plans_eu_dect_ch0_1897_344mhz_five_sixths() {
        let target = 1_897_344_000u32;
        let p = plan_esp32s3_lo(target, LoMode::Auto).unwrap();
        assert_eq!(p.mode, LoMode::FiveSixths);
        assert!(p.lo_hz.abs_diff(target) <= 192);
        // Underlying PLL sits at 6/5 * 1897.344 = 2276.8128 MHz.
        assert!(p.pll_hz.abs_diff(2_276_812_800) <= 250);
    }

    #[test]
    fn overlap_band_2250mhz_supports_both_modes() {
        let n = plan_esp32s3_lo(2_250_000_000, LoMode::Normal).unwrap();
        let f = plan_esp32s3_lo(2_250_000_000, LoMode::FiveSixths).unwrap();
        assert_eq!(n.lo_hz, 2_250_000_000);
        assert_eq!(f.lo_hz, 2_250_000_000);
        assert_eq!(f.pll_hz, 2_700_000_000);
    }

    #[test]
    fn rejects_out_of_range_frequencies() {
        assert!(plan_esp32s3_lo(1_840_000_000, LoMode::Auto).is_none());
        assert!(plan_esp32s3_lo(2_800_000_000, LoMode::Auto).is_none());
        assert!(plan_esp32s3_lo(2_400_000_000, LoMode::FiveSixths).is_none());
        assert!(plan_esp32s3_lo(2_200_000_000, LoMode::Normal).is_none());
    }
}
