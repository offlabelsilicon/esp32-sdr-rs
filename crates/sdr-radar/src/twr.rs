//! Two-Way Time-of-Flight (TWR) ranging math and cyclic-shift fractional telemetry codec.

/// Encodes signed fractional offset `frac_q8 in [-128..+127]` into an unsigned cyclic-shift
/// telemetry byte `0..=255` (`(frac_q8 + 128) as u8`).
#[must_use]
#[inline]
pub const fn encode_frac_telemetry(frac_q8: i16) -> u8 {
    let clamped = if frac_q8 < -128 {
        -128
    } else if frac_q8 > 127 {
        127
    } else {
        frac_q8
    };
    (clamped + 128) as u8
}

/// Decodes an unsigned cyclic-shift telemetry byte `0..=255` back to `frac_q8 in [-128..+127]`.
#[must_use]
#[inline]
pub const fn decode_frac_telemetry(byte: u8) -> i16 {
    (byte as i16) - 128
}

/// Computes one-way Time-of-Flight in **tenths of a nanosecond** (`0.1 ns` = `3 cm` units)
/// from hardware `16 MHz` SYSTIMER timestamps (`62.5 ns`/tick) and Q8 sub-sample offsets:
/// - `tx1_tick`: Initiator's `16 MHz` TX trigger tick for Pulse 0
/// - `rx2_tick`: Initiator's integer sample tick of Responder's Pulse 0 arrival
///   (`rx_buf_tick + sample_offset`)
/// - `rx2_frac_q8`: Initiator's sub-sample offset (`[-128..+127]`)
/// - `reply_delay_ticks`: Fixed integer turnaround scheduled by Responder (`tx2_tick - rx1_int_tick`)
/// - `resp_frac_q8`: Responder's fractional arrival offset (`[-128..+127]`), returned via
///   Pulse 1 cyclic-shift telemetry
/// - `cal_offset_q8`: Zero-distance hardware pipeline calibration offset in `Q8` ticks
///
/// Because the responder schedules its reply at an integer tick offset from `rx1_int`, its
/// actual turnaround is `reply_delay - resp_frac`, so:
/// `RTT = (rx2 - tx1) - (reply_delay - resp_frac) = (rx2_int - tx1 - reply_delay) + (rx2_frac + resp_frac)`.
#[must_use]
pub fn compute_tof_ns_x10(
    tx1_tick: u64,
    rx2_tick: u64,
    rx2_frac_q8: i16,
    reply_delay_ticks: u64,
    resp_frac_q8: i16,
    cal_offset_q8: i32,
) -> i32 {
    let rtt_int = (rx2_tick as i64) - (tx1_tick as i64) - (reply_delay_ticks as i64);
    let rtt_q8 =
        rtt_int * 256 + i64::from(rx2_frac_q8) + i64::from(resp_frac_q8) - i64::from(cal_offset_q8);
    // One-way ToF in 0.1 ns = rtt_q8 * (625 / (2 * 256)) = rtt_q8 * 625 / 512.
    ((rtt_q8 * 625) / 512) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn twr_tof_math_recovers_exact_distance() {
        // True one-way ToF = 10.0 ns = 0.16 ticks (RTT = 0.32 ticks = 81.92 Q8).
        // tx1 = 10_000, rx1_exact = 10_000.16 -> rx1_int = 10_000, resp_frac = +41 Q8.
        // Responder fires at tx2 = 10_000 + 16_000 = 26_000, sends telemetry(41).
        // Initiator receives at rx2_exact = 26_000.16 -> rx2_int = 26_000, rx2_frac = +41 Q8.
        let telem = encode_frac_telemetry(41);
        let resp_frac = decode_frac_telemetry(telem);
        let tof_ns_x10 = compute_tof_ns_x10(10_000, 26_000, 41, 16_000, resp_frac, 0);
        // Expected: (41 + 41) * 625 / 512 = 100 (10.0 ns = 3.00 m).
        assert!((tof_ns_x10 - 100).abs() <= 1, "got {tof_ns_x10}");
    }
}
