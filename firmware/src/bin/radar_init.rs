//! `ESP32-S3` `80.000 MS/s` cycle-exact Zadoff-Chu Two-Way Time-of-Flight (TWR) ranging
//! and bistatic CIR / micro-Doppler initiator.
//!
//! Transmits direct `80 MS/s` `ZC-256` (`u = 29`) ping bursts (`4.8 us` air time) on
//! channel 75 (`2,475 MHz`) with both RX and TX analog filters wide open, captures the
//! `radar_resp` reply scheduled `355.000 us` (`28,400` 80 MHz ticks) later, recovers the
//! responder's fractional-sample timing from Pulse 1's cyclic shift, and reports sub-ns
//! `ToF`, 16-tap `12.5 ns` CIR, and micro-Doppler velocity.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_radar::{
    DOPPLER_PULSES, MicroDopplerTracker, RADAR_PING_DAC_80M, RadarScratch,
    build_radar_ping_dac_80m, decode_frac_telemetry, detect_radar_frame_with, isqrt_u64,
};
use static_cell::ConstStaticCell;

/// Exact ratio `240.000 MHz CPU / 80.000 MHz ADC&DAC = 3`.
const CC_PER_TICK_80M: u32 = 3;
/// Turnaround scheduled by responder (`28,400` ticks @ `80 MHz` = `355.000 us`).
const REPLY_DELAY_TICKS_80M: u32 = 28_400;
const RADAR_TX_AMP: i16 = 180;
const MIN_PSR_Q4: i16 = 176; // 11.0 dB peak-to-sidelobe ratio

static SCRATCH: ConstStaticCell<RadarScratch> = ConstStaticCell::new(RadarScratch::new());
static TX_DAC: ConstStaticCell<[u32; RADAR_PING_DAC_80M]> =
    ConstStaticCell::new([0u32; RADAR_PING_DAC_80M]);

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("radar-init", 2_475_000, Some(35)));
    ctx.radio.set_rx_wideband_40m(true, 0);
    ctx.radio.set_tx_wideband(true);

    let scratch = SCRATCH.take();
    let tx_dac = TX_DAC.take();
    let n_dac = build_radar_ping_dac_80m(RADAR_TX_AMP, tx_dac);
    let _ = writeln!(
        ctx.uart,
        "[sdr-radar-init] 80.000 MS/s ZC-256 (u=29) TWR + CIR/Doppler active (ch75=2475MHz ping={n_dac}w reply_delay={REPLY_DELAY_TICKS_80M}t=355us bb_filt={:?})",
        ctx.radio.read_bb_filters()
    );

    let mut doppler = MicroDopplerTracker::new();
    let mut cal_q8_sum: i64 = 0;
    let mut cal_cnt: i64 = 0;
    let mut cal_offset_q8: i32 = 0;
    let mut calibrated = false;

    let mut batch_tof = [0i32; DOPPLER_PULSES];
    let mut batch_n: usize = 0;
    let mut batch_start = Instant::now();
    let mut total_ok: u32 = 0;
    let mut total_tries: u32 = 0;
    let mut win_ok: u32 = 0;
    let mut win_tries: u32 = 0;
    let mut win_tof_sum: i64 = 0;
    let mut win_tof_n: i64 = 0;
    let mut last_print = Instant::now();

    loop {
        total_tries = total_tries.wrapping_add(1);
        win_tries = win_tries.wrapping_add(1);

        if let Ok(tx1_cc) = ctx.radio.transmit_raw_dac_80m_ccount(None, tx_dac) {
            let rx2_target = tx1_cc.wrapping_add((REPLY_DELAY_TICKS_80M - 256) * CC_PER_TICK_80M);
            if let Ok((rx2_buf_cc, raw)) = ctx.radio.capture_raw_80m_ccount(Some(rx2_target), 1_280)
                && let Some(det) = detect_radar_frame_with(Esp32S3Pie, raw, MIN_PSR_Q4, scratch)
                && det.psr1_db_q4 >= MIN_PSR_Q4
            {
                let resp_frac_q8 = decode_frac_telemetry(det.telemetry_byte);
                let elapsed_cc = i64::from(rx2_buf_cc.wrapping_sub(tx1_cc) as i32);
                let elapsed_q8 = (elapsed_cc * 256 + 1) / i64::from(CC_PER_TICK_80M);
                let raw_rtt_q8 = elapsed_q8
                    + (det.sample_offset as i64 - i64::from(REPLY_DELAY_TICKS_80M)) * 256
                    + i64::from(det.frac_q8)
                    + i64::from(resp_frac_q8);

                if raw_rtt_q8 > -512 * 256 && raw_rtt_q8 < 2_048 * 256 {
                    total_ok = total_ok.wrapping_add(1);
                    win_ok = win_ok.wrapping_add(1);
                    let last_cir = det.cir_profile_16;
                    let pulse0_psr_q4 = det.psr_db_q4;
                    let telem_psr_q4 = det.psr1_db_q4;
                    let last_raw_q8 = raw_rtt_q8;
                    doppler.push_tap(det.mp_tap_ref_wide);

                    if calibrated {
                        let net_q8 = raw_rtt_q8 - i64::from(cal_offset_q8);
                        // One-way ToF in picoseconds at 80 MS/s (12,500 ps/tick -> 12,500 / 512 per Q8).
                        let tof_ps = ((net_q8 * 12_500) / 512) as i32;
                        batch_tof[batch_n] = tof_ps;
                        batch_n += 1;
                        win_tof_sum += i64::from(tof_ps);
                        win_tof_n += 1;

                        if batch_n >= DOPPLER_PULSES {
                            let batch_us = batch_start.elapsed().as_micros().max(1);
                            let prf_hz = ((DOPPLER_PULSES as u64 * 1_000_000) / batch_us)
                                .clamp(10, 10_000) as u32;
                            let mut sum: i64 = 0;
                            let mut b_min = i32::MAX;
                            let mut b_max = i32::MIN;
                            for &v in &batch_tof {
                                sum += i64::from(v);
                                b_min = b_min.min(v);
                                b_max = b_max.max(v);
                            }
                            let mean = (sum / (DOPPLER_PULSES as i64)) as i32;
                            let mut var: u64 = 0;
                            for &v in &batch_tof {
                                let d = i64::from(v - mean);
                                var += (d * d) as u64;
                            }
                            let std_ps = isqrt_u64(var / (DOPPLER_PULSES as u64));
                            let dop = doppler.analyze_with(Esp32S3Pie, prf_hz);
                            batch_n = 0;
                            batch_start = Instant::now();

                            if last_print.elapsed() >= Duration::from_secs(1) {
                                let dt_ms = last_print.elapsed().as_millis().max(1);
                                let rate_hz = (u64::from(win_ok) * 1_000) / dt_ms;
                                let avg1s_ps = (win_tof_sum / win_tof_n.max(1)) as i32;
                                let avg_sign = if avg1s_ps < 0 { '-' } else { '+' };
                                let avg_abs = avg1s_ps.unsigned_abs();
                                let avg_cm = (avg1s_ps * 3) / 100;
                                let std_cm_x10 = (std_ps * 3) / 10;
                                let f_sign = if dop.peak_dhz < 0 { '-' } else { '+' };
                                let f_abs = dop.peak_dhz.unsigned_abs();
                                let _ = writeln!(
                                    ctx.uart,
                                    "[sdr-radar80] {rate_hz}Hz (1s={win_ok}/{win_tries} tot={total_ok}/{total_tries}) ToF_1s={avg_sign}{}.{:02}ns ({:+}cm) std1={}.{:02}ns ({}.{}cm) rng=[{},{}]ps psr={}.{}dB/{}.{}dB raw_q8={last_raw_q8} | dop({prf_hz}Hz): f={f_sign}{}.{}Hz v={:+}cm/s snr={}.{}dB mot={}",
                                    avg_abs / 1_000,
                                    (avg_abs % 1_000) / 10,
                                    avg_cm,
                                    std_ps / 1_000,
                                    (std_ps % 1_000) / 10,
                                    std_cm_x10 / 10,
                                    std_cm_x10 % 10,
                                    b_min,
                                    b_max,
                                    pulse0_psr_q4 >> 4,
                                    ((pulse0_psr_q4 & 15) * 10) >> 4,
                                    telem_psr_q4 >> 4,
                                    ((telem_psr_q4 & 15) * 10) >> 4,
                                    f_abs / 10,
                                    f_abs % 10,
                                    dop.velocity_cm_s,
                                    dop.motion_snr_db_q4 >> 4,
                                    ((dop.motion_snr_db_q4 & 15) * 10) >> 4,
                                    dop.motion_detected
                                );
                                let _ = writeln!(
                                    ctx.uart,
                                    "[sdr-radar80] CIR16(12.5ns=3.75m/tap): [{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3},{:3}]",
                                    last_cir[0],
                                    last_cir[1],
                                    last_cir[2],
                                    last_cir[3],
                                    last_cir[4],
                                    last_cir[5],
                                    last_cir[6],
                                    last_cir[7],
                                    last_cir[8],
                                    last_cir[9],
                                    last_cir[10],
                                    last_cir[11],
                                    last_cir[12],
                                    last_cir[13],
                                    last_cir[14],
                                    last_cir[15]
                                );
                                #[cfg(feature = "ota-dump")]
                                {
                                    let mut pk = 0usize;
                                    let mut pk_m = 0u64;
                                    for (i, c) in scratch.cir.iter().enumerate() {
                                        let m = c.mag_sq();
                                        if m > pk_m {
                                            pk_m = m;
                                            pk = i;
                                        }
                                    }
                                    let _ = write!(
                                        ctx.uart,
                                        "[ota-cir24] psr_q4={pulse0_psr_q4} taps="
                                    );
                                    for rel in -2isize..22 {
                                        let idx = (pk as isize + rel).rem_euclid(256) as usize;
                                        if rel > -2 {
                                            let _ = write!(ctx.uart, ",");
                                        }
                                        let _ = write!(ctx.uart, "{}", scratch.cir[idx].mag_sq());
                                    }
                                    let _ = writeln!(ctx.uart);
                                }
                                win_ok = 0;
                                win_tries = 0;
                                win_tof_sum = 0;
                                win_tof_n = 0;
                                last_print = Instant::now();
                            }
                        }
                    } else {
                        cal_q8_sum += raw_rtt_q8;
                        cal_cnt += 1;
                        if cal_cnt >= 64 {
                            cal_offset_q8 = (cal_q8_sum / cal_cnt) as i32;
                            calibrated = true;
                            batch_start = Instant::now();
                            last_print = Instant::now();
                            win_ok = 0;
                            win_tries = 0;
                            let pipe_ns_x10 = (i64::from(cal_offset_q8) * 125) / 512;
                            let _ = writeln!(
                                ctx.uart,
                                "[sdr-radar-init] 80MHz zero-cal locked ({cal_cnt} ranges): hw_pipeline_q8={cal_offset_q8} (one-way={}.{}ns)",
                                pipe_ns_x10 / 10,
                                (pipe_ns_x10 % 10).abs()
                            );
                        }
                    }
                }
            }
        }
        if !calibrated && last_print.elapsed() >= Duration::from_secs(2) {
            let _ = writeln!(
                ctx.uart,
                "[sdr-radar-init] 80MHz calibrating 2s: tries={win_tries} ok={win_ok}"
            );
            win_tries = 0;
            win_ok = 0;
            last_print = Instant::now();
        }
    }
}
