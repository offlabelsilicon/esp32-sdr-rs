//! `ESP32-S3` 2.4 GHz Enhanced `ShockBurst` (nRF24 / ESB) Primary Receiver (PRX).
//!
//! Runs gapless `16 MS/s` circular-ring reception on channel 24 (`2,424 MHz`).
//! When built with `--features tx`, replies to packets requesting acknowledgement
//! with a `40 MS/s` Auto-ACK burst using `~1 us` RX->TX turnaround; without `tx`,
//! operates as a passive ESB sniffer.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::dsp::{BurstExtractor, BurstGateConfig};
use sdr_esb::mx3::Mx3Report;
use sdr_esb::{EsbProfile, EsbScratch, demod_iq10_window_with};
#[cfg(feature = "tx")]
use sdr_esb::{build_ack_bits, modulate_bits_40msps_dac_iq10_with};
use static_cell::ConstStaticCell;

const MAX_BURST_WORDS: usize = 4_096;
const PROFILE: EsbProfile = EsbProfile {
    addr: Mx3Report::DEFAULT_ADDR,
    max_addr_err: 1,
    gate: BurstGateConfig::LOW_LATENCY_ISM,
};

static EXTRACTOR: ConstStaticCell<BurstExtractor<MAX_BURST_WORDS>> =
    ConstStaticCell::new(BurstExtractor::new());
static SCRATCH: ConstStaticCell<EsbScratch> = ConstStaticCell::new(EsbScratch::new());

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "esb-prx",
        2_424_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    ctx.radio.set_tx_wideband(true);
    let extractor = EXTRACTOR.take();
    let scratch = SCRATCH.take();

    let _ = writeln!(
        ctx.uart,
        "[esb-prx] active on ch 24 (2424 MHz) auto_ack={}",
        cfg!(feature = "tx")
    );

    let mut rx_ok: u32 = 0;
    let mut acks_sent: u32 = 0;
    let mut overruns: u32 = 0;
    let mut ack_min: u64 = u64::MAX;
    let mut ack_max: u64 = 0;
    let mut ack_sum: u64 = 0;
    let mut last_demod_us: u64 = 0;
    let mut last_tx_us: u64 = 0;
    let mut last_cfo: i16 = 0;
    let mut last_stat = Instant::now();

    loop {
        let mut pending_ack: Option<(u8, Instant)> = None;
        let mut chunks: u32 = 0;
        let mut stat_due = false;
        ctx.radio.stream_gapless(256, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            extractor.push_chunk(raw, PROFILE.gate, |burst| {
                if pending_ack.is_none() {
                    let rx_done = Instant::now();
                    demod_iq10_window_with(
                        Esp32S3Pie,
                        burst,
                        PROFILE.addr,
                        PROFILE.max_addr_err,
                        scratch,
                        |pkt| {
                            if pending_ack.is_none() && pkt.len > 0 {
                                rx_ok = rx_ok.wrapping_add(1);
                                last_cfo = pkt.cfo_khz;
                                if !pkt.no_ack {
                                    last_demod_us = rx_done.elapsed().as_micros();
                                    pending_ack = Some((pkt.pid, rx_done));
                                }
                            }
                        },
                    );
                }
            });
            if chunks.is_multiple_of(64) && last_stat.elapsed() >= Duration::from_secs(5) {
                stat_due = true;
            }
            pending_ack.is_none() && !stat_due
        });

        #[cfg(feature = "tx")]
        if let Some((pid, rx_done)) = pending_ack {
            let ack_bits = build_ack_bits(PROFILE.addr, pid, true);
            let t_tx = Instant::now();
            if ctx
                .radio
                .transmit_dac_in_place(None, |bank| {
                    modulate_bits_40msps_dac_iq10_with(Esp32S3Pie, &ack_bits, 192, bank)
                })
                .is_ok()
            {
                last_tx_us = t_tx.elapsed().as_micros();
                let turn_us = rx_done.elapsed().as_micros();
                acks_sent = acks_sent.wrapping_add(1);
                ack_min = ack_min.min(turn_us);
                ack_max = ack_max.max(turn_us);
                ack_sum = ack_sum.saturating_add(turn_us);
            }
            extractor.reset_burst();
        }
        #[cfg(not(feature = "tx"))]
        let _ = (
            &pending_ack,
            &mut acks_sent,
            &mut ack_min,
            &mut ack_max,
            &mut ack_sum,
            &mut last_tx_us,
        );

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let avg = if acks_sent > 0 {
                ack_sum / u64::from(acks_sent)
            } else {
                0
            };
            let min_disp = if acks_sent > 0 { ack_min } else { 0 };
            let _ = writeln!(
                ctx.uart,
                "[esb-prx] 5s: rx={rx_ok} acks={acks_sent} ({}/s) ovr={overruns} turn_us min={min_disp} avg={avg} max={ack_max} (demod={last_demod_us} ack_tx={last_tx_us}) cfo={last_cfo:+}kHz",
                acks_sent / 5
            );
            rx_ok = 0;
            acks_sent = 0;
            overruns = 0;
            ack_min = u64::MAX;
            ack_max = 0;
            ack_sum = 0;
            last_stat = Instant::now();
        }
    }
}
