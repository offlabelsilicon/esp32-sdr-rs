//! `ESP32-S3` dual-core gapless `CC2510` `TURBO-1M` (`1.0 Mbps` MSK) receiver.
//!
//! Core 0 runs continuous 2-bank `16 MS/s` circular RX with energy burst gating on
//! channel 75 (`2,475 MHz`); Core 1 demodulates isolated bursts with IRAM PIE FM
//! discrimination and computes packet delivery rate (PDR).

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::BurstQueue;
use sdr_cc2510::{Cc2510Profile, Cc2510Scratch, DEFAULT_SYNC16, demod_iq10_window_with};
use sdr_core::dsp::{BurstExtractor, BurstGateConfig};
use static_cell::ConstStaticCell;

const MAX_BURST_WORDS: usize = 5_120; // 320 us @ 16 MS/s
static BURST_Q: BurstQueue<MAX_BURST_WORDS, 4> = BurstQueue::new();
static EXTRACTOR: ConstStaticCell<BurstExtractor<MAX_BURST_WORDS>> =
    ConstStaticCell::new(BurstExtractor::new());
static CC_SCRATCH: ConstStaticCell<Cc2510Scratch> = ConstStaticCell::new(Cc2510Scratch::new());
static CORE1_STACK: ConstStaticCell<Stack<8_192>> = ConstStaticCell::new(Stack::new());

static OK_PKTS: AtomicU32 = AtomicU32::new(0);
static FIRST_SEQ: AtomicU32 = AtomicU32::new(u32::MAX);
static LAST_SEQ: AtomicU32 = AtomicU32::new(0);
static LAST_CFO: AtomicI32 = AtomicI32::new(0);

#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "cc2510-rx",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    let (mut prod, mut cons) = BURST_Q.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let scratch = CC_SCRATCH.take();
            loop {
                if !cons.try_consume(|words, _| {
                    demod_iq10_window_with(
                        Esp32S3Pie,
                        Cc2510Profile::Turbo1m,
                        words,
                        DEFAULT_SYNC16,
                        scratch,
                        |pkt| {
                            OK_PKTS.fetch_add(1, Ordering::Relaxed);
                            LAST_CFO.store(i32::from(pkt.cfo_khz), Ordering::Relaxed);
                            let pay = pkt.payload_bytes();
                            if pay.len() >= 15 {
                                let seq = u32::from_le_bytes([pay[11], pay[12], pay[13], pay[14]]);
                                let _ = FIRST_SEQ.compare_exchange(
                                    u32::MAX,
                                    seq,
                                    Ordering::Relaxed,
                                    Ordering::Relaxed,
                                );
                                LAST_SEQ.store(seq, Ordering::Relaxed);
                            }
                        },
                    );
                }) {
                    core::hint::spin_loop();
                }
            }
        })
        .expect("start Core 1 CC2510 DSP");

    let extractor = EXTRACTOR.take();
    let _ = writeln!(
        ctx.uart,
        "[cc2510-rx] dual-core circular RX active (CC2510 TURBO-1M ch 75 / 2475 MHz)"
    );

    let mut samples_seen: u64 = 0;
    let mut overruns: u32 = 0;
    let mut bursts: u32 = 0;
    let mut drops: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        ctx.radio.stream_gapless(1_024, |raw, overrun| {
            samples_seen += raw.len() as u64;
            if overrun {
                overruns = overruns.wrapping_add(1);
            }
            extractor.push_chunk(raw, BurstGateConfig::LOW_LATENCY_ISM, |burst| {
                // Skip sub-frame noise glitches (< 128 us cannot hold a TURBO-1M packet).
                if burst.len() < 2_048 {
                    return;
                }
                bursts = bursts.wrapping_add(1);
                if !prod.try_push(burst, 0) {
                    drops = drops.wrapping_add(1);
                }
            });
            if last_stat.elapsed() >= Duration::from_secs(5) {
                let ok = OK_PKTS.swap(0, Ordering::Relaxed);
                let first = FIRST_SEQ.swap(u32::MAX, Ordering::Relaxed);
                let last = LAST_SEQ.load(Ordering::Relaxed);
                let cfo = LAST_CFO.load(Ordering::Relaxed);
                let sent_est = if first != u32::MAX && last >= first {
                    last - first + 1
                } else {
                    0
                };
                let pdr_x10 = if sent_est > 0 {
                    (u64::from(ok) * 1_000) / u64::from(sent_est)
                } else {
                    0
                };
                let msps_x10 = samples_seen / 500_000;
                let _ = writeln!(
                    ctx.uart,
                    "[cc2510-rx] 5s: rate={}.{}MS/s ovr={overruns} bursts={bursts} drops={drops} ok={ok}/{sent_est} (PDR={}.{}%) cfo={cfo:+}kHz",
                    msps_x10 / 10,
                    msps_x10 % 10,
                    pdr_x10 / 10,
                    pdr_x10 % 10
                );
                samples_seen = 0;
                overruns = 0;
                bursts = 0;
                drops = 0;
                last_stat = Instant::now();
            }
            true
        });
    }
}
