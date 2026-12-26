//! Classic `ESP32-D0WD` dual-core 1.9 GHz EU DECT RX-only listener.
//!
//! Tunes to EU DECT carrier 5 (`1,888.704 MHz`) plus a `2 MHz` low-IF offset (`1,890.704 MHz`)
//! using the `5/6` LO divider. Core 0 captures `1.024 ms` snapshots into a lock-free SPSC
//! queue while Core 1 decodes DECT A-field beacons (`Nt`, `Qt`, `Pt`).

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, init_app};
use esp32_sdr_fw::hal::spsc::BurstQueue;
use sdr_dect::afield::afield_tail40;
use sdr_dect::{DectScratch, TailType, demod_iq10_window, find_burst_window_iq10};
use static_cell::ConstStaticCell;

const CAP_SAMPLES: usize = 16_380; // 1.024 ms full aperture @ 16 MS/s
const MAX_BURST_WORDS: usize = 8_192; // up to 512 us trimmed burst per SPSC slot

// 4 x 8,192 words = 128 KiB SPSC queue (still leaves ~78 KiB free below 0x3FFE_8000).
static BURST_Q: BurstQueue<MAX_BURST_WORDS, 4> = BurstQueue::new();
static DECT_SCRATCH: ConstStaticCell<DectScratch> = ConstStaticCell::new(DectScratch::new());
static CORE1_STACK: ConstStaticCell<Stack<8_192>> = ConstStaticCell::new(Stack::new());

static NT_CNT: AtomicU32 = AtomicU32::new(0);
static QT_CNT: AtomicU32 = AtomicU32::new(0);
static PT_CNT: AtomicU32 = AtomicU32::new(0);
static OTH_CNT: AtomicU32 = AtomicU32::new(0);
static RFPI_HI: AtomicU32 = AtomicU32::new(0);
static RFPI_LO: AtomicU32 = AtomicU32::new(0);
static LAST_CFO: AtomicI32 = AtomicI32::new(0);

#[esp_hal::main]
fn main() -> ! {
    // EU carrier 5 (1888.704 MHz) + 2 MHz low-IF; gain 98% = code 70/72 (avoids code-72 cliff).
    let mut ctx = init_app(BootConfig::telemetry("esp32-dect-rx", 1_890_704, Some(98)));
    let (mut prod, mut cons) = BURST_Q.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let scratch = DECT_SCRATCH.take();
            loop {
                let consumed = cons.try_consume(|words, win_lo| {
                    demod_iq10_window(words, win_lo, true, scratch, |pkt| {
                        let hdr = pkt.header();
                        let tail = afield_tail40(&pkt.a);
                        LAST_CFO.store(pkt.cfo_hz, Ordering::Relaxed);
                        match hdr.ta {
                            TailType::Nt | TailType::NtCl => {
                                NT_CNT.fetch_add(1, Ordering::Relaxed);
                                RFPI_HI.store((tail >> 32) as u32, Ordering::Relaxed);
                                RFPI_LO.store(tail as u32, Ordering::Relaxed);
                            }
                            TailType::Qt => {
                                QT_CNT.fetch_add(1, Ordering::Relaxed);
                            }
                            TailType::Pt => {
                                PT_CNT.fetch_add(1, Ordering::Relaxed);
                            }
                            _ => {
                                OTH_CNT.fetch_add(1, Ordering::Relaxed);
                            }
                        }
                    });
                });
                if !consumed {
                    core::hint::spin_loop();
                }
            }
        })
        .expect("start Core 1 DECT DSP");

    let _ = writeln!(
        ctx.uart,
        "[dect-rx] dual-core SPSC pipeline active (Core 0=RX, Core 1=DECT)"
    );

    let mut snaps: u32 = 0;
    let mut bursts: u32 = 0;
    let mut drops: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        if let Ok(raw) = ctx.radio.capture_raw(CAP_SAMPLES) {
            snaps = snaps.wrapping_add(1);
            if let Some((lo, hi)) = find_burst_window_iq10(raw) {
                bursts = bursts.wrapping_add(1);
                if !prod.try_push(&raw[lo..hi], lo) {
                    drops = drops.wrapping_add(1);
                }
            }
        }
        if last_stat.elapsed() >= Duration::from_secs(5) {
            let nt = NT_CNT.swap(0, Ordering::Relaxed);
            let qt = QT_CNT.swap(0, Ordering::Relaxed);
            let pt = PT_CNT.swap(0, Ordering::Relaxed);
            let oth = OTH_CNT.swap(0, Ordering::Relaxed);
            let ok = nt + qt + pt + oth;
            let rfpi = (u64::from(RFPI_HI.load(Ordering::Relaxed)) << 32)
                | u64::from(RFPI_LO.load(Ordering::Relaxed));
            let cfo = LAST_CFO.load(Ordering::Relaxed);
            let duty_pct = (u64::from(snaps) * 1_024) / 50_000;
            let _ = writeln!(
                ctx.uart,
                "[dect-rx] 5s: snaps={snaps} (~{duty_pct}% RX duty) bursts={bursts} drops={drops} ok={ok} (Nt={nt} Qt={qt} Pt={pt} oth={oth}) rfpi={rfpi:010x} cfo={cfo:+}Hz"
            );
            snaps = 0;
            bursts = 0;
            drops = 0;
            last_stat = Instant::now();
        }
    }
}
