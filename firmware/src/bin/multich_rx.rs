//! Dual-core `ESP32-S3` fixed-LO 4-protocol simultaneous wideband SDR receiver.
//!
//! Parks the LO at `2,475.000 MHz` (`16 MS/s` wideband capture = `2,467..2,483 MHz`,
//! zero retuning) and simultaneously receives four distinct wireless protocols across
//! `10 MHz` of spectrum from the same IQ stream:
//! - **Ch 0 (`-5 MHz` = `2,470 MHz`):** TI `CC2510` `TURBO-1M` (`1.0 Mbps` MSK)
//! - **Ch 1 (`+1 MHz` = `2,476 MHz`):** `sdr-link` `MSK-2M` (`2.0 Mbps` + HW AES-128-CCM)
//! - **Ch 2 (` 0 MHz` = `2,475 MHz`):** IEEE 802.15.4 `Zigbee` ch 25 (`250 kbps` O-QPSK DSSS)
//! - **Ch 3 (`+5 MHz` = `2,480 MHz`):** Bluetooth Low Energy `BLE` adv ch 39 (`LE 1M` CRC-24)

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::BurstQueue;
use sdr_ble::{BleModem, BleProfile, BleScratch, CH_ADV_39};
use sdr_cc2510::{Cc2510Profile, Cc2510Scratch, DEFAULT_SYNC16, demod_iq10_window_with};
use sdr_core::dsp::{BurstExtractor, BurstGateConfig};
use sdr_core::{DdcChannel, Sample, StreamingRxModem, channel_band_peak_64, spectral_router_64};
use sdr_link::{DEFAULT_MSK_MAX_WIRE, Mcs, MskModem, MskProfile, MskScratch, ROOT_ADDR};
use sdr_zigbee::{ZigbeeModem, ZigbeeProfile, ZigbeeRxState};
use static_cell::ConstStaticCell;

const NET_ID: u16 = 0x1337;
const ZIGBEE_PAN: u16 = 0x1A2B;
const MAX_WB_WORDS: usize = 5_120; // 320 us @ 16 MS/s

static WB_Q: BurstQueue<MAX_WB_WORDS, 2> = BurstQueue::new();
static WB_EX: ConstStaticCell<BurstExtractor<MAX_WB_WORDS>> =
    ConstStaticCell::new(BurstExtractor::new());
static DDC_BUF: ConstStaticCell<[u32; MAX_WB_WORDS]> = ConstStaticCell::new([0; MAX_WB_WORDS]);
static CC_SCRATCH: ConstStaticCell<Cc2510Scratch> = ConstStaticCell::new(Cc2510Scratch::new());
static MSK_SCRATCH: ConstStaticCell<MskScratch<MAX_WB_WORDS, 0, DEFAULT_MSK_MAX_WIRE, 0>> =
    ConstStaticCell::new(MskScratch::new());
static BLE_SCRATCH: ConstStaticCell<BleScratch<MAX_WB_WORDS>> =
    ConstStaticCell::new(BleScratch::new());
static ZB_STATE: ConstStaticCell<ZigbeeRxState> = ConstStaticCell::new(ZigbeeRxState::new());
static CORE1_STACK: ConstStaticCell<Stack<12_288>> = ConstStaticCell::new(Stack::new());

static CNT_CC2510: AtomicU32 = AtomicU32::new(0);
static CNT_LINK: AtomicU32 = AtomicU32::new(0);
static CNT_BLE: AtomicU32 = AtomicU32::new(0);
static CNT_BURSTS: AtomicU32 = AtomicU32::new(0);
static LAST_CC_SEQ: AtomicU32 = AtomicU32::new(0);
static LAST_LINK_SEQ: AtomicU32 = AtomicU32::new(0);
static LAST_BLE_SEQ: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ota-dump")]
static ZB_PSD: [AtomicU32; 256] = [const { AtomicU32::new(0) }; 256];

#[cfg(feature = "ota-dump")]
mod ota_dump {
    use core::sync::atomic::{AtomicU32, Ordering};
    use esp32_sdr_fw::hal::pie::Esp32S3Pie;
    use sdr_core::{Complex32, DspAccel, Sample};

    pub static FDM: [AtomicU32; 256] = [const { AtomicU32::new(0) }; 256];
    pub static FDM_STATE: AtomicU32 = AtomicU32::new(0);

    #[inline(never)]
    pub fn compute_psd256_atomic(words: &[u32], out: &[AtomicU32; 256]) {
        for slot in out {
            slot.store(0, Ordering::Relaxed);
        }
        let mut buf = [Complex32::ZERO; 256];
        let mut n_avg = 0u32;
        let mut off = 0usize;
        while off + 256 <= words.len() && n_avg < 4 {
            let mut si = 0i32;
            let mut sq = 0i32;
            for &w in &words[off..off + 256] {
                let s = Sample::from_esp_iq10(w);
                si += i32::from(s.re);
                sq += i32::from(s.im);
            }
            let dc_i = si >> 8;
            let dc_q = sq >> 8;
            for k in 0..256 {
                let s = Sample::from_esp_iq10(words[off + k]);
                let w_tri = if k < 128 {
                    (k as i32) + 1
                } else {
                    (256 - k) as i32
                };
                buf[k] = Complex32::new(
                    ((i32::from(s.re) - dc_i) * w_tri) >> 6,
                    ((i32::from(s.im) - dc_q) * w_tri) >> 6,
                );
            }
            let _ = Esp32S3Pie.fft_bfp(&mut buf);
            for (k, slot) in out.iter().enumerate() {
                let shifted = (k + 128) & 255;
                let v = (buf[shifted].mag_sq() >> 2).min(u64::from(u32::MAX)) as u32;
                slot.fetch_add(v, Ordering::Relaxed);
            }
            off += 256;
            n_avg += 1;
        }
    }

    #[inline(never)]
    pub fn maybe_capture_fdm(words: &[u32]) {
        if FDM_STATE.load(Ordering::Relaxed) != 0 || words.len() < 1_024 {
            return;
        }
        let start = (words.len() / 4).min(words.len() - 1_024);
        compute_psd256_atomic(&words[start..], &FDM);
        FDM_STATE.store(1, Ordering::Release);
    }
}

/// Quick `< 2 us` DC-removed 4-tap baseband-vs-wideband AC power classifier separating
/// on-center `2 MHz`-wide `Zigbee` (`0 MHz`, first null at `4 MHz` passes `> 85%` of
/// O-QPSK power) from off-center 3-protocol FDM bursts (`-5 / +1 / +5 MHz`).
fn is_baseband_zigbee(raw: &[u32]) -> bool {
    let win = &raw[..raw.len().min(1_024)];
    if win.len() < 256 {
        return false;
    }
    // Slice-length-invariant DC estimate so chunks > 1,024 words never inflate `mi`/`mq`
    // and self-trigger false Zigbee classification.
    let mut dci = 0i32;
    let mut dcq = 0i32;
    let mut dc_cnt = 0i32;
    let mut dc_idx = 0usize;
    while dc_idx < win.len() {
        let smp = Sample::from_esp_iq10(win[dc_idx]);
        dci += i32::from(smp.re);
        dcq += i32::from(smp.im);
        dc_cnt += 1;
        dc_idx += 64;
    }
    let mi = dci / dc_cnt.max(1);
    let mq = dcq / dc_cnt.max(1);

    let mut bb_pwr = 0u32;
    let mut tot_pwr = 0u32;
    let mut blk_cnt = 0u32;
    let mut blk_idx = 0usize;
    while blk_idx + 3 < win.len() {
        let mut sr = 0i32;
        let mut si = 0i32;
        for tap in 0..4usize {
            let smp = Sample::from_esp_iq10(win[blk_idx + tap]);
            let re = i32::from(smp.re) - mi;
            let im = i32::from(smp.im) - mq;
            sr += re;
            si += im;
            tot_pwr = tot_pwr.saturating_add((re * re + im * im) as u32);
        }
        let br = sr >> 2;
        let bi = si >> 2;
        bb_pwr = bb_pwr.saturating_add(((br * br + bi * bi) as u32) << 2);
        blk_cnt += 1;
        blk_idx += 32;
    }
    // On-center Zigbee O-QPSK concentrates >85% of AC power in the 4-tap baseband
    // boxcar, whereas the 3-carrier FDM burst (-5/+1/+5 MHz) sits below ~55%.
    bb_pwr > blk_cnt.saturating_mul(2_500)
        && bb_pwr.saturating_mul(100) > tot_pwr.saturating_mul(78)
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry("multich-rx", 2_475_000, Some(40)));
    warn_example_key(&mut ctx.uart);
    let (mut prod, mut cons) = WB_Q.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let ddc_buf = DDC_BUF.take();
            let cc_scratch = CC_SCRATCH.take();
            let msk_scratch = MSK_SCRATCH.take();
            let ble_scratch = BLE_SCRATCH.take();

            let mut ddc_cc = DdcChannel::new(-5_000, 16_000_000);
            let mut ddc_link = DdcChannel::new(1_000, 16_000_000);
            let mut ddc_ble = DdcChannel::new(5_000, 16_000_000);

            let msk_modem: MskModem<MAX_WB_WORDS, 0, DEFAULT_MSK_MAX_WIRE, 0> = MskModem;
            let mut msk_prof = MskProfile::new(Mcs::Msk2m, NET_ID);
            msk_prof.key = Some(INSECURE_EXAMPLE_AES128_KEY);
            let ble_modem: BleModem<MAX_WB_WORDS> = BleModem;
            let ble_prof = BleProfile::advertising(CH_ADV_39);

            let mut pwr = [0u64; 64];

            loop {
                let consumed = cons.try_consume(|words, _| {
                    CNT_BURSTS.fetch_add(1, Ordering::Relaxed);
                    let probe_off = (words.len() / 3).min(words.len().saturating_sub(64));
                    let avg = spectral_router_64(Esp32S3Pie, &words[probe_off..], &mut pwr);
                    let p_cc = channel_band_peak_64(&pwr, -5_000, 1_000);
                    let p_link = channel_band_peak_64(&pwr, 1_000, 1_000);
                    let p_ble = channel_band_peak_64(&pwr, 5_000, 1_000);

                    if p_cc > avg.saturating_mul(2) {
                        ddc_cc.reset();
                        let n = ddc_cc.process_iq10(Esp32S3Pie, words, ddc_buf);
                        let _ = demod_iq10_window_with(
                            Esp32S3Pie,
                            Cc2510Profile::Turbo1m,
                            &ddc_buf[..n],
                            DEFAULT_SYNC16,
                            cc_scratch,
                            |pkt| {
                                CNT_CC2510.fetch_add(1, Ordering::Relaxed);
                                if pkt.len > 0 {
                                    LAST_CC_SEQ.store(u32::from(pkt.payload[0]), Ordering::Relaxed);
                                }
                            },
                        );
                    }

                    if p_link > avg.saturating_mul(2) {
                        ddc_link.reset();
                        let n = ddc_link.process_iq10(Esp32S3Pie, words, ddc_buf);
                        let _ = msk_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            msk_prof,
                            &ddc_buf[..n],
                            msk_scratch,
                            |f, _| {
                                if f.hdr.dst_addr == ROOT_ADDR {
                                    CNT_LINK.fetch_add(1, Ordering::Relaxed);
                                    LAST_LINK_SEQ.store(u32::from(f.hdr.seq), Ordering::Relaxed);
                                }
                            },
                        );
                    }

                    if p_ble > avg.saturating_mul(2) {
                        ddc_ble.reset();
                        let n = ddc_ble.process_iq10(Esp32S3Pie, words, ddc_buf);
                        let _ = ble_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            ble_prof,
                            &ddc_buf[..n],
                            ble_scratch,
                            |pkt, _| {
                                CNT_BLE.fetch_add(1, Ordering::Relaxed);
                                if pkt.payload_len >= 10 {
                                    let idx = usize::from(pkt.payload_len) - 1;
                                    LAST_BLE_SEQ
                                        .store(u32::from(pkt.payload[idx]), Ordering::Relaxed);
                                }
                            },
                        );
                    }
                    #[cfg(feature = "ota-dump")]
                    if CNT_CC2510.load(Ordering::Relaxed) > 0
                        && CNT_LINK.load(Ordering::Relaxed) > 0
                        && CNT_BLE.load(Ordering::Relaxed) > 0
                    {
                        ota_dump::maybe_capture_fdm(words);
                    }
                });
                if !consumed {
                    core::hint::spin_loop();
                }
            }
        })
        .expect("start Core 1 Multi-Channel SDR");

    let wb_ex = WB_EX.take();
    let zb_state = ZB_STATE.take();
    let zb_modem = ZigbeeModem;
    let zb_prof = ZigbeeProfile::with_pan(ZIGBEE_PAN);
    zb_modem.reset(zb_state);

    let wb_gate = BurstGateConfig {
        stride: 4,
        min_peak: 16_384,
        contrast_num: 3,
        contrast_den: 1,
        hang_blocks: 2,
    };
    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        wb_ex.push_chunk(raw, wb_gate, |_| {});
        warm_chunks += 1;
        warm_chunks < 64
    });

    let _ = writeln!(
        ctx.uart,
        "[multich-rx] fixed-LO 2475.000 MHz (16 MS/s) 4-protocol simultaneous SDR active:"
    );
    let _ = writeln!(
        ctx.uart,
        "[multich-rx]   Ch0=-5MHz(2470MHz CC2510-1M) | Ch1=+1MHz(2476MHz sdr-link-CCM) | Ch2=0MHz(2475MHz Zigbee-ch25) | Ch3=+5MHz(2480MHz BLE-ch39)"
    );

    let mut cnt_zb: u32 = 0;
    let mut last_zb_seq: u8 = 0;
    let mut q_drops: u32 = 0;
    let mut dma_ovr: u32 = 0;
    let mut zb_hang: u8 = 0;
    #[cfg(feature = "ota-dump")]
    let mut zb_dumped = false;
    #[cfg(feature = "ota-dump")]
    let mut zb_psd_ready = false;
    let mut last_stat = Instant::now();

    loop {
        ctx.radio.stream_gapless(1_024, |raw, ovr| {
            if ovr {
                dma_ovr = dma_ovr.wrapping_add(1);
            }
            if !wb_ex.in_burst() && is_baseband_zigbee(raw) {
                zb_hang = 3;
            }
            if zb_hang > 0 {
                zb_hang -= 1;
                let mut got_zb = false;
                let _ = zb_modem.push_iq10(zb_prof, raw, zb_state, |mac, _| {
                    if mac.hdr.dst_pan == Some(ZIGBEE_PAN) {
                        cnt_zb = cnt_zb.wrapping_add(1);
                        last_zb_seq = mac.hdr.seq;
                        got_zb = true;
                    }
                });
                #[cfg(feature = "ota-dump")]
                if got_zb && !zb_dumped && !zb_psd_ready {
                    ota_dump::compute_psd256_atomic(raw, &ZB_PSD);
                    zb_psd_ready = true;
                }
            } else {
                wb_ex.push_chunk(raw, wb_gate, |burst| {
                    if burst.len() >= 1_024 && !prod.try_push(burst, 0) {
                        q_drops = q_drops.wrapping_add(1);
                    }
                });
            }
            // Exit only on the 2 s telemetry boundary while idle (never mid-burst).
            last_stat.elapsed() < Duration::from_secs(2) || wb_ex.in_burst() || zb_hang > 0
        });

        if last_stat.elapsed() >= Duration::from_secs(2) {
            #[cfg(feature = "ota-dump")]
            if ota_dump::FDM_STATE.load(Ordering::Acquire) == 1 {
                let _ = write!(ctx.uart, "[ota-fdm256] bins=");
                for (i, slot) in ota_dump::FDM.iter().enumerate() {
                    if i > 0 {
                        let _ = write!(ctx.uart, ",");
                    }
                    let _ = write!(ctx.uart, "{}", slot.load(Ordering::Relaxed));
                }
                let _ = writeln!(ctx.uart);
                ota_dump::FDM_STATE.store(2, Ordering::Release);
            }
            #[cfg(feature = "ota-dump")]
            if zb_psd_ready && !zb_dumped {
                let _ = write!(ctx.uart, "[ota-zb256] bins=");
                for (i, slot) in ZB_PSD.iter().enumerate() {
                    if i > 0 {
                        let _ = write!(ctx.uart, ",");
                    }
                    let _ = write!(ctx.uart, "{}", slot.load(Ordering::Relaxed));
                }
                let _ = writeln!(ctx.uart);
                zb_dumped = true;
            }
            let cc = CNT_CC2510.load(Ordering::Relaxed);
            let lk = CNT_LINK.load(Ordering::Relaxed);
            let bl = CNT_BLE.load(Ordering::Relaxed);
            let br = CNT_BURSTS.swap(0, Ordering::Relaxed);
            let _ = writeln!(
                ctx.uart,
                "[multich-rx] fixed-LO(2475MHz): CC2510@2470={cc}(seq={}) | sdr-link-CCM@2476={lk}(seq={}) | Zigbee-ch25@2475={cnt_zb}(seq={last_zb_seq}) | BLE-ch39@2480={bl} | bursts={br} qdrop={q_drops} ovr={dma_ovr}",
                LAST_CC_SEQ.load(Ordering::Relaxed),
                LAST_LINK_SEQ.load(Ordering::Relaxed),
            );
            q_drops = 0;
            dma_ovr = 0;
            last_stat = Instant::now();
        }
    }
}
