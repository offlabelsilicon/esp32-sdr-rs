//! Dual-core `ESP32-S3` pipelined auto-classifying encrypted `SACK` receiver (`MCS 7 / 6 / 4`).
//!
//! Core 0 captures `16 MS/s` IQ via `stream_gapless(256)` straight into a zero-copy
//! `BurstRing` (`RingGateState`) and transmits encrypted `MSK-2M` `SACK` replies. Core 1
//! classifies each burst (`OFDM` vs constant-envelope `MSK-4M`) in IRAM, runs PIE-accelerated
//! OFDM / MSK demodulation + HW AES-128-CCM decryption, and tracks a 16-packet `SackRxWindow`.

#![no_std]
#![no_main]

use core::fmt::Write;
use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::SocRadio;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::{BurstRing, RingGateState};
use sdr_core::dsp::BurstGateConfig;
use sdr_core::{DspAccel, RxMeta};
use sdr_link::{
    DEFAULT_MSK_MAX_WIRE, FrameFlags, LinkFrame, LinkHeader, MAX_MSK_AIR_BYTES, MAX_WIRE_LEN, Mcs,
    MskModem, MskProfile, MskScratch, OfdmModem, OfdmProfile, OfdmScratch, ROOT_ADDR, SackRxWindow,
    build_msk_air_bytes, encode_frame_with,
};
use static_cell::ConstStaticCell;

const NET_ID: u16 = 0x1337;
const NODE_ADDR: u16 = 0x0012;
const OFDM_TX_AMP: i16 = 196;
const MSK_TX_AMP: i16 = 192;

#[cfg(not(feature = "ota-dump"))]
const RX_RING_WORDS: usize = 16_896; // 66 KiB zero-copy ring (keeps >3.5 KiB headroom below BANK0)
#[cfg(feature = "ota-dump")]
const RX_RING_WORDS: usize = 15_360; // 60 KiB when ota-dump reserves 5.6 KiB constellation buffer
const RX_MAX_BURST_WORDS: usize = 9_600;
const MSK_MAX_WORDS: usize = 7_680;
const RX_MIN_BURST_WORDS: usize = 1_792;
const VIT_BITS: usize = 2_048;

static RX_RING: BurstRing<RX_RING_WORDS, 16> = BurstRing::new();
static OFDM_SCRATCH: ConstStaticCell<OfdmScratch<VIT_BITS>> =
    ConstStaticCell::new(OfdmScratch::new());
static MSK_SCRATCH: ConstStaticCell<MskScratch<MSK_MAX_WORDS, 0, DEFAULT_MSK_MAX_WIRE, 0>> =
    ConstStaticCell::new(MskScratch::new());
static CORE1_STACK: ConstStaticCell<Stack<10_240>> = ConstStaticCell::new(Stack::new());

static SACK_W0: AtomicU32 = AtomicU32::new(0);
static SACK_W1: AtomicU32 = AtomicU32::new(0);
static RX_OK: AtomicU32 = AtomicU32::new(0);
static RX_BYTES: AtomicU32 = AtomicU32::new(0);
static RX_BAD: AtomicU32 = AtomicU32::new(0);
static HARQ_OK: AtomicU32 = AtomicU32::new(0);
static DEC_US_SUM: AtomicU32 = AtomicU32::new(0);
static CLS_US_SUM: AtomicU32 = AtomicU32::new(0);
static MER_SUM: AtomicI32 = AtomicI32::new(0);
static C1_OFDM_DEC: AtomicU32 = AtomicU32::new(0);
static C1_MSK_DEC: AtomicU32 = AtomicU32::new(0);

#[cfg(feature = "ota-dump")]
mod ota_dump {
    use core::sync::atomic::{AtomicI32, AtomicU32, Ordering};
    use sdr_core::Complex32;

    pub const MAX_PTS: usize = 1_440;
    pub static PTS: [AtomicU32; MAX_PTS] = [const { AtomicU32::new(0) }; MAX_PTS];
    pub static STATE: AtomicU32 = AtomicU32::new(0);
    pub static COUNT: AtomicU32 = AtomicU32::new(0);
    pub static LAST_MER_Q4: AtomicI32 = AtomicI32::new(0);
    pub static LAST_CFO_KHZ: AtomicI32 = AtomicI32::new(0);

    pub fn record_sym(sym: &[Complex32; 48]) {
        if STATE.load(Ordering::Relaxed) != 0 {
            return;
        }
        let mut n = COUNT.load(Ordering::Relaxed) as usize;
        if n >= MAX_PTS {
            return;
        }
        for &c in sym {
            if n >= MAX_PTS {
                break;
            }
            let re = c.re.clamp(-32_767, 32_767) as i16 as u16;
            let im = c.im.clamp(-32_767, 32_767) as i16 as u16;
            PTS[n].store(u32::from(re) | (u32::from(im) << 16), Ordering::Relaxed);
            n += 1;
        }
        COUNT.store(n as u32, Ordering::Relaxed);
    }

    pub fn on_frame_ok(mer_q4: i16, cfo_khz: i16, is_qam64: bool) {
        if STATE.load(Ordering::Relaxed) != 0 {
            return;
        }
        if !is_qam64 {
            COUNT.store(0, Ordering::Relaxed);
            return;
        }
        LAST_MER_Q4.store(i32::from(mer_q4), Ordering::Relaxed);
        LAST_CFO_KHZ.store(i32::from(cfo_khz), Ordering::Relaxed);
        if COUNT.load(Ordering::Relaxed) as usize >= MAX_PTS {
            STATE.store(1, Ordering::Release);
        }
    }

    pub fn discard_partial(prev_count: u32) {
        if STATE.load(Ordering::Relaxed) == 0 {
            COUNT.store(prev_count, Ordering::Relaxed);
        }
    }
}

/// Pure-IRAM constant-envelope (`MSK-4M`, PAPR ~1.15x) vs multi-carrier (`OFDM`, PAPR > 2.0x)
/// classifier (`~12 us` with zero SPI Flash calls on the Core 1 decode path).
#[esp_hal::ram]
fn is_ofdm_burst_fast_iram(words: &[u32]) -> bool {
    let n8 = words.len() >> 1;
    if n8 < 320 {
        return false;
    }
    let step = (n8 >> 6).max(1);
    let mut si = 0i32;
    let mut sq = 0i32;
    let mut cnt = 0i32;
    let mut k = 0usize;
    while k < n8 && cnt < 64 {
        let w0 = words[k << 1];
        let w1 = words[(k << 1) + 1];
        si += (((w0 << 12) as i32) >> 22) + (((w1 << 12) as i32) >> 22);
        sq += (((w0 << 22) as i32) >> 22) + (((w1 << 22) as i32) >> 22);
        cnt += 1;
        k += step;
    }
    let dc_i = si / cnt.max(1);
    let dc_q = sq / cnt.max(1);

    let papr_lo = (n8 >> 2).min(n8 - 64);
    let papr_span = (n8 >> 1).max(64);
    let papr_step = (papr_span >> 6).max(1);
    let mut sum_p = 0u32;
    let mut max_p = 0u32;
    let mut cnt_p = 0u32;
    let mut idx = papr_lo;
    while cnt_p < 64 && idx < n8 {
        let w0 = words[idx << 1];
        let w1 = words[(idx << 1) + 1];
        let re = (((w0 << 12) as i32) >> 22) + (((w1 << 12) as i32) >> 22) - dc_i;
        let im = (((w0 << 22) as i32) >> 22) + (((w1 << 22) as i32) >> 22) - dc_q;
        let pwr = (re * re + im * im) as u32;
        sum_p = sum_p.saturating_add(pwr);
        if pwr > max_p {
            max_p = pwr;
        }
        cnt_p += 1;
        idx += papr_step;
    }
    let avg_p = sum_p / cnt_p.max(1);
    avg_p > 0 && max_p.saturating_mul(10) >= avg_p.saturating_mul(20)
}

fn tx_encrypted_reply(radio: &mut SocRadio, mcs: Mcs, hdr: &LinkHeader, payload: &[u8]) -> bool {
    let mut wire = [0u8; MAX_WIRE_LEN];
    let Ok(wlen) = encode_frame_with(
        Esp32S3Pie,
        hdr,
        payload,
        Some(&INSECURE_EXAMPLE_AES128_KEY),
        &mut wire,
    ) else {
        return false;
    };
    if mcs.is_ofdm() {
        let mut profile = OfdmProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: OfdmModem<256> = OfdmModem;
        let mut stream = modem.begin_tx_with(Esp32S3Pie, profile, &wire[..wlen], OFDM_TX_AMP);
        radio.transmit_stream(None, &mut stream).is_ok()
    } else {
        let mut profile = MskProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let mut air = [0u8; MAX_MSK_AIR_BYTES];
        let n_air = build_msk_air_bytes(profile, &wire[..wlen], &mut air);
        if n_air == 0 {
            return false;
        }
        let (tx_sps, dphi) = profile.tx_params();
        radio
            .transmit_dac_in_place(None, |bank| {
                Esp32S3Pie.modulate_2fsk_bytes_dac_iq10(
                    &air[..n_air],
                    tx_sps,
                    dphi,
                    MSK_TX_AMP,
                    bank,
                )
            })
            .is_ok()
    }
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "ofdm-turbo-rx",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    warn_example_key(&mut ctx.uart);
    let (mut prod, mut cons) = RX_RING.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let ofdm_scratch = OFDM_SCRATCH.take();
            let msk_scratch = MSK_SCRATCH.take();
            let ofdm_modem: OfdmModem<VIT_BITS> = OfdmModem;
            let msk_modem: MskModem<MSK_MAX_WORDS, 0, DEFAULT_MSK_MAX_WIRE, 0> = MskModem;
            let mut ofdm_prof = OfdmProfile::new(Mcs::Ofdm64Qam, NET_ID);
            ofdm_prof.key = Some(INSECURE_EXAMPLE_AES128_KEY);
            let mut msk4_prof = MskProfile::new(Mcs::Msk4m, NET_ID);
            msk4_prof.key = Some(INSECURE_EXAMPLE_AES128_KEY);

            let mut sack_rx = SackRxWindow::new();
            let mut sack_active = false;
            let mut last_pkt_at = Instant::now();
            let mut last_mcs = Mcs::Ofdm64Qam;
            let mut last_snr_db: i8 = 20;
            let mut last_src: u16 = NODE_ADDR;

            let publish_sack = |win: &SackRxWindow, snr: i8, mcs: Mcs, src: u16| {
                let w0 = u32::from(win.base_seq()) | (u32::from(win.bitmap()) << 16);
                let w1 = (1u32 << 31)
                    | u32::from(snr as u8)
                    | (u32::from(mcs.as_u8()) << 8)
                    | (u32::from(src) << 12);
                SACK_W0.store(w0, Ordering::Relaxed);
                SACK_W1.store(w1, Ordering::Release);
            };

            loop {
                let consumed = cons.try_consume(|words, _| {
                    let t0 = Instant::now();
                    let mut got_frame = false;
                    let mut handle = |frame: &LinkFrame, meta: RxMeta| {
                        if frame.hdr.dst_addr != ROOT_ADDR {
                            return;
                        }
                        got_frame = true;
                        let dec_us = t0.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
                        RX_OK.fetch_add(1, Ordering::Relaxed);
                        RX_BYTES.fetch_add(frame.payload_bytes().len() as u32, Ordering::Relaxed);
                        DEC_US_SUM.fetch_add(dec_us, Ordering::Relaxed);
                        let snr_db = (meta.snr_db_q4 >> 4).clamp(-32, 60) as i8;
                        MER_SUM.fetch_add(i32::from(snr_db), Ordering::Relaxed);
                        #[cfg(feature = "ota-dump")]
                        ota_dump::on_frame_ok(
                            meta.snr_db_q4,
                            meta.cfo_khz,
                            frame.hdr.current_mcs == Mcs::Ofdm64Qam,
                        );
                        last_snr_db = snr_db;
                        last_mcs = frame.hdr.current_mcs;
                        last_src = frame.hdr.src_addr;

                        if !sack_active || frame.hdr.seq.wrapping_sub(sack_rx.base_seq()) >= 16 {
                            sack_rx.reset_to(frame.hdr.seq);
                            sack_active = true;
                        }
                        let _ = sack_rx.record_rx(frame.hdr.seq);
                        last_pkt_at = Instant::now();

                        if !frame.hdr.flags.has(FrameFlags::FRAG) {
                            publish_sack(&sack_rx, last_snr_db, last_mcs, last_src);
                            sack_active = false;
                        }
                    };

                    let t_cls = Instant::now();
                    let is_ofdm = is_ofdm_burst_fast_iram(words);
                    let cls_us = t_cls.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
                    if is_ofdm {
                        let t_o = Instant::now();
                        let prev_h = ofdm_scratch.harq_combines();
                        #[cfg(feature = "ota-dump")]
                        let want_obs = ota_dump::STATE.load(Ordering::Relaxed) == 0;
                        #[cfg(feature = "ota-dump")]
                        if want_obs {
                            let prev_cnt = ota_dump::COUNT.load(Ordering::Relaxed);
                            let _ = ofdm_modem.demod_burst_iq10_observe_with(
                                Esp32S3Pie,
                                ofdm_prof,
                                words,
                                ofdm_scratch,
                                &mut handle,
                                ota_dump::record_sym,
                            );
                            if !got_frame {
                                ota_dump::discard_partial(prev_cnt);
                            }
                        } else {
                            let _ = ofdm_modem.demod_burst_iq10_with(
                                Esp32S3Pie,
                                ofdm_prof,
                                words,
                                ofdm_scratch,
                                &mut handle,
                            );
                        }
                        #[cfg(not(feature = "ota-dump"))]
                        let _ = ofdm_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            ofdm_prof,
                            words,
                            ofdm_scratch,
                            &mut handle,
                        );
                        if got_frame && C1_OFDM_DEC.load(Ordering::Relaxed) == 0 {
                            C1_OFDM_DEC.store(t_o.elapsed().as_micros() as u32, Ordering::Relaxed);
                        }
                        let dh = ofdm_scratch.harq_combines().wrapping_sub(prev_h);
                        if dh > 0 {
                            HARQ_OK.fetch_add(dh, Ordering::Relaxed);
                        }
                    } else {
                        let t_m = Instant::now();
                        let _ = msk_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            msk4_prof,
                            words,
                            msk_scratch,
                            &mut handle,
                        );
                        if got_frame && C1_MSK_DEC.load(Ordering::Relaxed) == 0 {
                            C1_MSK_DEC.store(t_m.elapsed().as_micros() as u32, Ordering::Relaxed);
                        }
                    }
                    if got_frame {
                        CLS_US_SUM.fetch_add(cls_us, Ordering::Relaxed);
                    } else {
                        RX_BAD.fetch_add(1, Ordering::Relaxed);
                    }
                });

                if !consumed {
                    let idle_us = if last_mcs.is_ofdm() { 6_000 } else { 3_500 };
                    if sack_active && last_pkt_at.elapsed() >= Duration::from_micros(idle_us) {
                        publish_sack(&sack_rx, last_snr_db, last_mcs, last_src);
                        sack_active = false;
                    }
                    core::hint::spin_loop();
                }
            }
        })
        .expect("start Core 1 Turbo DSP");

    let mut gate_state: RingGateState<
        '_,
        RX_RING_WORDS,
        16,
        RX_MIN_BURST_WORDS,
        RX_MAX_BURST_WORDS,
    > = RingGateState::new();
    let rx_gate = BurstGateConfig {
        stride: 4,
        min_peak: 16_384,
        contrast_num: 3,
        contrast_den: 1,
        hang_blocks: 2,
    };
    ctx.radio.set_tx_wideband(true);

    let mut warm_chunks = 0u32;
    let mut dummy_drops = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        gate_state.push_chunk(raw, rx_gate, &mut prod, &mut dummy_drops, false);
        warm_chunks += 1;
        warm_chunks < 64
    });
    gate_state.reset_burst();
    let _ = writeln!(
        ctx.uart,
        "[ofdm-turbo-rx] dual-core BurstRing OFDM+MSK4M SACK RX active (ch75=2475MHz bb_filt={:?})",
        ctx.radio.read_bb_filters()
    );

    let mut q_drops: u32 = 0;
    let mut dma_ovr: u32 = 0;
    let mut sacks_tx: u32 = 0;
    let mut tx_seq: u16 = 0;
    let mut last_stat = Instant::now();

    loop {
        let win = Instant::now();
        ctx.radio.stream_gapless(256, |raw, ovr| {
            if ovr {
                dma_ovr = dma_ovr.wrapping_add(1);
            }
            gate_state.push_chunk(raw, rx_gate, &mut prod, &mut q_drops, true);
            SACK_W1.load(Ordering::Acquire) == 0 && win.elapsed() < Duration::from_millis(250)
        });

        let w1 = SACK_W1.swap(0, Ordering::AcqRel);
        if (w1 >> 31) != 0 {
            let w0 = SACK_W0.load(Ordering::Relaxed);
            let base_seq = (w0 & 0xFFFF) as u16;
            let bitmap = ((w0 >> 16) & 0xFFFF) as u16;
            let rx_snr_db = (w1 & 0xFF) as u8 as i8;
            let mcs = Mcs::from_u8(((w1 >> 8) & 0x07) as u8);
            let dst = ((w1 >> 12) & 0xFFFF) as u16;

            let mut pay = [0u8; 4];
            pay[0..2].copy_from_slice(&base_seq.to_le_bytes());
            pay[2..4].copy_from_slice(&bitmap.to_le_bytes());
            let reply_mcs = Mcs::Msk2m;
            let hdr = LinkHeader {
                net_id: NET_ID,
                flags: FrameFlags(FrameFlags::SACK | FrameFlags::ENC),
                current_mcs: reply_mcs,
                peer_mcs_hint: mcs,
                src_addr: ROOT_ADDR,
                dst_addr: dst,
                seq: tx_seq,
                rx_snr_db,
                payload_len: 4,
                csa: None,
                epoch: Some(1),
            };
            tx_seq = tx_seq.wrapping_add(1);
            if tx_encrypted_reply(&mut ctx.radio, reply_mcs, &hdr, &pay) {
                sacks_tx = sacks_tx.wrapping_add(1);
            }
            gate_state.reset_burst();
        }

        if last_stat.elapsed() >= Duration::from_secs(2) {
            #[cfg(feature = "ota-dump")]
            if ota_dump::STATE.load(Ordering::Acquire) == 1 {
                let n = ota_dump::COUNT.load(Ordering::Relaxed) as usize;
                let mer_q4 = ota_dump::LAST_MER_Q4.load(Ordering::Relaxed);
                let cfo = ota_dump::LAST_CFO_KHZ.load(Ordering::Relaxed);
                // STATE == 1 guarantees Core 1 finished writing PTS.
                let _ = write!(
                    ctx.uart,
                    "[ota-ofdm64] mer_q4={mer_q4} cfo_khz={cfo} n={n} pts="
                );
                for i in 0..n {
                    if i > 0 {
                        let _ = write!(ctx.uart, ";");
                    }
                    let packed = ota_dump::PTS[i].load(Ordering::Relaxed);
                    let re = (packed & 0xFFFF) as u16 as i16;
                    let im = (packed >> 16) as u16 as i16;
                    let _ = write!(ctx.uart, "{re},{im}");
                }
                let _ = writeln!(ctx.uart);
                ota_dump::STATE.store(2, Ordering::Release);
            }
            let dt_us = last_stat.elapsed().as_micros().max(1);
            let ok = RX_OK.swap(0, Ordering::Relaxed);
            let bytes = RX_BYTES.swap(0, Ordering::Relaxed);
            let bad = RX_BAD.swap(0, Ordering::Relaxed);
            let harq = HARQ_OK.swap(0, Ordering::Relaxed);
            let dec_sum = DEC_US_SUM.swap(0, Ordering::Relaxed);
            let cls_sum = CLS_US_SUM.swap(0, Ordering::Relaxed);
            let mer_sum = MER_SUM.swap(0, Ordering::Relaxed);
            let avg_dec = dec_sum.checked_div(ok).unwrap_or(0);
            let avg_cls = cls_sum.checked_div(ok).unwrap_or(0);
            let avg_mer = mer_sum.checked_div(ok as i32).unwrap_or(0);
            let kbps = (u64::from(bytes) * 8_000) / dt_us;
            let o1 = C1_OFDM_DEC.swap(0, Ordering::Relaxed);
            let m1 = C1_MSK_DEC.swap(0, Ordering::Relaxed);
            let _ = writeln!(
                ctx.uart,
                "[ofdm-turbo-rx] 2s: ok={ok} ({kbps}kbps) bad={bad} harq={harq} sacks={sacks_tx} dec={avg_dec}us(cls={avg_cls}us ofdm1={o1}us msk1={m1}us) mer={avg_mer}dB qdrop={q_drops} ovr={dma_ovr}"
            );
            q_drops = 0;
            dma_ovr = 0;
            sacks_tx = 0;
            last_stat = Instant::now();
        }
    }
}
