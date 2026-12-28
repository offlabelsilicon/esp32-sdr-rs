//! `ESP32-S3` `sdr-link` full 8-tier adaptive coordinator/responder (`MCS 0..=7`).
//!
//! Responds to `link_node` across CSS, MSK, and 64-pt BFP OFDM with immediate Auto-ACK,
//! 16-packet `SACK` replies, coordinated CSA channel hops, and AES-128-CCM authentication.

#![no_std]
#![no_main]

use core::fmt::Write;

use esp_hal::time::{Duration, Instant};
use esp32_sdr_fw::boot::{BootConfig, INSECURE_EXAMPLE_AES128_KEY, init_app, warn_example_key};
use esp32_sdr_fw::hal::SocRadio;
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use sdr_core::{BurstAdapterState, BurstRxModem, RxMeta, StreamingRxModem, TxModem};
use sdr_link::{
    ChannelPolicy, CssModem, CssProfile, CssRxPacing, CssSf, CssState, FrameFlags, LinkConfig,
    LinkController, LinkFrame, LinkHeader, MAX_CSS_SYMS, MAX_MSK_AIR_BYTES, MAX_WIRE_LEN, Mcs,
    MskModem, MskProfile, MskScratch, OfdmModem, OfdmProfile, OfdmScratch, ROOT_ADDR, SackRxWindow,
    build_msk_air_bytes, encode_css_symbols, encode_frame_with,
};
use static_cell::ConstStaticCell;

const CSS_RING_CHIPS: usize = 8_192;
const MSK_BURST_WORDS: usize = 11_520;
const MSK_VITERBI_BITS: usize = 512;
const OFDM_VITERBI_BITS: usize = 1_056;
const CSS_RX_CHUNK_WORDS: usize = 2_048;
const MSK_RX_CHUNK_WORDS: usize = 256;
const CSS_PACING: CssRxPacing = CssRxPacing::FULL_RATE;

type BoardMskScratch = MskScratch<MSK_BURST_WORDS, MSK_VITERBI_BITS>;
type BoardMskModem = MskModem<MSK_BURST_WORDS, MSK_VITERBI_BITS>;
type BoardOfdmScratch = OfdmScratch<OFDM_VITERBI_BITS>;
type BoardOfdmModem = OfdmModem<OFDM_VITERBI_BITS>;
type BoardCssState = CssState<CSS_RING_CHIPS>;
type BoardCssModem = CssModem<CSS_RING_CHIPS>;

const NET_ID: u16 = 0x1337;

static MSK_STATE: ConstStaticCell<BurstAdapterState<BoardMskScratch, MSK_BURST_WORDS>> =
    ConstStaticCell::new(BurstAdapterState::new(BoardMskScratch::new()));
static OFDM_SCRATCH: ConstStaticCell<BoardOfdmScratch> =
    ConstStaticCell::new(BoardOfdmScratch::new());
static CSS_STATE: ConstStaticCell<BoardCssState> = ConstStaticCell::new(BoardCssState::new());

struct RxStates<'a> {
    msk: &'a mut BurstAdapterState<BoardMskScratch, MSK_BURST_WORDS>,
    ofdm: &'a mut BoardOfdmScratch,
    css: &'a mut BoardCssState,
}

fn mcs_to_css_sf(mcs: Mcs) -> CssSf {
    match mcs {
        Mcs::CssSf7 => CssSf::Sf7,
        _ => CssSf::Sf8,
    }
}

fn tx_link_frame(
    radio: &mut SocRadio,
    mcs: Mcs,
    hdr: &LinkHeader,
    payload: &[u8],
    amp: i16,
) -> bool {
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

    if mcs.is_css() {
        let profile = CssProfile {
            sf: mcs_to_css_sf(mcs),
            net_id: NET_ID,
            key: Some(INSECURE_EXAMPLE_AES128_KEY),
            pacing: CSS_PACING,
        };
        let mut syms = [0u8; MAX_CSS_SYMS];
        let n_syms = encode_css_symbols(profile, &wire[..wlen], &mut syms);
        if n_syms == 0 {
            return false;
        }
        let modem: BoardCssModem = CssModem;
        let mut stream = modem.begin_tx(profile, &syms[..n_syms], amp);
        radio.transmit_stream(None, &mut stream).is_ok()
    } else if mcs.is_ofdm() {
        let mut profile = OfdmProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: BoardOfdmModem = OfdmModem;
        let mut stream = modem.begin_tx_with(Esp32S3Pie, profile, &wire[..wlen], amp);
        radio.transmit_stream(None, &mut stream).is_ok()
    } else {
        let mut profile = MskProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let mut air = [0u8; MAX_MSK_AIR_BYTES];
        let n_air = build_msk_air_bytes(profile, &wire[..wlen], &mut air);
        if n_air == 0 {
            return false;
        }
        let modem: BoardMskModem = MskModem;
        let mut stream = modem.begin_tx(profile, &air[..n_air], amp);
        radio.transmit_stream(None, &mut stream).is_ok()
    }
}

fn rx_wait_frame(
    radio: &mut SocRadio,
    mcs: Mcs,
    rx: &mut RxStates<'_>,
    timeout_ms: u64,
    mut accept: impl FnMut(&LinkFrame) -> bool,
) -> (Option<(LinkFrame, RxMeta)>, u32) {
    let mut got: Option<(LinkFrame, RxMeta)> = None;
    let mut overruns: u32 = 0;
    let mut chunks: u32 = 0;
    let start = Instant::now();
    let limit = Duration::from_millis(timeout_ms);

    if mcs.is_css() {
        let profile = CssProfile {
            sf: mcs_to_css_sf(mcs),
            net_id: NET_ID,
            key: Some(INSECURE_EXAMPLE_AES128_KEY),
            pacing: CSS_PACING,
        };
        let modem: BoardCssModem = CssModem;
        radio.stream_gapless(CSS_RX_CHUNK_WORDS, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            modem.push_iq10_with(Esp32S3Pie, profile, raw, rx.css, |frame, meta| {
                if got.is_none() && accept(frame) {
                    got = Some((*frame, meta));
                }
            });
            let elapsed = start.elapsed();
            let hold_active = rx.css.is_active() && elapsed < limit + limit;
            got.is_none() && (!chunks.is_multiple_of(4) || elapsed < limit || hold_active)
        });
    } else if mcs.is_ofdm() {
        let mut profile = OfdmProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: BoardOfdmModem = OfdmModem;
        let gate = modem.gate_config(profile);
        rx.msk.extractor.reset_burst();
        radio.stream_gapless(MSK_RX_CHUNK_WORDS, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            rx.msk.extractor.push_chunk(raw, gate, |burst| {
                modem.demod_burst_iq10_with(Esp32S3Pie, profile, burst, rx.ofdm, |frame, meta| {
                    if got.is_none() && accept(frame) {
                        got = Some((*frame, meta));
                    }
                });
            });
            got.is_none() && (!chunks.is_multiple_of(8) || start.elapsed() < limit)
        });
    } else {
        let mut profile = MskProfile::new(mcs, NET_ID);
        profile.key = Some(INSECURE_EXAMPLE_AES128_KEY);
        let modem: BoardMskModem = MskModem;
        let gate = modem.gate_config(profile);
        rx.msk.extractor.reset_burst();
        radio.stream_gapless(MSK_RX_CHUNK_WORDS, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            chunks = chunks.wrapping_add(1);
            rx.msk.extractor.push_chunk(raw, gate, |burst| {
                modem.demod_burst_iq10_with(
                    Esp32S3Pie,
                    profile,
                    burst,
                    &mut rx.msk.scratch,
                    |frame, meta| {
                        if got.is_none() && accept(frame) {
                            got = Some((*frame, meta));
                        }
                    },
                );
            });
            got.is_none() && (!chunks.is_multiple_of(8) || start.elapsed() < limit)
        });
    }

    (got, overruns)
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig::telemetry(
        "link-peer",
        2_475_000,
        Some(sdr_core::DEFAULT_RX_GAIN_PCT),
    ));
    warn_example_key(&mut ctx.uart);
    ctx.radio.set_tx_wideband(true);

    let mut rx = RxStates {
        msk: MSK_STATE.take(),
        ofdm: OFDM_SCRATCH.take(),
        css: CSS_STATE.take(),
    };

    let mut cfg = LinkConfig::auto_full(NET_ID, ROOT_ADDR);
    cfg.key = Some(INSECURE_EXAMPLE_AES128_KEY);
    cfg.channel_policy = ChannelPolicy::Adaptive {
        home_ch: 75,
        scan_interval_s: 30,
        cooldown_s: 60,
    };
    let mut ctrl = LinkController::new(cfg, Mcs::Ofdm64Qam, 1);

    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        rx.msk
            .extractor
            .push_chunk(raw, sdr_core::dsp::BurstGateConfig::LOW_LATENCY_ISM, |_| {});
        warm_chunks += 1;
        warm_chunks < 64
    });

    let _ = writeln!(
        ctx.uart,
        "[sdr-link-peer] active addr=0x0000 net=0x{NET_ID:04x} ch75/2475MHz AES-128-CCM MCS0..7+SACK start={}",
        ctrl.current_mcs().name()
    );

    let mut rx_count: u32 = 0;
    let mut sack_count: u32 = 0;
    let mut ever_locked = false;
    let mut total_ovr: u32 = 0;
    let mut last_stat = Instant::now();
    let mut last_rx_time = Instant::now();

    let mut sack_rx = SackRxWindow::new();
    let mut in_sack_burst = false;
    let mut sack_peer_addr: u16 = 0;
    let mut sack_last_meta = RxMeta::default();
    let mut last_rx_mcs = ctrl.current_mcs();

    loop {
        let cur_mcs = ctrl.current_mcs();
        if cur_mcs != last_rx_mcs {
            if cur_mcs.is_css() {
                CssModem.reset(rx.css);
            }
            last_rx_mcs = cur_mcs;
        }
        let rx_amp = if cur_mcs.is_ofdm() { 320 } else { 192 };
        let wait_ms = if in_sack_burst {
            u64::from(cur_mcs.ack_timeout_ms(64))
        } else {
            200
        };

        let (rx_opt, ovr) = rx_wait_frame(&mut ctx.radio, cur_mcs, &mut rx, wait_ms, |f| {
            f.hdr.dst_addr == ROOT_ADDR && !f.hdr.flags.has(FrameFlags::ACK)
        });
        total_ovr = total_ovr.wrapping_add(ovr);

        if let Some((frame, meta)) = rx_opt {
            ever_locked = true;
            last_rx_time = Instant::now();
            rx_count = rx_count.wrapping_add(1);

            if frame.hdr.flags.has(FrameFlags::FRAG) {
                let _ = sack_rx.record_rx(frame.hdr.seq);
                in_sack_burst = true;
                sack_peer_addr = frame.hdr.src_addr;
                sack_last_meta = meta;
            } else if in_sack_burst {
                let _ = sack_rx.record_rx(frame.hdr.seq);
                in_sack_burst = false;
                if let Ok((sack_hdr, sack_pay, _)) = ctrl.prepare_sack_for(
                    frame.hdr.src_addr,
                    &sack_rx,
                    meta,
                    None,
                    frame.hdr.rx_snr_db,
                ) {
                    let _ = tx_link_frame(&mut ctx.radio, cur_mcs, &sack_hdr, &sack_pay, rx_amp);
                    sack_count = sack_count.wrapping_add(1);
                }
            } else {
                sack_rx.clear();
                let t_turn = Instant::now();
                if let Ok((ack_hdr, ack_pay, commit_next)) = ctrl.prepare_ack_for(&frame, meta) {
                    let _ = tx_link_frame(&mut ctx.radio, cur_mcs, &ack_hdr, &ack_pay, rx_amp);
                    if cur_mcs.is_css() {
                        CssModem.reset(rx.css);
                    }
                    let ack_us = t_turn.elapsed().as_micros();

                    if let Some(csa) = frame.hdr.csa
                        && let Some(new_ch) = ctrl.on_csa_received(csa)
                    {
                        let _ = ctx.radio.fast_tune_khz(ctrl.active_freq_khz());
                        let _ = writeln!(
                            ctx.uart,
                            "[peer] CSA HOP -> ch{new_ch} ({}kHz) snr={}dB ack={}us",
                            ctrl.active_freq_khz(),
                            meta.snr_db_q4 >> 4,
                            ack_us
                        );
                    }

                    if let Some(next_mcs) = commit_next {
                        ctrl.apply_committed_mcs(next_mcs);
                        let _ = writeln!(
                            ctx.uart,
                            "[peer] SHIFT {}->{} snr={}dB cfo={:+}kHz ack={}us",
                            cur_mcs.name(),
                            next_mcs.name(),
                            meta.snr_db_q4 >> 4,
                            meta.cfo_khz,
                            ack_us
                        );
                    }
                }
            }
        } else if in_sack_burst {
            in_sack_burst = false;
            if let Ok((sack_hdr, sack_pay, _)) = ctrl.prepare_sack_for(
                sack_peer_addr,
                &sack_rx,
                sack_last_meta,
                None,
                sdr_link::SNR_UNKNOWN,
            ) {
                let _ = tx_link_frame(&mut ctx.radio, cur_mcs, &sack_hdr, &sack_pay, rx_amp);
                sack_count = sack_count.wrapping_add(1);
            }
        } else if ever_locked && last_rx_time.elapsed() >= Duration::from_millis(2_500) {
            if let Some(home_ch) = ctrl.rescue_home_channel() {
                let _ = ctx.radio.fast_tune_khz(ctrl.active_freq_khz());
                let _ = writeln!(
                    ctx.uart,
                    "[sdr-link-peer] silent -> CSA rescue home ch{home_ch} ({}kHz)",
                    ctrl.active_freq_khz()
                );
            }
            let next = match cur_mcs {
                Mcs::CssSf8 => Mcs::Ofdm64Qam,
                _ => cur_mcs.step_down(Mcs::CssSf8).unwrap_or(Mcs::CssSf8),
            };
            ctrl.apply_committed_mcs(next);
            sack_rx.clear();
            last_rx_time = Instant::now();
            let _ = writeln!(
                ctx.uart,
                "[sdr-link-peer] silent -> hunting on {}",
                ctrl.current_mcs().name()
            );
        }

        if last_stat.elapsed() >= Duration::from_secs(5) {
            let _ = writeln!(
                ctx.uart,
                "[sdr-link-peer] 5s: mcs={} rx_ccm_ok={rx_count} sack_tx={sack_count} ovr={total_ovr} last_snr={}dB",
                ctrl.current_mcs().name(),
                ctrl.last_rx_snr_db()
            );
            rx_count = 0;
            sack_count = 0;
            total_ovr = 0;
            last_stat = Instant::now();
        }
    }
}
