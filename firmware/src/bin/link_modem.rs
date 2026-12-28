//! Dedicated dual-core adaptive packet-radio NIC firmware (`ESP32-S3`).
//!
//! Evolves the bare-metal SDK into a native full-duplex wireless network interface
//! controlled by a host TUN daemon (`sdr-tun`) over a credit-based COBS + CRC-16 stream
//! (`UART0` @ `921,600` baud by default, or native `USB-Serial-JTAG` with
//! `--features bridge-usb-jtag`):
//! - **Core 0 (PRO CPU):** Real-time `16 MS/s` RF DMA (`BurstRing`) + CCA energy sense +
//!   non-blocking host serial/USB I/O + `40 MS/s` PIE-modulated TX + fast LO retuning.
//! - **Core 1 (APP CPU):** [`LinkSession`] (symmetric CSMA, SACK burst coalescing,
//!   negotiated `McsPolicy::Auto`, CSA channel switching, `T_lost` anchor fallback),
//!   PIE `OfdmModem` (`MCS 5..=7` + Chase-Combining HARQ), PIE `MskModem` (`MCS 2..=4`),
//!   and hardware `AES-128-CCM`.

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
#[cfg(all(feature = "bridge-usb-jtag", feature = "bridge-usb-otg"))]
compile_error!("Enable at most one of `bridge-usb-jtag` or `bridge-usb-otg`");

#[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
use esp_hal::uart::Uart;
#[cfg(feature = "bridge-usb-jtag")]
use esp_hal::usb::usb_serial_jtag::{Config as UsbConfig, UsbSerialJtag};
use esp32_sdr_fw::boot::{BootConfig, init_app};
#[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
use esp32_sdr_fw::hal::esp32s3::uart_rx::{
    install_uart0_rx_ring, uart0_rx_drops, uart0_rx_try_pop, uart0_tx_try_write,
};
#[cfg(feature = "bridge-usb-otg")]
use esp32_sdr_fw::hal::esp32s3::usb_otg::{USB_OTG_EP_OUT_BUF_LEN, UsbOtgSerial};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::{BurstRing, RingGateState, SpscChannel, SpscConsumer, SpscProducer};
use esp32_sdr_fw::hal::{SharedModemScratch, SocRadio};
use sdr_bridge::CobsStreamDecoder;
use sdr_bridge::modem::{
    MAX_MODEM_RAW_MSG, MAX_MODEM_WIRE_FRAME, ModemConfig, ModemDevMsg, ModemErrCode, ModemHostMsg,
    ModemStatus, ModemTelemetry, decode_host_msg, encode_dev_msg,
};
use sdr_core::dsp::BurstGateConfig;
use sdr_core::{DspAccel, Radio, RxMeta, TxModem};
use sdr_link::{
    AckMode, ChannelPolicy, LinkConfig, LinkFrame, LinkKey, LinkSession, LinkSessionConfig, Mcs,
    McsPolicy, MskModem, MskProfile, OfdmModem, OfdmProfile, SessionAction, SessionTxError,
    build_msk_air_bytes,
};
use static_cell::ConstStaticCell;
#[cfg(feature = "bridge-usb-otg")]
use static_cell::StaticCell;

/// Static wire-frame capacity (`680 B` -> `646 B` encrypted payload -> fits `1280 B` IP + 6 B SAR
/// in exactly 2 OFDM-64QAM/16QAM frames while fitting inside one `16,384`-word 40 MS/s TX bank).
const MAX_WIRE: usize = 680;

/// `LinkSession` TX queue depth (`8` slots = 4 full `1,280 B` IP packets pipelined in modem,
/// strictly matching `HOST_TO_C1` depth `8` so host credit pacing never overflows).
const TX_SLOTS: usize = 8;

/// Zero-copy RF burst ring depth (`15,104` words = `59 KiB` on UART/JTAG holding two full
/// `~7,000`-word `MSK-4M`/`OFDM-64QAM` bursts side-by-side; `13,824` words on USB-OTG).
#[cfg(not(feature = "bridge-usb-otg"))]
const RX_RING_WORDS: usize = 15_104;
#[cfg(feature = "bridge-usb-otg")]
const RX_RING_WORDS: usize = 13_824;
const RX_RING_SLOTS: usize = 8;

/// OFDM LLR capacity (`5,472` pairs = `57` symbols x `96` pairs/sym -> full `680 B` @ `16-QAM R1/2`).
const OFDM_VIT_BITS: usize = 5_472;
/// OFDM Chase-HARQ LLR capacity (`4,176` pairs = `29` symbols x `144` pairs/sym -> full `680 B` @ `64-QAM R2/3`).
const OFDM_HARQ_BITS: usize = 4_176;

const _: () = {
    let qam16_req_pairs = ((MAX_WIRE * 8 + 6) * 2).div_ceil(192) * 96;
    assert!(
        OFDM_VIT_BITS >= qam16_req_pairs,
        "OFDM_VIT_BITS must fit symbol-aligned full MAX_WIRE @ 16-QAM R1/2"
    );
    let qam64_req_pairs = (((MAX_WIRE * 8 + 6) * 3) / 2).div_ceil(288) * 144;
    assert!(
        OFDM_HARQ_BITS >= qam64_req_pairs,
        "OFDM_HARQ_BITS must fit symbol-aligned full MAX_WIRE @ 64-QAM R2/3"
    );
};

/// MSK burst FM capacity (`8,192` samples = `512 us` @ `4 sps` `MSK-4M`, `1,024 us` `MSK-2M`,
/// `2,048 us` `MSK-1M-FEC`) and FEC LLR capacity (`1,040` pairs = `128 B` `MSK-1M-FEC`).
/// Overlaps `OfdmScratch` inside `SharedModemScratch`.
const MSK_FM_WORDS: usize = 7_680;
const MSK_VIT_BITS: usize = 1_040;

const _: () = {
    assert!(
        MSK_FM_WORDS * 2 >= RX_RING_WORDS,
        "MSK_FM_WORDS must hold any MSK-2M burst that fits in RX_RING_WORDS"
    );
};

/// Maximum MSK air bytes for TX (`4 pre + 4 sync + 6 len + 680*2 + 2 = 1,376 B`).
const MSK_TX_AIR_BYTES: usize = 1_408;

/// Minimum burst words accepted by `RingGateState` (`80 us` @ `16 MS/s`: rejects 1–2 block
/// thermal/ambient glitches before they enter `RX_RING` while passing shortest `1,536`-word ACKs).
const MIN_BURST_WORDS: usize = 1_280;

/// UART0 baud rate for default serial host transport (`4,000,000` baud = `3.2 Mbps` net,
/// exact `0.000%` divisor on ESP32-S3 `80 MHz / 20` and CH343 `48 MHz / 12`).
#[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
const MODEM_UART_BAUD: u32 = 4_000_000;

#[allow(clippy::large_enum_variant)]
enum HostCmdKind {
    Configure(ModemConfig),
    TxFrame,
    RejectOversize,
    PollTelemetry,
    ReserveEpoch(u32),
    ScheduleCsa { ch_next: u8, count: u8 },
}

struct HostCmd {
    kind: HostCmdKind,
    len: u16,
    data: [u8; MAX_WIRE],
}

enum RadioCmdKind {
    ConfigureRf {
        freq_khz: u32,
        mcs: Mcs,
        net_id: u16,
        rx_gain: Option<u8>,
        msk_tx_amp: i16,
        ofdm_tx_amp: i16,
    },
    Retune {
        freq_khz: u32,
        mcs: Mcs,
    },
    TxFrame {
        mcs: Mcs,
        ifg_us: u32,
    },
}

struct RadioCmd {
    kind: RadioCmdKind,
    len: u16,
    wire: [u8; MAX_WIRE],
}

enum DevEventKind {
    ConfigAck(ModemStatus),
    RxFrame {
        snr_db_q4: i16,
        cfo_khz: i16,
        mcs: u8,
        tx_credits: u8,
        active_max_payload: u16,
    },
    Telemetry(ModemTelemetry),
    Error(ModemErrCode),
}

struct DevEvent {
    kind: DevEventKind,
    len: u16,
    data: [u8; MAX_WIRE],
}

#[inline]
fn push_host_cmd(
    prod: &mut SpscProducer<'_, HostCmd, 8>,
    kind: HostCmdKind,
    payload: &[u8],
) -> bool {
    prod.try_push_with(|slot| {
        let dst = slot.write(HostCmd {
            kind,
            len: payload.len() as u16,
            data: [0; MAX_WIRE],
        });
        if !payload.is_empty() {
            dst.data[..payload.len()].copy_from_slice(payload);
        }
        dst
    })
}

#[inline]
fn push_radio_cmd(
    prod: &mut SpscProducer<'_, RadioCmd, 2>,
    kind: RadioCmdKind,
    wire: &[u8],
) -> bool {
    prod.try_push_with(|slot| {
        let dst = slot.write(RadioCmd {
            kind,
            len: wire.len() as u16,
            wire: [0; MAX_WIRE],
        });
        if !wire.is_empty() {
            dst.wire[..wire.len()].copy_from_slice(wire);
        }
        dst
    })
}

#[inline]
fn push_dev_event(
    prod: &mut SpscProducer<'_, DevEvent, 4>,
    kind: DevEventKind,
    payload: &[u8],
) -> bool {
    prod.try_push_with(|slot| {
        let dst = slot.write(DevEvent {
            kind,
            len: payload.len() as u16,
            data: [0; MAX_WIRE],
        });
        if !payload.is_empty() {
            dst.data[..payload.len()].copy_from_slice(payload);
        }
        dst
    })
}

static RX_RING: BurstRing<RX_RING_WORDS, RX_RING_SLOTS> = BurstRing::new();
static HOST_TO_C1: SpscChannel<HostCmd, 8> = SpscChannel::new();
static C1_TO_RADIO: SpscChannel<RadioCmd, 2> = SpscChannel::new();
static C1_TO_HOST: SpscChannel<DevEvent, 4> = SpscChannel::new();

static MODEM_SCRATCH: ConstStaticCell<
    SharedModemScratch<OFDM_VIT_BITS, OFDM_HARQ_BITS, MSK_FM_WORDS, MSK_VIT_BITS, MAX_WIRE>,
> = ConstStaticCell::new(SharedModemScratch::new());
static SESSION_CELL: ConstStaticCell<LinkSession<MAX_WIRE, TX_SLOTS>> =
    ConstStaticCell::new(LinkSession::new(LinkSessionConfig::dual_core_adaptive(
        0x1337, 0x0012, 0x0000, 1,
    )));
/// Core 1 static stack (`10,240 B`; live canary high-water measured at `6,972 B` across
/// `MSK-1M-FEC` Viterbi + `MSK-4M` ASM LPF3 + PIE `OFDM-64QAM`/`16QAM`/`QPSK` + Chase-HARQ +
/// HW `AES-128-CCM` + SACK TX, leaving `3,268 B` / `32%` headroom above the measured peak).
static CORE1_STACK: ConstStaticCell<Stack<10_240>> = ConstStaticCell::new(Stack::new());

static CCA_BUSY: AtomicBool = AtomicBool::new(false);
static RADIO_DONE_SEQ: AtomicU32 = AtomicU32::new(0);
static RX_OVERRUNS: AtomicU32 = AtomicU32::new(0);
static RX_RING_DROPS: AtomicU32 = AtomicU32::new(0);
static SERIAL_RX_DROPS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "bridge-usb-otg")]
static OTG_RX_DROPS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "bridge-usb-otg")]
static USB_OTG_EP_BUF: ConstStaticCell<[u8; USB_OTG_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_OTG_EP_OUT_BUF_LEN]);
#[cfg(feature = "bridge-usb-otg")]
static USB_OTG_CELL: StaticCell<UsbOtgSerial<'static>> = StaticCell::new();

struct HostSerial<'d> {
    #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
    uart: Uart<'d, esp_hal::Blocking>,
    #[cfg(feature = "bridge-usb-jtag")]
    usb: UsbSerialJtag<'d, esp_hal::Blocking>,
    #[cfg(feature = "bridge-usb-otg")]
    otg: &'d mut UsbOtgSerial<'static>,
}

impl HostSerial<'_> {
    #[allow(clippy::unused_self)] // Used when `bridge-usb-otg` feature is enabled.
    #[inline]
    fn poll_bus(&mut self) {
        #[cfg(feature = "bridge-usb-otg")]
        {
            self.otg.poll();
            OTG_RX_DROPS.store(self.otg.rx_drops(), Ordering::Relaxed);
        }
    }

    #[allow(clippy::unused_self)] // Used when USB transport features are enabled.
    #[inline]
    fn try_read_byte(&mut self) -> Option<u8> {
        #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
        {
            uart0_rx_try_pop()
        }
        #[cfg(feature = "bridge-usb-jtag")]
        {
            if !self.usb.read_ready() {
                return None;
            }
            let mut b = [0u8; 1];
            match self.usb.read_buffered(&mut b) {
                Ok(1) => Some(b[0]),
                _ => None,
            }
        }
        #[cfg(feature = "bridge-usb-otg")]
        {
            self.otg.try_read_byte()
        }
    }

    #[inline]
    fn try_write_chunk(&mut self, data: &[u8]) -> usize {
        if data.is_empty() {
            return 0;
        }
        #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
        {
            let _ = &self.uart;
            // Zero-blocking IRAM MMIO write up to exact available space in 128 B HW TX FIFO.
            uart0_tx_try_write(data)
        }
        #[cfg(feature = "bridge-usb-jtag")]
        {
            let n = data.len().min(64);
            let written = self.usb.write(&data[..n]).unwrap_or(0);
            if written > 0 {
                let _ = self.usb.flush();
            }
            written
        }
        #[cfg(feature = "bridge-usb-otg")]
        {
            self.otg.try_write_chunk(data)
        }
    }
}

struct HostIoState {
    decoder: CobsStreamDecoder<MAX_MODEM_WIRE_FRAME>,
    rx_raw: [u8; MAX_MODEM_RAW_MSG],
    tx_wire: [u8; MAX_MODEM_WIRE_FRAME],
    tx_pos: usize,
    tx_len: usize,
}

impl HostIoState {
    const fn new() -> Self {
        Self {
            decoder: CobsStreamDecoder::new(),
            rx_raw: [0; MAX_MODEM_RAW_MSG],
            tx_wire: [0; MAX_MODEM_WIRE_FRAME],
            tx_pos: 0,
            tx_len: 0,
        }
    }

    fn pump(
        &mut self,
        serial: &mut HostSerial<'_>,
        host_prod: &mut SpscProducer<'_, HostCmd, 8>,
        dev_cons: &mut SpscConsumer<'_, DevEvent, 4>,
    ) {
        serial.poll_bus();
        // 1. Drain up to 128 incoming bytes non-blocking from UART0 / USB-JTAG / USB-OTG.
        for _ in 0..128 {
            let Some(b) = serial.try_read_byte() else {
                break;
            };
            match self.decoder.push_byte(b, &mut self.rx_raw) {
                Ok(Some(n)) => {
                    if let Some(msg) = decode_host_msg(&self.rx_raw[..n]) {
                        let pushed = match msg {
                            ModemHostMsg::Configure(cfg) => {
                                push_host_cmd(host_prod, HostCmdKind::Configure(cfg), &[])
                            }
                            ModemHostMsg::TxFrame(pay) if pay.len() <= MAX_WIRE => {
                                push_host_cmd(host_prod, HostCmdKind::TxFrame, pay)
                            }
                            ModemHostMsg::TxFrame(_) => {
                                push_host_cmd(host_prod, HostCmdKind::RejectOversize, &[])
                            }
                            ModemHostMsg::PollTelemetry => {
                                push_host_cmd(host_prod, HostCmdKind::PollTelemetry, &[])
                            }
                            ModemHostMsg::ReserveEpoch(ep) => {
                                push_host_cmd(host_prod, HostCmdKind::ReserveEpoch(ep), &[])
                            }
                            ModemHostMsg::ScheduleCsa { ch_next, count } => push_host_cmd(
                                host_prod,
                                HostCmdKind::ScheduleCsa { ch_next, count },
                                &[],
                            ),
                        };
                        if !pushed {
                            SERIAL_RX_DROPS.fetch_add(1, Ordering::Relaxed);
                        }
                    } else {
                        SERIAL_RX_DROPS.fetch_add(1, Ordering::Relaxed);
                    }
                }
                Ok(None) => {}
                Err(_) => {
                    SERIAL_RX_DROPS.fetch_add(1, Ordering::Relaxed);
                }
            }
        }

        // 2. Encode next outgoing DevEvent if current COBS frame finished sending.
        if self.tx_pos >= self.tx_len {
            let _ = dev_cons.try_consume(|ev| {
                let encoded = match &ev.kind {
                    DevEventKind::ConfigAck(st) => {
                        encode_dev_msg(ModemDevMsg::ConfigAck(*st), &mut self.tx_wire)
                    }
                    DevEventKind::RxFrame {
                        snr_db_q4,
                        cfo_khz,
                        mcs,
                        tx_credits,
                        active_max_payload,
                    } => encode_dev_msg(
                        ModemDevMsg::RxFrame {
                            snr_db_q4: *snr_db_q4,
                            cfo_khz: *cfo_khz,
                            mcs: *mcs,
                            tx_credits: *tx_credits,
                            active_max_payload: *active_max_payload,
                            payload: &ev.data[..usize::from(ev.len)],
                        },
                        &mut self.tx_wire,
                    ),
                    DevEventKind::Telemetry(tel) => {
                        encode_dev_msg(ModemDevMsg::Telemetry(*tel), &mut self.tx_wire)
                    }
                    DevEventKind::Error(code) => {
                        encode_dev_msg(ModemDevMsg::Error(*code), &mut self.tx_wire)
                    }
                };
                if let Ok(n) = encoded {
                    self.tx_pos = 0;
                    self.tx_len = n;
                }
            });
        }

        // 3. Push up to 32 bytes non-blocking into UART0 / USB-JTAG TX FIFO.
        if self.tx_pos < self.tx_len {
            let wrote = serial.try_write_chunk(&self.tx_wire[self.tx_pos..self.tx_len]);
            self.tx_pos += wrote;
        }
    }
}

static HOST_IO_CELL: ConstStaticCell<HostIoState> = ConstStaticCell::new(HostIoState::new());

fn gate_for_mcs(mcs: Mcs, net_id: u16) -> BurstGateConfig {
    if mcs.is_ofdm() {
        let mut g = OfdmProfile::new(mcs, net_id).gate;
        // Preserve full STF leading-edge capture (`min_peak = 6_144`, `3:1` contrast) while
        // `MIN_BURST_WORDS = 1_280` rejects short ambient glitches before entering `RX_RING`.
        g.min_peak = 6_144;
        g.contrast_num = 3;
        g.contrast_den = 1;
        g
    } else if mcs == Mcs::Msk4m {
        let mut g = BurstGateConfig::FAST_ISM;
        g.min_peak = 4_096;
        g
    } else {
        let mut g = MskProfile::new(mcs, net_id).gate;
        g.min_peak = 3_072;
        g
    }
}

fn build_session_config(cfg: ModemConfig) -> Option<LinkSessionConfig> {
    if !(2_400_000..=2_482_000).contains(&cfg.freq_khz) {
        return None;
    }
    let min_mcs = Mcs::from_u8(cfg.min_mcs);
    let max_mcs = Mcs::from_u8(cfg.max_mcs);
    let init_mcs = Mcs::from_u8(cfg.initial_mcs);
    if min_mcs.is_css() || max_mcs.is_css() || (min_mcs as u8) > (max_mcs as u8) {
        return None;
    }
    let mcs_policy = if min_mcs == max_mcs {
        McsPolicy::Fixed(min_mcs)
    } else {
        McsPolicy::Auto {
            min: min_mcs,
            max: max_mcs,
        }
    };
    let ack_mode = match cfg.ack_mode {
        0 => AckMode::None,
        1 => AckMode::Immediate,
        n => AckMode::SackWindow(n.clamp(2, 16)),
    };
    let channel_policy = if cfg.csa_home_ch < 83 {
        ChannelPolicy::Adaptive {
            home_ch: cfg.csa_home_ch,
            scan_interval_s: 30,
            cooldown_s: 60,
        }
    } else {
        ChannelPolicy::Fixed(cfg.freq_khz)
    };
    let key = if cfg.key_present != 0 {
        Some(LinkKey::new(cfg.key))
    } else {
        None
    };
    let link = LinkConfig {
        net_id: cfg.net_id,
        node_addr: cfg.node_addr,
        mcs_policy,
        ack_mode,
        channel_policy,
        max_retries: cfg.max_retries.clamp(1, 15),
        up_streak_threshold: cfg.up_streak.clamp(1, 32),
        key,
    };
    Some(LinkSessionConfig {
        link,
        peer_addr: cfg.peer_addr,
        initial_mcs: init_mcs,
        initial_epoch: cfg.initial_epoch,
        max_airtime_us: cfg.max_airtime_us,
        rx_burst_cap_words: RX_RING_WORDS,
        predecimated_rx: false,
        max_payload_cap: 0,
        tx_burst_max: cfg.tx_burst_max.clamp(1, TX_SLOTS as u8),
        burst_ifg_us: 0,
        dual_core_rx: true,
    })
}

fn make_modem_telemetry(
    session: &LinkSession<MAX_WIRE, TX_SLOTS>,
    harq_combines: u32,
    host_tx_accepted: u32,
) -> ModemTelemetry {
    let t = session.telemetry();
    #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
    let hw_drops = uart0_rx_drops();
    #[cfg(feature = "bridge-usb-jtag")]
    let hw_drops = 0u32;
    #[cfg(feature = "bridge-usb-otg")]
    let hw_drops = OTG_RX_DROPS.load(Ordering::Relaxed);
    ModemTelemetry {
        current_mcs: t.current_mcs.as_u8(),
        active_ch: t.active_ch,
        local_snr_db: t.local_snr_db,
        peer_snr_db: t.peer_snr_db,
        tx_credits: t.tx_credits,
        active_max_payload: t.active_max_payload,
        active_freq_khz: t.active_freq_khz,
        tx_ok: t.tx_ok,
        tx_retries: t.tx_retries,
        tx_fail: t.tx_fail,
        rx_ok: t.rx_ok,
        last_rtt_us: t.last_rtt_us,
        mcs_shifts: t.mcs_shifts,
        anchor_fallbacks: t.anchor_fallbacks,
        csma_defers: t.csma_defers,
        rx_overruns: RX_OVERRUNS.load(Ordering::Relaxed),
        rx_ring_drops: RX_RING_DROPS.load(Ordering::Relaxed),
        harq_combines,
        host_tx_accepted,
        serial_rx_drops: SERIAL_RX_DROPS
            .load(Ordering::Relaxed)
            .saturating_add(hw_drops),
    }
}

fn tx_wire_frame(
    radio: &mut SocRadio,
    mcs: Mcs,
    net_id: u16,
    wire: &[u8],
    msk_amp: i16,
    ofdm_amp: i16,
) {
    if mcs.is_ofdm() {
        let profile = OfdmProfile::new(mcs, net_id);
        let modem: OfdmModem<OFDM_VIT_BITS, OFDM_HARQ_BITS, MAX_WIRE> = OfdmModem;
        let mut stream = modem.begin_tx_with(Esp32S3Pie, profile, wire, ofdm_amp);
        let _ = radio.transmit_stream(None, &mut stream);
    } else if mcs.is_msk() {
        let profile = MskProfile::new(mcs, net_id);
        let mut air = [0u8; MSK_TX_AIR_BYTES];
        let n_air = build_msk_air_bytes(profile, wire, &mut air);
        if n_air == 0 {
            return;
        }
        let (tx_sps, dphi) = profile.tx_params();
        let total_dac_words = n_air * 8 * tx_sps;
        if total_dac_words <= 16_384 {
            let _ = radio.transmit_dac_in_place(None, |bank| {
                Esp32S3Pie.modulate_2fsk_bytes_dac_iq10(&air[..n_air], tx_sps, dphi, msk_amp, bank)
            });
        } else {
            let modem: MskModem<MSK_FM_WORDS, MSK_VIT_BITS, MAX_WIRE> = MskModem;
            let mut stream = modem.begin_tx(profile, &air[..n_air], msk_amp);
            let _ = radio.transmit_stream(None, &mut stream);
        }
    }
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let mut ctx = init_app(BootConfig {
        app_name: "link-modem",
        freq_khz: 2_475_000,
        rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
        #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
        uart_baud: MODEM_UART_BAUD,
        #[cfg(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg"))]
        uart_baud: 115_200,
        enable_uart_rx: !cfg!(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")),
    });

    ctx.radio.set_tx_wideband(true);

    #[cfg(feature = "bridge-usb-jtag")]
    let mut serial = {
        let _ = ctx.uart;
        HostSerial {
            usb: UsbSerialJtag::new(ctx.usb_device, ctx.gpio20, ctx.gpio19, UsbConfig::default())
                .expect("USB-JTAG init"),
        }
    };
    #[cfg(feature = "bridge-usb-otg")]
    let mut serial = {
        let _ = ctx.uart;
        let ep_buf = USB_OTG_EP_BUF.take();
        let otg = USB_OTG_CELL.init(UsbOtgSerial::new(
            ctx.usb_fs, ctx.gpio20, ctx.gpio19, ep_buf,
        ));
        HostSerial { otg }
    };
    #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
    let mut serial = {
        install_uart0_rx_ring(&mut ctx.uart, MODEM_UART_BAUD);
        HostSerial { uart: ctx.uart }
    };

    let (mut burst_prod, mut burst_cons) = RX_RING.split();
    let (mut host_prod, mut host_cons) = HOST_TO_C1.split();
    let (mut radio_prod, mut radio_cons) = C1_TO_RADIO.split();
    let (mut dev_prod, mut dev_cons) = C1_TO_HOST.split();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let modem_scratch = MODEM_SCRATCH.take();
            let session = SESSION_CELL.take();
            let ofdm_modem: OfdmModem<OFDM_VIT_BITS, OFDM_HARQ_BITS, MAX_WIRE> = OfdmModem;
            let msk_modem: MskModem<MSK_FM_WORDS, MSK_VIT_BITS, MAX_WIRE> = MskModem;

            let mut configured = false;
            let mut cmds_pushed = 0u32;
            let mut awaiting_tx_done = false;
            let mut host_tx_accepted = 0u32;
            let mut net_id = 0x1337u16;
            let mut key: Option<LinkKey> = None;
            let mut last_credits = session.tx_credits() as u8;
            let mut last_tel_at = Instant::now();
            let t_boot = Instant::now();
            let mut wire_buf = [0u8; MAX_WIRE];

            loop {
                // 1. Drain host commands from Core 0 in place (zero stack copy).
                while host_cons.try_consume(|cmd| match cmd.kind {
                    HostCmdKind::Configure(cfg) => {
                        if let Some(scfg) = build_session_config(cfg) {
                            session.reset(scfg);
                            modem_scratch.reset_harq();
                            host_tx_accepted = 0;
                            SERIAL_RX_DROPS.store(0, Ordering::Relaxed);
                            net_id = cfg.net_id;
                            key = scfg.link.key;
                            configured = true;
                            last_credits = session.tx_credits() as u8;
                            let rx_gain = if cfg.rx_gain <= 100 {
                                Some(cfg.rx_gain)
                            } else {
                                None
                            };
                            let msk_amp = i16::from(cfg.msk_tx_amp.clamp(1, 240));
                            let ofdm_amp = cfg.ofdm_tx_amp.clamp(1, 511) as i16;
                            awaiting_tx_done = false;
                            if push_radio_cmd(
                                &mut radio_prod,
                                RadioCmdKind::ConfigureRf {
                                    freq_khz: session.active_freq_khz(),
                                    mcs: session.current_mcs(),
                                    net_id,
                                    rx_gain,
                                    msk_tx_amp: msk_amp,
                                    ofdm_tx_amp: ofdm_amp,
                                },
                                &[],
                            ) {
                                cmds_pushed = cmds_pushed.wrapping_add(1);
                            }
                            let caps: u16 = if cfg!(feature = "bridge-usb-otg") {
                                0b1011
                            } else if cfg!(feature = "bridge-usb-jtag") {
                                0b0111
                            } else {
                                0b0011
                            };
                            let _ = push_dev_event(
                                &mut dev_prod,
                                DevEventKind::ConfigAck(ModemStatus {
                                    freq_khz: session.active_freq_khz(),
                                    current_mcs: session.current_mcs().as_u8(),
                                    tx_credits: last_credits,
                                    active_max_payload: session.active_max_payload() as u16,
                                    max_wire_cap: MAX_WIRE as u16,
                                    caps_flags: caps,
                                }),
                                &[],
                            );
                        } else {
                            let _ = push_dev_event(
                                &mut dev_prod,
                                DevEventKind::Error(ModemErrCode::BadConfig),
                                &[],
                            );
                        }
                    }
                    HostCmdKind::TxFrame => {
                        if !configured {
                            let _ = push_dev_event(
                                &mut dev_prod,
                                DevEventKind::Error(ModemErrCode::NotConfigured),
                                &[],
                            );
                            return;
                        }
                        match session.enqueue_tx(&cmd.data[..usize::from(cmd.len)]) {
                            Ok(()) => {
                                host_tx_accepted = host_tx_accepted.wrapping_add(1);
                                last_credits = session.tx_credits() as u8;
                            }
                            Err(SessionTxError::QueueFull) => {
                                let _ = push_dev_event(
                                    &mut dev_prod,
                                    DevEventKind::Error(ModemErrCode::QueueFull),
                                    &[],
                                );
                            }
                            Err(SessionTxError::PayloadTooLarge) => {
                                let _ = push_dev_event(
                                    &mut dev_prod,
                                    DevEventKind::Error(ModemErrCode::PayloadTooLarge),
                                    &[],
                                );
                            }
                        }
                    }
                    HostCmdKind::RejectOversize => {
                        let _ = push_dev_event(
                            &mut dev_prod,
                            DevEventKind::Error(ModemErrCode::PayloadTooLarge),
                            &[],
                        );
                    }
                    HostCmdKind::PollTelemetry => {
                        let _ = push_dev_event(
                            &mut dev_prod,
                            DevEventKind::Telemetry(make_modem_telemetry(
                                session,
                                modem_scratch.harq_combines(),
                                host_tx_accepted,
                            )),
                            &[],
                        );
                        last_tel_at = Instant::now();
                    }
                    HostCmdKind::ReserveEpoch(ep) => {
                        session.acknowledge_epoch_reserved(ep);
                    }
                    HostCmdKind::ScheduleCsa { ch_next, count } => {
                        session.schedule_csa(ch_next, count);
                    }
                }) {}

                if !configured {
                    continue;
                }

                // 2. Consume one zero-copy RF burst from Core 0 and feed into LinkSession.
                let cur_mcs = session.current_mcs();
                let _ = burst_cons.try_consume(|words, _| {
                    let mut handle = |frame: &LinkFrame, meta: RxMeta| {
                        // Timestamp AFTER demodulation finishes so `rx_sack_flush_us` and
                        // `last_rtt_us` reflect actual post-demod time (not 7 ms earlier!).
                        let rx_now_us = t_boot.elapsed().as_micros();
                        let mcs_now = session.current_mcs().as_u8();
                        let max_pay = session.active_max_payload() as u16;
                        let creds = session.tx_credits() as u8;
                        session.on_rx_frame(frame, meta, rx_now_us, |pay, m| {
                            if pay.len() <= MAX_WIRE
                                && !push_dev_event(
                                    &mut dev_prod,
                                    DevEventKind::RxFrame {
                                        snr_db_q4: m.snr_db_q4,
                                        cfo_khz: m.cfo_khz,
                                        mcs: mcs_now,
                                        tx_credits: creds,
                                        active_max_payload: max_pay,
                                    },
                                    pay,
                                )
                            {
                                SERIAL_RX_DROPS.fetch_add(1, Ordering::Relaxed);
                            }
                        });
                    };
                    if cur_mcs.is_ofdm() {
                        let mut prof = OfdmProfile::new(cur_mcs, net_id);
                        prof.key = key;
                        let _ = ofdm_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            prof,
                            words,
                            modem_scratch.as_ofdm(),
                            &mut handle,
                        );
                    } else if cur_mcs.is_msk() {
                        let mut prof = MskProfile::new(cur_mcs, net_id);
                        prof.key = key;
                        let _ = msk_modem.demod_burst_iq10_with(
                            Esp32S3Pie,
                            prof,
                            words,
                            modem_scratch.as_msk(),
                            &mut handle,
                        );
                    }
                });

                // 3. Complete physical TX timing handoff, then poll LinkSession MAC actions.
                // When `more_in_burst` was true, Core 1 pipelines the next burst frame into
                // slot 2 of `C1_TO_RADIO` while Core 0 is still transmitting frame 0; only the
                // terminal frame of a burst (`!more_in_burst`) sets `awaiting_tx_done` to
                // re-anchor the SACK/ACK RTT clock to actual RF TX completion.
                let radio_idle = RADIO_DONE_SEQ.load(Ordering::Acquire) == cmds_pushed;
                if awaiting_tx_done && radio_idle {
                    awaiting_tx_done = false;
                    session.on_tx_complete(t_boot.elapsed().as_micros());
                }
                if !awaiting_tx_done && radio_prod.has_space() {
                    let now_poll = t_boot.elapsed().as_micros();
                    let busy = CCA_BUSY.load(Ordering::Relaxed);
                    match session.poll_action_with(Esp32S3Pie, now_poll, busy, &mut wire_buf) {
                        SessionAction::Idle => {}
                        SessionAction::Retune { freq_khz, mcs } => {
                            modem_scratch.reset_harq();
                            if push_radio_cmd(
                                &mut radio_prod,
                                RadioCmdKind::Retune { freq_khz, mcs },
                                &[],
                            ) {
                                cmds_pushed = cmds_pushed.wrapping_add(1);
                                awaiting_tx_done = true;
                            }
                            let _ = push_dev_event(
                                &mut dev_prod,
                                DevEventKind::Telemetry(make_modem_telemetry(
                                    session,
                                    modem_scratch.harq_combines(),
                                    host_tx_accepted,
                                )),
                                &[],
                            );
                            last_tel_at = Instant::now();
                        }
                        SessionAction::TxFrame {
                            len,
                            mcs,
                            more_in_burst,
                            ifg_us,
                            ..
                        } => {
                            if push_radio_cmd(
                                &mut radio_prod,
                                RadioCmdKind::TxFrame { mcs, ifg_us },
                                &wire_buf[..len],
                            ) {
                                cmds_pushed = cmds_pushed.wrapping_add(1);
                                awaiting_tx_done = !more_in_burst;
                            }
                        }
                        SessionAction::NonceError(_) => {
                            let _ = push_dev_event(
                                &mut dev_prod,
                                DevEventKind::Error(ModemErrCode::NonceEpochRequired),
                                &[],
                            );
                        }
                    }
                }

                // 4. Push telemetry immediately on credit replenish or every 250 ms.
                let cur_credits = session.tx_credits() as u8;
                if cur_credits < last_credits {
                    last_credits = cur_credits;
                } else if (cur_credits > last_credits
                    || last_tel_at.elapsed() >= Duration::from_millis(250))
                    && dev_prod.has_space()
                {
                    last_credits = cur_credits;
                    let _ = push_dev_event(
                        &mut dev_prod,
                        DevEventKind::Telemetry(make_modem_telemetry(
                            session,
                            modem_scratch.harq_combines(),
                            host_tx_accepted,
                        )),
                        &[],
                    );
                    last_tel_at = Instant::now();
                }
            }
        })
        .expect("start Core 1");

    // Core 0: real-time RF DMA capture + CCA + non-blocking host I/O + PIE TX.
    let host_io = HOST_IO_CELL.take();
    let mut gate: RingGateState<'_, RX_RING_WORDS, RX_RING_SLOTS, MIN_BURST_WORDS, RX_RING_WORDS> =
        RingGateState::new();
    let mut q_drops = 0u32;
    let mut configured = false;
    let mut cur_freq_khz = 2_475_000u32;
    let mut cur_net_id = 0x1337u16;
    let mut msk_tx_amp = 184i16;
    let mut ofdm_tx_amp = 340i16;
    let mut gate_cfg = gate_for_mcs(Mcs::Msk1mFec, cur_net_id);

    // Warm up RingGateState DC/noise baseline (~2 ms = 125 x 256-word chunks @ 16 MS/s).
    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        gate.push_chunk(raw, gate_cfg, &mut burst_prod, &mut q_drops, false);
        warm_chunks += 1;
        warm_chunks < 125
    });

    loop {
        // 1. Service RF RX + host serial/USB continuously; exit within <= 16 us on TX/Retune.
        ctx.radio.stream_gapless(256, |raw, ovr| {
            let prev_qd = q_drops;
            gate.push_chunk(raw, gate_cfg, &mut burst_prod, &mut q_drops, configured);
            if ovr {
                RX_OVERRUNS.fetch_add(1, Ordering::Relaxed);
            }
            if q_drops != prev_qd {
                RX_RING_DROPS.fetch_add(q_drops.wrapping_sub(prev_qd), Ordering::Relaxed);
            }
            CCA_BUSY.store(gate.is_channel_busy(), Ordering::Relaxed);
            host_io.pump(&mut serial, &mut host_prod, &mut dev_cons);
            !radio_cons.is_ready()
        });

        // 2. Drain any RF commands from Core 1 in place (zero stack copy).
        while radio_cons.try_consume(|cmd| {
            match cmd.kind {
                RadioCmdKind::ConfigureRf {
                    freq_khz,
                    mcs,
                    net_id,
                    rx_gain,
                    msk_tx_amp: m_amp,
                    ofdm_tx_amp: o_amp,
                } => {
                    cur_net_id = net_id;
                    msk_tx_amp = m_amp;
                    ofdm_tx_amp = o_amp;
                    gate_cfg = gate_for_mcs(mcs, net_id);
                    let _ = ctx.radio.set_rx_gain_pct(rx_gain);
                    if freq_khz != cur_freq_khz {
                        let _ = ctx.radio.tune_khz(freq_khz);
                        cur_freq_khz = freq_khz;
                    }
                    q_drops = 0;
                    RX_OVERRUNS.store(0, Ordering::Relaxed);
                    RX_RING_DROPS.store(0, Ordering::Relaxed);
                    gate.reset_all();
                    configured = true;
                }
                RadioCmdKind::Retune { freq_khz, mcs } => {
                    let prev_stride = gate_cfg.stride;
                    gate_cfg = gate_for_mcs(mcs, cur_net_id);
                    if freq_khz != cur_freq_khz {
                        let _ = ctx.radio.fast_tune_khz(freq_khz);
                        cur_freq_khz = freq_khz;
                    }
                    if gate_cfg.stride == prev_stride {
                        gate.reset_burst();
                    } else {
                        gate.reset_all();
                    }
                }
                RadioCmdKind::TxFrame { mcs, ifg_us } => {
                    tx_wire_frame(
                        &mut ctx.radio,
                        mcs,
                        cur_net_id,
                        &cmd.wire[..usize::from(cmd.len)],
                        msk_tx_amp,
                        ofdm_tx_amp,
                    );
                    gate.reset_burst();
                    host_io.pump(&mut serial, &mut host_prod, &mut dev_cons);
                    if ifg_us > 0 {
                        let t_ifg = Instant::now();
                        while t_ifg.elapsed() < Duration::from_micros(u64::from(ifg_us)) {
                            host_io.pump(&mut serial, &mut host_prod, &mut dev_cons);
                        }
                    }
                }
            }
            RADIO_DONE_SEQ.fetch_add(1, Ordering::Release);
            host_io.pump(&mut serial, &mut host_prod, &mut dev_cons);
        }) {}
    }
}
