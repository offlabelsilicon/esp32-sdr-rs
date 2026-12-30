//! Dedicated dual-core adaptive packet-radio NIC firmware (`ESP32-S3`).
//!
//! Evolves the bare-metal SDK into a native full-duplex wireless network interface
//! controlled either by the host TUN daemon (`sdr-tun`) over COBS + CRC-16 (`UART0` @
//! `4,000,000` baud default, `--features bridge-usb-jtag`, or `--features bridge-usb-otg`),
//! or directly as a driverless OS Ethernet NIC via native USB-OTG **CDC-NCM 1.0**
//! (`--features bridge-usb-ncm`, zero host daemon):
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
#[cfg(any(
    all(feature = "bridge-usb-jtag", feature = "bridge-usb-otg"),
    all(feature = "bridge-usb-jtag", feature = "bridge-usb-ncm"),
    all(feature = "bridge-usb-otg", feature = "bridge-usb-ncm"),
))]
compile_error!("Enable at most one of `bridge-usb-jtag`, `bridge-usb-otg`, or `bridge-usb-ncm`");

#[cfg(not(any(
    feature = "bridge-usb-jtag",
    feature = "bridge-usb-otg",
    feature = "bridge-usb-ncm"
)))]
use esp_hal::uart::Uart;
#[cfg(feature = "bridge-usb-jtag")]
use esp_hal::usb::usb_serial_jtag::{Config as UsbConfig, UsbSerialJtag};
use esp32_sdr_fw::boot::{BootConfig, init_app};
#[cfg(feature = "bridge-usb-ncm")]
use esp32_sdr_fw::boot::{INSECURE_EXAMPLE_AES128_KEY, warn_example_key};
#[cfg(feature = "bridge-usb-ncm")]
use esp32_sdr_fw::hal::esp32s3::uart_rx::uart0_tx_try_write;
#[cfg(not(any(
    feature = "bridge-usb-jtag",
    feature = "bridge-usb-otg",
    feature = "bridge-usb-ncm"
)))]
use esp32_sdr_fw::hal::esp32s3::uart_rx::{
    install_uart0_rx_ring, uart0_rx_drops, uart0_rx_try_pop, uart0_tx_try_write,
};
#[cfg(feature = "bridge-usb-ncm")]
use esp32_sdr_fw::hal::esp32s3::usb_ncm::{USB_NCM_EP_OUT_BUF_LEN, UsbNcmDevice};
#[cfg(feature = "bridge-usb-otg")]
use esp32_sdr_fw::hal::esp32s3::usb_otg::{USB_OTG_EP_OUT_BUF_LEN, UsbOtgSerial};
use esp32_sdr_fw::hal::pie::Esp32S3Pie;
use esp32_sdr_fw::hal::spsc::{BurstRing, RingGateState, SpscChannel, SpscConsumer, SpscProducer};
use esp32_sdr_fw::hal::{SharedModemScratch, SocRadio};
#[cfg(not(feature = "bridge-usb-ncm"))]
use sdr_bridge::CobsStreamDecoder;
#[cfg(not(feature = "bridge-usb-ncm"))]
use sdr_bridge::modem::{
    MAX_MODEM_RAW_MSG, MAX_MODEM_WIRE_FRAME, ModemDevMsg, ModemHostMsg, decode_host_msg,
    encode_dev_msg,
};
use sdr_bridge::modem::{ModemConfig, ModemErrCode, ModemStatus, ModemTelemetry};
#[cfg(feature = "bridge-usb-ncm")]
use sdr_bridge::ncm::{
    ETH_HDR_LEN, EthL3Action, EthL3Shim, NCM_ETH_MAX_SEGMENT, Ntb16Builder, Ntb16Decoder,
    PureTcpAck, parse_pure_tcp_ack,
};
use sdr_core::dsp::BurstGateConfig;
#[cfg(feature = "bridge-usb-ncm")]
use sdr_core::sar::{SAR_HDR_LEN, SarHeader, SarReassembler, decode_sar_batch, is_sar_batch};
use sdr_core::{DspAccel, Radio, RxMeta, TxModem, normalize_esp_iq10_burst};
use sdr_link::{
    AckMode, ChannelPolicy, LinkConfig, LinkFrame, LinkKey, LinkSession, LinkSessionConfig, Mcs,
    McsPolicy, MskModem, MskProfile, OfdmModem, OfdmProfile, SessionAction, SessionTxError,
    build_msk_air_bytes,
};
use static_cell::ConstStaticCell;
#[cfg(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm"))]
use static_cell::StaticCell;

/// Static wire-frame capacity (`680 B` -> `646 B` encrypted payload -> fits `1280 B` IP + 6 B SAR
/// in exactly 2 OFDM-64QAM/16QAM frames while fitting inside one `16,384`-word 40 MS/s TX bank).
const MAX_WIRE: usize = 680;

/// `LinkSession` TX queue depth (`8` slots = 4 full `1,280 B` IP packets pipelined in modem,
/// strictly matching `HOST_TO_C1` depth `8` so host credit pacing never overflows).
const TX_SLOTS: usize = 8;

/// Zero-copy RF burst ring depth (`15,104` words = `59 KiB` on UART/JTAG holding two full
/// `~7,000`-word `MSK-4M`/`OFDM-64QAM` bursts side-by-side; `13,824` words on USB-OTG/NCM).
#[cfg(not(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm")))]
const RX_RING_WORDS: usize = 15_104;
#[cfg(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm"))]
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
#[cfg(not(any(
    feature = "bridge-usb-jtag",
    feature = "bridge-usb-otg",
    feature = "bridge-usb-ncm"
)))]
const MODEM_UART_BAUD: u32 = 4_000_000;

#[allow(clippy::large_enum_variant)]
#[cfg_attr(feature = "bridge-usb-ncm", allow(dead_code))]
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

#[cfg_attr(feature = "bridge-usb-ncm", allow(dead_code))]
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
/// Core 1 static stack (`10,240 B`; live canary high-water marks measured across
/// `MSK-1M-FEC` Viterbi + `MSK-4M` ASM LPF3 + PIE `OFDM-64QAM`/`16QAM`/`QPSK` + Chase-HARQ +
/// HW `AES-128-CCM` + SACK TX: `6,972 B` on UART, `7,052 B` on `bridge-usb-otg`, and
/// `7,196 B` on `bridge-usb-ncm` with `Priority::max()` DWC2 `otg_fs_device_interrupt` bound
/// on Core 1 — leaving `3,044 B` / `29.7%` headroom above the highest measured peak).
static CORE1_STACK: ConstStaticCell<Stack<10_240>> = ConstStaticCell::new(Stack::new());

static CCA_BUSY: AtomicBool = AtomicBool::new(false);
static RADIO_DONE_SEQ: AtomicU32 = AtomicU32::new(0);
static RX_OVERRUNS: AtomicU32 = AtomicU32::new(0);
static RX_RING_DROPS: AtomicU32 = AtomicU32::new(0);
static SERIAL_RX_DROPS: AtomicU32 = AtomicU32::new(0);
#[cfg(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm"))]
static OTG_RX_DROPS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "bridge-usb-ncm")]
static ACTIVE_MAX_PAYLOAD: AtomicU32 = AtomicU32::new(160);
#[cfg(feature = "bridge-usb-ncm")]
static ACTIVE_LINK_BPS: AtomicU32 = AtomicU32::new(400_000);
#[cfg(feature = "bridge-usb-otg")]
static USB_OTG_EP_BUF: ConstStaticCell<[u8; USB_OTG_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_OTG_EP_OUT_BUF_LEN]);
#[cfg(feature = "bridge-usb-otg")]
static USB_OTG_CELL: StaticCell<UsbOtgSerial<'static>> = StaticCell::new();
#[cfg(feature = "bridge-usb-ncm")]
static USB_NCM_EP_BUF: ConstStaticCell<[u8; USB_NCM_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_NCM_EP_OUT_BUF_LEN]);
#[cfg(feature = "bridge-usb-ncm")]
static USB_NCM_CELL: StaticCell<UsbNcmDevice<'static>> = StaticCell::new();

#[cfg(not(feature = "bridge-usb-ncm"))]
struct HostSerial<'d> {
    #[cfg(not(any(feature = "bridge-usb-jtag", feature = "bridge-usb-otg")))]
    uart: Uart<'d, esp_hal::Blocking>,
    #[cfg(feature = "bridge-usb-jtag")]
    usb: UsbSerialJtag<'d, esp_hal::Blocking>,
    #[cfg(feature = "bridge-usb-otg")]
    otg: &'d mut UsbOtgSerial<'static>,
}

#[cfg(not(feature = "bridge-usb-ncm"))]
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

#[cfg(not(feature = "bridge-usb-ncm"))]
struct HostIoState {
    decoder: CobsStreamDecoder<MAX_MODEM_WIRE_FRAME>,
    rx_raw: [u8; MAX_MODEM_RAW_MSG],
    tx_wire: [u8; MAX_MODEM_WIRE_FRAME],
    tx_pos: usize,
    tx_len: usize,
}

#[cfg(not(feature = "bridge-usb-ncm"))]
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
        // 1. Drain up to 256 incoming bytes non-blocking from UART0 / USB-JTAG / USB-OTG.
        for _ in 0..256 {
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

#[cfg(not(feature = "bridge-usb-ncm"))]
static HOST_IO_CELL: ConstStaticCell<HostIoState> = ConstStaticCell::new(HostIoState::new());

/// On-chip CDC-NCM Ethernet ↔ Layer-3 SAR state (lives in static `.bss`, zero stack bloat).
#[cfg(feature = "bridge-usb-ncm")]
struct NcmHostIo {
    shim: EthL3Shim,
    reasm: SarReassembler<1_300, 2, 21>,
    tx_ip_buf: [u8; 1_300],
    tx_ip_len: usize,
    tx_ip_off: usize,
    tx_msg_id: u16,
    rx_ntb_dg_skip: usize,
    local_reply: [u8; 96],
    local_reply_len: usize,
    eth_scratch: [u8; 1_300 + ETH_HDR_LEN],
    sar_frag_buf: [u8; MAX_WIRE],
    pending_ack: [u8; 80],
    pending_ack_len: usize,
    pending_ack_meta: Option<PureTcpAck>,
    last_log_ms: u32,
}

#[cfg(feature = "bridge-usb-ncm")]
fn push_bytes(buf: &mut [u8], pos: &mut usize, s: &[u8]) {
    let take = s.len().min(buf.len().saturating_sub(*pos));
    buf[*pos..*pos + take].copy_from_slice(&s[..take]);
    *pos += take;
}

#[cfg(feature = "bridge-usb-ncm")]
fn push_u32(buf: &mut [u8], pos: &mut usize, mut v: u32) {
    let mut tmp = [0u8; 10];
    let mut n = 0usize;
    loop {
        tmp[n] = b'0' + (v % 10) as u8;
        n += 1;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    while n > 0 {
        n -= 1;
        if *pos < buf.len() {
            buf[*pos] = tmp[n];
            *pos += 1;
        }
    }
}

#[cfg(feature = "bridge-usb-ncm")]
fn push_i8(buf: &mut [u8], pos: &mut usize, v: i8) {
    if v < 0 {
        push_bytes(buf, pos, b"-");
        push_u32(buf, pos, u32::from(v.unsigned_abs()));
    } else {
        push_u32(buf, pos, v as u32);
    }
}

#[cfg(feature = "bridge-usb-ncm")]
impl NcmHostIo {
    const fn new() -> Self {
        Self {
            shim: EthL3Shim::from_base_mac([0x02, 0x53, 0x44, 0x52, 0x00, 0x01]),
            reasm: SarReassembler::new(2_500),
            tx_ip_buf: [0; 1_300],
            tx_ip_len: 0,
            tx_ip_off: 0,
            tx_msg_id: 1,
            rx_ntb_dg_skip: 0,
            local_reply: [0; 96],
            local_reply_len: 0,
            eth_scratch: [0; 1_300 + ETH_HDR_LEN],
            sar_frag_buf: [0; MAX_WIRE],
            pending_ack: [0; 80],
            pending_ack_len: 0,
            pending_ack_meta: None,
            last_log_ms: 0,
        }
    }

    fn maybe_log_telemetry(&mut self, t: &ModemTelemetry, now_ms: u32) {
        if now_ms.wrapping_sub(self.last_log_ms) < 2_000 {
            return;
        }
        self.last_log_ms = now_ms;
        let mut line = [0u8; 128];
        let mut pos = 0usize;
        push_bytes(&mut line, &mut pos, b"[ncm] ");
        push_bytes(
            &mut line,
            &mut pos,
            Mcs::from_u8(t.current_mcs).name().as_bytes(),
        );
        push_bytes(&mut line, &mut pos, b" snr=");
        push_i8(&mut line, &mut pos, t.local_snr_db);
        push_bytes(&mut line, &mut pos, b"/");
        push_i8(&mut line, &mut pos, t.peer_snr_db);
        push_bytes(&mut line, &mut pos, b" tx=");
        push_u32(&mut line, &mut pos, t.tx_ok);
        push_bytes(&mut line, &mut pos, b" retx=");
        push_u32(&mut line, &mut pos, t.tx_retries);
        push_bytes(&mut line, &mut pos, b" fail=");
        push_u32(&mut line, &mut pos, t.tx_fail);
        push_bytes(&mut line, &mut pos, b" rx=");
        push_u32(&mut line, &mut pos, t.rx_ok);
        push_bytes(&mut line, &mut pos, b" csma=");
        push_u32(&mut line, &mut pos, t.csma_defers);
        push_bytes(&mut line, &mut pos, b" ovr=");
        push_u32(&mut line, &mut pos, t.rx_overruns);
        push_bytes(&mut line, &mut pos, b" qd=");
        push_u32(&mut line, &mut pos, t.rx_ring_drops);
        push_bytes(&mut line, &mut pos, b" dr=");
        push_u32(&mut line, &mut pos, t.serial_rx_drops);
        push_bytes(&mut line, &mut pos, b"\r\n");
        let _ = uart0_tx_try_write(&line[..pos]);
    }

    fn flush_pending_ack(&mut self, host_prod: &mut SpscProducer<'_, HostCmd, 8>) -> bool {
        if self.pending_ack_len == 0 {
            return true;
        }
        let max_pay =
            (ACTIVE_MAX_PAYLOAD.load(Ordering::Relaxed) as usize).clamp(SAR_HDR_LEN + 8, MAX_WIRE);
        let len = self.pending_ack_len;
        if len + SAR_HDR_LEN <= max_pay && host_prod.has_space() {
            self.tx_msg_id = self.tx_msg_id.wrapping_add(1);
            let hdr = SarHeader {
                msg_id: self.tx_msg_id,
                offset: 0,
                total_len: len as u16,
            };
            hdr.encode_into(&mut self.sar_frag_buf);
            self.sar_frag_buf[SAR_HDR_LEN..SAR_HDR_LEN + len]
                .copy_from_slice(&self.pending_ack[..len]);
            if push_host_cmd(
                host_prod,
                HostCmdKind::TxFrame,
                &self.sar_frag_buf[..SAR_HDR_LEN + len],
            ) {
                self.pending_ack_len = 0;
                self.pending_ack_meta = None;
                return true;
            }
            return false;
        }
        if self.tx_ip_len == 0 {
            self.tx_ip_buf[..len].copy_from_slice(&self.pending_ack[..len]);
            self.tx_ip_len = len;
            self.tx_ip_off = 0;
            self.tx_msg_id = self.tx_msg_id.wrapping_add(1);
            self.pending_ack_len = 0;
            self.pending_ack_meta = None;
            self.flush_tx_ip_one(host_prod);
            return self.tx_ip_len == 0;
        }
        false
    }

    fn flush_tx_ip_one(&mut self, host_prod: &mut SpscProducer<'_, HostCmd, 8>) {
        if self.tx_ip_off < self.tx_ip_len && host_prod.has_space() {
            let max_pay = (ACTIVE_MAX_PAYLOAD.load(Ordering::Relaxed) as usize)
                .clamp(SAR_HDR_LEN + 8, MAX_WIRE);
            let max_chunk = max_pay - SAR_HDR_LEN;
            let take = (self.tx_ip_len - self.tx_ip_off).min(max_chunk);
            let hdr = SarHeader {
                msg_id: self.tx_msg_id,
                offset: self.tx_ip_off as u16,
                total_len: self.tx_ip_len as u16,
            };
            hdr.encode_into(&mut self.sar_frag_buf);
            self.sar_frag_buf[SAR_HDR_LEN..SAR_HDR_LEN + take]
                .copy_from_slice(&self.tx_ip_buf[self.tx_ip_off..self.tx_ip_off + take]);
            if push_host_cmd(
                host_prod,
                HostCmdKind::TxFrame,
                &self.sar_frag_buf[..SAR_HDR_LEN + take],
            ) {
                self.tx_ip_off += take;
            }
        }
        if self.tx_ip_off >= self.tx_ip_len {
            self.tx_ip_len = 0;
            self.tx_ip_off = 0;
        }
    }

    fn pump_rx_ntb(
        &mut self,
        ncm: &mut UsbNcmDevice<'_>,
        host_prod: &mut SpscProducer<'_, HostCmd, 8>,
        tx_busy: bool,
    ) {
        if self.tx_ip_len != 0 || self.local_reply_len != 0 {
            return;
        }
        let mut release = false;
        if let Some(raw_ntb) = ncm.rx_ntb() {
            if let Some(mut dec) = Ntb16Decoder::new(raw_ntb) {
                let mut idx = 0usize;
                let mut paused = false;
                while let Some(eth) = dec.next_datagram() {
                    if idx < self.rx_ntb_dg_skip {
                        idx += 1;
                        continue;
                    }
                    idx += 1;
                    match self.shim.handle_tx_eth(eth, &mut self.local_reply) {
                        EthL3Action::ForwardIp(ip) if ip.len() <= self.tx_ip_buf.len() => {
                            // Coalesce strictly advancing pure TCP ACKs while the RF link is
                            // busy (preserving chronological TSval order: any non-superseding
                            // packet flushes the held ACK first).
                            if ip.len() <= self.pending_ack.len()
                                && let Some(meta) = parse_pure_tcp_ack(ip)
                            {
                                if let Some(prev) = self.pending_ack_meta
                                    && meta.supersedes(prev)
                                {
                                    self.pending_ack[..ip.len()].copy_from_slice(ip);
                                    self.pending_ack_len = ip.len();
                                    self.pending_ack_meta = Some(meta);
                                    continue;
                                }
                                if tx_busy && self.pending_ack_len == 0 {
                                    self.pending_ack[..ip.len()].copy_from_slice(ip);
                                    self.pending_ack_len = ip.len();
                                    self.pending_ack_meta = Some(meta);
                                    continue;
                                }
                            }
                            if self.pending_ack_len > 0 && !self.flush_pending_ack(host_prod) {
                                self.rx_ntb_dg_skip = idx - 1;
                                paused = true;
                                break;
                            }
                            let max_pay = (ACTIVE_MAX_PAYLOAD.load(Ordering::Relaxed) as usize)
                                .clamp(SAR_HDR_LEN + 8, MAX_WIRE);
                            self.tx_msg_id = self.tx_msg_id.wrapping_add(1);
                            if ip.len() + SAR_HDR_LEN <= max_pay && host_prod.has_space() {
                                let hdr = SarHeader {
                                    msg_id: self.tx_msg_id,
                                    offset: 0,
                                    total_len: ip.len() as u16,
                                };
                                hdr.encode_into(&mut self.sar_frag_buf);
                                self.sar_frag_buf[SAR_HDR_LEN..SAR_HDR_LEN + ip.len()]
                                    .copy_from_slice(ip);
                                if push_host_cmd(
                                    host_prod,
                                    HostCmdKind::TxFrame,
                                    &self.sar_frag_buf[..SAR_HDR_LEN + ip.len()],
                                ) {
                                    continue;
                                }
                            }
                            self.tx_ip_buf[..ip.len()].copy_from_slice(ip);
                            self.tx_ip_len = ip.len();
                            self.tx_ip_off = 0;
                            self.flush_tx_ip_one(host_prod);
                            if self.tx_ip_len > 0 {
                                self.rx_ntb_dg_skip = idx;
                                paused = true;
                                break;
                            }
                        }
                        EthL3Action::LocalReply(n) => {
                            self.local_reply_len = n;
                            self.rx_ntb_dg_skip = idx;
                            paused = true;
                            break;
                        }
                        EthL3Action::ForwardIp(_) | EthL3Action::Drop => {}
                    }
                }
                if !paused {
                    self.rx_ntb_dg_skip = 0;
                    release = true;
                }
            } else {
                self.rx_ntb_dg_skip = 0;
                release = true;
            }
        }
        if release {
            ncm.release_rx_ntb();
        }
    }

    fn pump_tx_ntb(
        &mut self,
        ncm: &mut UsbNcmDevice<'_>,
        dev_cons: &mut SpscConsumer<'_, DevEvent, 4>,
        now_ms: u32,
    ) {
        if !ncm.tx_ready() || (self.local_reply_len == 0 && !dev_cons.is_ready()) {
            return;
        }
        let mut commit_len = 0usize;
        if let Some((ntb_buf, max_sz, seq)) = ncm.tx_ntb_mut()
            && let Some(mut builder) = Ntb16Builder::new(ntb_buf, max_sz, seq)
        {
            if self.local_reply_len > 0
                && builder.try_push(&self.local_reply[..self.local_reply_len])
            {
                self.local_reply_len = 0;
            }
            // Keep >= 16 datagram slots free before popping another `dev_cons` frame so a
            // full 15-packet `SAR_BATCH` from an `sdr-tun` peer can never overflow the NTB.
            while builder.remaining_slots() >= 16 && builder.can_fit(NCM_ETH_MAX_SEGMENT as usize) {
                let popped = dev_cons.try_consume(|ev| match &ev.kind {
                    DevEventKind::Telemetry(t) => self.maybe_log_telemetry(t, now_ms),
                    DevEventKind::RxFrame { .. } => {
                        let pay = &ev.data[..usize::from(ev.len)];
                        if is_sar_batch(pay) {
                            decode_sar_batch(pay, |ip| {
                                if let Some(elen) = self.shim.wrap_rx_ip(ip, &mut self.eth_scratch)
                                {
                                    let _ = builder.try_push(&self.eth_scratch[..elen]);
                                }
                            });
                        } else if let Some(ip_len) = self.reasm.push_fragment(
                            0,
                            pay,
                            now_ms,
                            &mut self.eth_scratch[ETH_HDR_LEN..],
                        ) {
                            let ver = self.eth_scratch[ETH_HDR_LEN] >> 4;
                            let etype: Option<u16> = match ver {
                                4 if ip_len >= 20 => Some(0x0800),
                                6 if ip_len >= 40 => Some(0x86DD),
                                _ => None,
                            };
                            if let Some(et) = etype {
                                self.eth_scratch[0..6].copy_from_slice(&self.shim.host_mac);
                                self.eth_scratch[6..12].copy_from_slice(&self.shim.peer_mac);
                                self.eth_scratch[12..14].copy_from_slice(&et.to_be_bytes());
                                let _ = builder.try_push(&self.eth_scratch[..ETH_HDR_LEN + ip_len]);
                            }
                        }
                    }
                    DevEventKind::ConfigAck(_) | DevEventKind::Error(_) => {}
                });
                if !popped {
                    break;
                }
            }
            commit_len = builder.finish();
        }
        if commit_len > 0 {
            ncm.commit_tx_ntb(commit_len);
        }
    }

    fn pump(
        &mut self,
        ncm: &mut UsbNcmDevice<'_>,
        host_prod: &mut SpscProducer<'_, HostCmd, 8>,
        dev_cons: &mut SpscConsumer<'_, DevEvent, 4>,
        now_ms: u32,
        tx_busy: bool,
    ) {
        ncm.poll(now_ms);
        ncm.set_link_speed_bps(ACTIVE_LINK_BPS.load(Ordering::Relaxed));
        OTG_RX_DROPS.store(ncm.rx_drops(), Ordering::Relaxed);
        while self.tx_ip_len > 0 && host_prod.has_space() {
            self.flush_tx_ip_one(host_prod);
        }
        self.pump_rx_ntb(ncm, host_prod, tx_busy);
        if !tx_busy && self.tx_ip_len == 0 && self.pending_ack_len > 0 {
            let _ = self.flush_pending_ack(host_prod);
        }
        self.pump_tx_ntb(ncm, dev_cons, now_ms);
    }
}

#[cfg(feature = "bridge-usb-ncm")]
static NCM_IO_CELL: ConstStaticCell<NcmHostIo> = ConstStaticCell::new(NcmHostIo::new());

/// Analog `I2C_BB_FILTER` (`0x67`) RX RC code per MCS:
/// - `63` (narrowest, ~`±2 MHz` roll-off) for narrowband MSK/CSS to reject adjacent ISM interferers;
/// - `52` (balanced narrowing vs boot `35`) for wideband `±3.25 MHz` OFDM to reject adjacent
///   channels while preserving outer subcarriers.
const fn rx_filter_for_mcs(mcs: Mcs) -> u8 {
    if mcs.is_ofdm() { 52 } else { 63 }
}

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
    // `link_modem` compiles MSK (`MCS 2..=4`) and OFDM (`MCS 5..=7`); reject empty or CSS masks.
    if cfg.mcs_mask == 0 || (cfg.mcs_mask & 0b0000_0011) != 0 {
        return None;
    }
    let mcs_policy = McsPolicy::from_mask(cfg.mcs_mask);
    let init_mcs = Mcs::from_u8(cfg.initial_mcs).clamp_to_mask(cfg.mcs_mask);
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
    #[cfg(not(any(
        feature = "bridge-usb-jtag",
        feature = "bridge-usb-otg",
        feature = "bridge-usb-ncm"
    )))]
    let hw_drops = uart0_rx_drops();
    #[cfg(feature = "bridge-usb-jtag")]
    let hw_drops = 0u32;
    #[cfg(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm"))]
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
        app_name: if cfg!(feature = "bridge-usb-ncm") {
            "link-modem-ncm"
        } else {
            "link-modem"
        },
        freq_khz: 2_475_000,
        rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
        #[cfg(not(any(
            feature = "bridge-usb-jtag",
            feature = "bridge-usb-otg",
            feature = "bridge-usb-ncm"
        )))]
        uart_baud: MODEM_UART_BAUD,
        #[cfg(any(
            feature = "bridge-usb-jtag",
            feature = "bridge-usb-otg",
            feature = "bridge-usb-ncm"
        ))]
        uart_baud: 115_200,
        enable_uart_rx: !cfg!(any(
            feature = "bridge-usb-jtag",
            feature = "bridge-usb-otg",
            feature = "bridge-usb-ncm"
        )),
    });

    ctx.radio.set_tx_wideband(true);
    let _ = ctx.radio.calibrate_tx_iq();

    #[cfg(feature = "bridge-usb-jtag")]
    let mut serial = {
        let _ = ctx.uart;
        HostSerial {
            usb: UsbSerialJtag::new(ctx.usb_device, ctx.gpio20, ctx.gpio19, UsbConfig::default())
                .expect("USB-JTAG init"),
        }
    };
    #[cfg(feature = "bridge-usb-otg")]
    let unstarted_otg = {
        let _ = ctx.uart;
        let ep_buf = USB_OTG_EP_BUF.take();
        UsbOtgSerial::init_unstarted(&USB_OTG_CELL, ctx.usb_fs, ctx.gpio20, ctx.gpio19, ep_buf)
    };
    #[cfg(feature = "bridge-usb-ncm")]
    let (unstarted_ncm, ncm_shim, ncm_boot_cfg) = {
        let _ = ctx.uart;
        let base_mac_slice = esp_hal::efuse::base_mac_address();
        let raw = base_mac_slice.as_bytes();
        let base_mac = [raw[0], raw[1], raw[2], raw[3], raw[4], raw[5]];
        let shim = EthL3Shim::from_base_mac(base_mac);
        let raw_addr = u16::from_be_bytes([base_mac[4], base_mac[5]]);
        let node_addr = if raw_addr == 0x0000 || raw_addr == sdr_link::BROADCAST_ADDR {
            0x0001
        } else {
            raw_addr
        };
        let ep_buf = USB_NCM_EP_BUF.take();
        let dev = UsbNcmDevice::init_unstarted(
            &USB_NCM_CELL,
            ctx.usb_fs,
            ctx.gpio20,
            ctx.gpio19,
            ep_buf,
            &shim,
        );
        warn_example_key(&mut ctx.uart);
        // Seed a fresh 31-bit TRNG epoch per boot (`1..=0x7FFF_FFFF`, leaving 2^31 rollover
        // epochs before `u32::MAX`) so standalone CDC-NCM never reuses AES-128-CCM nonces
        // across board power cycles (test key only; provision a unique PSK in production).
        let boot_epoch = (esp_hal::rng::Rng::new().random() & 0x7FFF_FFFF).max(1);
        let cfg = ModemConfig {
            net_id: 0x1337,
            node_addr,
            peer_addr: sdr_link::BROADCAST_ADDR,
            freq_khz: 2_475_000,
            mcs_mask: Mcs::MASK_PACKET_DEFAULT,
            initial_mcs: Mcs::Msk1mFec.as_u8(),
            ack_mode: 4,
            max_retries: 3,
            up_streak: 4,
            rx_gain: 60,
            msk_tx_amp: 192,
            ofdm_tx_amp: 340,
            max_airtime_us: 1_600,
            tx_burst_max: 8,
            csa_home_ch: 0xFF,
            initial_epoch: boot_epoch,
            key_present: 1,
            key: *INSECURE_EXAMPLE_AES128_KEY.as_bytes(),
        };
        (dev, shim, cfg)
    };
    #[cfg(not(any(
        feature = "bridge-usb-jtag",
        feature = "bridge-usb-otg",
        feature = "bridge-usb-ncm"
    )))]
    let mut serial = {
        install_uart0_rx_ring(&mut ctx.uart, MODEM_UART_BAUD);
        HostSerial { uart: ctx.uart }
    };

    let (mut burst_prod, mut burst_cons) = RX_RING.split();
    let (mut host_prod, mut host_cons) = HOST_TO_C1.split();
    let (mut radio_prod, mut radio_cons) = C1_TO_RADIO.split();
    let (mut dev_prod, mut dev_cons) = C1_TO_HOST.split();

    #[cfg(feature = "bridge-usb-ncm")]
    {
        let _ = push_host_cmd(&mut host_prod, HostCmdKind::Configure(ncm_boot_cfg), &[]);
    }

    #[cfg(feature = "bridge-usb-otg")]
    let c1_host_io = HOST_IO_CELL.take();
    #[cfg(feature = "bridge-usb-ncm")]
    let c1_ncm_io = {
        let io = NCM_IO_CELL.take();
        io.shim = ncm_shim;
        io
    };

    let core1_stack = CORE1_STACK.take();

    let mut cpu = CpuControl::new(ctx.cpu_ctrl);
    let _guard = cpu
        .start_app_core(core1_stack, move || {
            #[cfg(feature = "bridge-usb-otg")]
            let mut c1_serial = HostSerial {
                otg: unstarted_otg.into_device(),
            };
            #[cfg(feature = "bridge-usb-ncm")]
            let c1_ncm = unstarted_ncm.into_device();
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
                // 0. Service native USB-OTG / CDC-NCM directly on Core 1 (zero Core 0 DMA stall).
                #[cfg(feature = "bridge-usb-otg")]
                c1_host_io.pump(&mut c1_serial, &mut host_prod, &mut dev_cons);
                #[cfg(feature = "bridge-usb-ncm")]
                c1_ncm_io.pump(
                    c1_ncm,
                    &mut host_prod,
                    &mut dev_cons,
                    t_boot.elapsed().as_millis() as u32,
                    session.tx_credits() < TX_SLOTS || awaiting_tx_done,
                );

                // 1. Drain host commands in place (zero stack copy).
                // Under `bridge-usb-ncm`, pause draining once `LinkSession`'s TX queue is full
                // so `HOST_TO_C1` backs up into `NcmHostIo` and leaves `EP2 OUT` unarmed
                // (hardware DWC2 USB NAK backpressure directly into the host OS qdisc).
                #[cfg(feature = "bridge-usb-ncm")]
                let can_drain_host = |cfgd: bool, sess: &LinkSession<MAX_WIRE, TX_SLOTS>| {
                    !cfgd || sess.tx_credits() > 0
                };
                #[cfg(not(feature = "bridge-usb-ncm"))]
                let can_drain_host = |_cfgd: bool, _sess: &LinkSession<MAX_WIRE, TX_SLOTS>| true;
                while can_drain_host(configured, session)
                    && host_cons.try_consume(|cmd| match cmd.kind {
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
                                let caps: u16 = if cfg!(feature = "bridge-usb-ncm") {
                                    0b1_0011
                                } else if cfg!(feature = "bridge-usb-otg") {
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
                    })
                {}

                if !configured {
                    continue;
                }

                // 2. Consume one zero-copy RF burst from Core 0, flatten any mid-burst HW AGC
                //    gain steps in place (zero cost on manual/steady gain), and feed into LinkSession.
                let cur_mcs = session.current_mcs();
                let _ = burst_cons.try_consume_mut(|words, _| {
                    let _ = normalize_esp_iq10_burst(words);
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

                // Keep USB endpoints serviced immediately after a multi-ms OFDM demod.
                #[cfg(feature = "bridge-usb-otg")]
                c1_serial.poll_bus();
                #[cfg(feature = "bridge-usb-ncm")]
                c1_ncm.poll(t_boot.elapsed().as_millis() as u32);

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

                // 4. Publish active MTU/speed (CDC-NCM) or push telemetry (COBS stream).
                #[cfg(feature = "bridge-usb-ncm")]
                {
                    if session.controller().needs_epoch_reservation() {
                        let next_ep = session.controller().tx_epoch().saturating_add(1);
                        session.acknowledge_epoch_reserved(next_ep);
                    }
                    ACTIVE_MAX_PAYLOAD
                        .store(session.active_max_payload() as u32, Ordering::Relaxed);
                    ACTIVE_LINK_BPS.store(
                        match session.current_mcs() {
                            Mcs::Ofdm64Qam | Mcs::Msk4m => 400_000,
                            Mcs::Ofdm16Qam => 250_000,
                            Mcs::OfdmQpsk | Mcs::Msk2m => 150_000,
                            Mcs::Msk1mFec => 64_000,
                            Mcs::CssSf7 | Mcs::CssSf8 => 16_000,
                        },
                        Ordering::Relaxed,
                    );
                    let _ = &mut last_credits;
                    if last_tel_at.elapsed() >= Duration::from_secs(2) && dev_prod.has_space() {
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
                #[cfg(not(feature = "bridge-usb-ncm"))]
                {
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
            }
        })
        .expect("start Core 1");

    // Core 0: real-time RF DMA capture + CCA + non-blocking UART/JTAG I/O + PIE TX.
    #[cfg(not(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm")))]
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
    // Closed-loop packet-rate software AGC when `rx_gain == None` (`--rx-gain 255`):
    // latches exact `0..=82` PBUS gain indices between bursts (zero mid-packet gain steps or
    // idle Wi-Fi AGC hunting), keeping OFDM-64QAM linear from 10 cm to long range.
    let mut auto_gain = false;
    let mut auto_gain_idx = 28u8;
    let mut last_agc_at = Instant::now();

    // Warm up RingGateState DC/noise baseline (~2 ms = 125 x 256-word chunks @ 16 MS/s).
    let mut warm_chunks = 0u32;
    ctx.radio.stream_gapless(256, |raw, _| {
        gate.push_chunk(raw, gate_cfg, &mut burst_prod, &mut q_drops, false);
        warm_chunks += 1;
        warm_chunks < 125
    });

    macro_rules! pump_host {
        () => {{
            #[cfg(not(any(feature = "bridge-usb-otg", feature = "bridge-usb-ncm")))]
            host_io.pump(&mut serial, &mut host_prod, &mut dev_cons);
        }};
    }

    loop {
        // 1. Service RF RX continuously; exit within <= 16 us on TX/Retune.
        // Under `bridge-usb-otg` / `bridge-usb-ncm`, all USB I/O + DWC2 IRQ run on Core 1 so
        // Core 0 stays 100% in IRAM with zero Flash/critical-section DMA overruns.
        let mut agc_check_blocks = 0u16;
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
            pump_host!();
            if auto_gain && configured {
                agc_check_blocks = agc_check_blocks.wrapping_add(1);
                if agc_check_blocks >= 2_500 && !gate.is_channel_busy() {
                    return false;
                }
            }
            !radio_cons.is_ready()
        });

        // Closed-loop packet-rate software AGC adjustment (between bursts, ~40 ms cadence;
        // immediate step-down on near-clipping, 250 ms cooldown after any gain change).
        if auto_gain && configured && last_agc_at.elapsed() >= Duration::from_millis(40) {
            let peak = gate.take_last_burst_peak();
            let noise = gate.noise_ema();
            let next_idx = if peak >= 430 {
                // ADC approaching 10-bit saturation (+/-511): step down immediately for OFDM PAPR headroom.
                auto_gain_idx.saturating_sub(6).max(8)
            } else if last_agc_at.elapsed() >= Duration::from_millis(250) {
                if peak >= 380 {
                    auto_gain_idx.saturating_sub(3).max(8)
                } else if noise > 16_000 {
                    // Strong adjacent-channel/ambient floor: back off so noise stays quiet.
                    auto_gain_idx.saturating_sub(4).max(12)
                } else if peak > 0 && peak < 130 && noise < 4_000 {
                    // Clean quiet channel with weak received bursts: boost gain toward ~220 peak.
                    auto_gain_idx.saturating_add(4).min(68)
                } else {
                    auto_gain_idx
                }
            } else {
                auto_gain_idx
            };
            if next_idx != auto_gain_idx {
                auto_gain_idx = next_idx;
                let _ = ctx.radio.set_rx_gain_index(auto_gain_idx);
                gate.reset_all();
                last_agc_at = Instant::now();
            }
        }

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
                    if let Some(pct) = rx_gain {
                        auto_gain = false;
                        let _ = ctx.radio.set_rx_gain_pct(Some(pct));
                    } else {
                        auto_gain = true;
                        auto_gain_idx = 28;
                        let _ = ctx.radio.set_rx_gain_index(auto_gain_idx);
                        last_agc_at = Instant::now();
                    }
                    if freq_khz != cur_freq_khz {
                        let _ = ctx.radio.tune_khz(freq_khz);
                        cur_freq_khz = freq_khz;
                    }
                    ctx.radio.set_rx_filter_code(rx_filter_for_mcs(mcs));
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
                    ctx.radio.set_rx_filter_code(rx_filter_for_mcs(mcs));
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
                    pump_host!();
                    if ifg_us > 0 {
                        let t_ifg = Instant::now();
                        while t_ifg.elapsed() < Duration::from_micros(u64::from(ifg_us)) {
                            pump_host!();
                        }
                    }
                }
            }
            RADIO_DONE_SEQ.fetch_add(1, Ordering::Release);
            pump_host!();
        }) {}
    }
}
