//! Bare-metal ESP32-S3 USB-OTG 802.11b/g/n Radiotap/PCAPNG Monitor & Raw Frame Injector.
//!
//! Zero `libnet80211`, zero `libpp`, zero `esp-wifi`, and zero `unsafe` in this binary:
//! - **Core 0 (`WifiMac`):** Drives ESP32-S3's hardware 802.11 MAC (`0x6003_3000`) in raw
//!   promiscuous RX mode (hardware IEEE CRC-32 verified, 48-byte `rx_ctrl` RSSI/rate metadata)
//!   with channel tuning (`ch 1..=13`), optional channel hopping, and raw 802.11 MPDU TX
//!   injection at any 802.11g OFDM or 802.11n HT MCS rate.
//! - **Core 1 (`UsbOtgSerial`):** Streams hardware-verified MPDUs over native USB-OTG Bulk IN
//!   in self-synchronizing `"WMON"` frames (`16 B` header with CRC-16 + raw MPDU) for live
//!   PCAPNG/Radiotap capture via `sdr-otg wifi-pcap` (including live Wireshark pipes), and
//!   parses newline-delimited ASCII control commands from USB Bulk OUT:
//!   - `C <1..13>` — Tune 20 MHz Wi-Fi channel immediately
//!   - `H <ms>` — Auto-hop channels `1..=13` every `<ms>` (`0` disables hopping)
//!   - `M <0|1>` — Pause (`0`) or resume (`1`) RX frame streaming (default `1`)
//!   - `T <rate_idx> <hex_mpdu>` — Inject one raw 802.11 MPDU (`0=6M, 1=24M, 2=54M, 3=MCS0, 4=MCS5, 5=MCS7`)

#![no_std]
#![no_main]
#![deny(unsafe_code)]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use esp_hal::clock::CpuClock;
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp32_sdr_fw::hal::bss_dma_bounds;
use esp32_sdr_fw::hal::esp32s3::usb_otg::{USB_OTG_EP_OUT_BUF_LEN, UsbOtgSerial};
use esp32_sdr_fw::hal::esp32s3::wifi_mac::{WIFI_MAX_MPDU, WifiMac, WifiRate};
use esp32_sdr_fw::hal::spsc::SpscChannel;
use sdr_core::dsp::crc16_ccitt_bytes;
use static_cell::{ConstStaticCell, StaticCell};

const WMON_MAGIC: [u8; 4] = *b"WMON";
const WMON_HDR_LEN: usize = 16;
const MAX_WMON_FRAME: usize = WMON_HDR_LEN + WIFI_MAX_MPDU;
const RX_SLOTS: usize = 16;
const TX_SLOTS: usize = 4;
const DEFAULT_CHANNEL: u8 = 3;

#[derive(Clone, Copy)]
struct MonRxSlot {
    len: u16,
    data: [u8; MAX_WMON_FRAME],
}

impl MonRxSlot {
    const EMPTY: Self = Self {
        len: 0,
        data: [0; MAX_WMON_FRAME],
    };
}

#[derive(Clone, Copy)]
struct MonTxSlot {
    rate_idx: u8,
    len: u16,
    data: [u8; WIFI_MAX_MPDU],
}

impl MonTxSlot {
    const EMPTY: Self = Self {
        rate_idx: 0,
        len: 0,
        data: [0; WIFI_MAX_MPDU],
    };
}

static RX_RING: SpscChannel<MonRxSlot, RX_SLOTS> = SpscChannel::new();
static TX_RING: SpscChannel<MonTxSlot, TX_SLOTS> = SpscChannel::new();
static USB_OTG_EP_BUF: ConstStaticCell<[u8; USB_OTG_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_OTG_EP_OUT_BUF_LEN]);
static USB_OTG_CELL: StaticCell<UsbOtgSerial<'static>> = StaticCell::new();
static CORE1_STACK: ConstStaticCell<Stack<12_288>> = ConstStaticCell::new(Stack::new());

struct Core1Bufs {
    pending: [u8; MAX_WMON_FRAME],
    cmd: [u8; 512],
}

static CORE1_BUFS: ConstStaticCell<Core1Bufs> = ConstStaticCell::new(Core1Bufs {
    pending: [0; MAX_WMON_FRAME],
    cmd: [0; 512],
});

static TARGET_CHANNEL: AtomicU8 = AtomicU8::new(DEFAULT_CHANNEL);
static HOP_MS: AtomicU32 = AtomicU32::new(0);
static STREAM_EN: AtomicBool = AtomicBool::new(true);
static CFG_GEN: AtomicU32 = AtomicU32::new(0);
static STAT_STREAM_PKTS: AtomicU32 = AtomicU32::new(0);
static STAT_RING_DROPS: AtomicU32 = AtomicU32::new(0);
static STAT_INJECT_OK: AtomicU32 = AtomicU32::new(0);

fn parse_u32(mut s: &[u8]) -> Option<u32> {
    while let Some(&b) = s.first() {
        if b == b' ' || b == b'\t' {
            s = &s[1..];
        } else {
            break;
        }
    }
    let mut val = 0u32;
    let mut any = false;
    for &b in s {
        if b.is_ascii_digit() {
            val = val.checked_mul(10)?.checked_add(u32::from(b - b'0'))?;
            any = true;
        } else {
            break;
        }
    }
    any.then_some(val)
}

#[inline]
fn hex_nibble(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

fn rate_from_idx(idx: u8) -> WifiRate {
    match idx {
        1 => WifiRate::Ofdm24M,
        2 => WifiRate::Ofdm54M,
        3 => WifiRate::HtMcs0,
        4 => WifiRate::HtMcs5,
        5 => WifiRate::HtMcs7,
        _ => WifiRate::Ofdm6M,
    }
}

fn handle_cmd(
    line: &[u8],
    tx_prod: &mut esp32_sdr_fw::hal::spsc::SpscProducer<'static, MonTxSlot, TX_SLOTS>,
) {
    let mut start = 0usize;
    while start < line.len() && (line[start] == b' ' || line[start] == b'\t') {
        start += 1;
    }
    if start >= line.len() {
        return;
    }
    let cmd = line[start].to_ascii_uppercase();
    let rest = &line[start + 1..];
    match cmd {
        b'C' => {
            if let Some(ch) = parse_u32(rest)
                && (1..=13).contains(&ch)
            {
                TARGET_CHANNEL.store(ch as u8, Ordering::Release);
                HOP_MS.store(0, Ordering::Release);
                CFG_GEN.fetch_add(1, Ordering::AcqRel);
            }
        }
        b'H' => {
            if let Some(ms) = parse_u32(rest) {
                HOP_MS.store(ms.min(60_000), Ordering::Release);
                CFG_GEN.fetch_add(1, Ordering::AcqRel);
            }
        }
        b'M' => {
            if let Some(en) = parse_u32(rest) {
                STREAM_EN.store(en != 0, Ordering::Release);
            }
        }
        b'S' => {
            STREAM_EN.store(false, Ordering::Release);
        }
        b'T' => {
            // Format: `T <rate_idx> <hex_mpdu>`
            let mut p = rest;
            while p.first() == Some(&b' ') {
                p = &p[1..];
            }
            let Some(rate_idx) = parse_u32(p) else {
                return;
            };
            while p.first().is_some_and(u8::is_ascii_digit) {
                p = &p[1..];
            }
            while p.first() == Some(&b' ') {
                p = &p[1..];
            }
            let mut raw = [0u8; 256];
            let mut n = 0usize;
            let mut i = 0usize;
            while i + 1 < p.len() && n < raw.len() {
                if let (Some(hi), Some(lo)) = (hex_nibble(p[i]), hex_nibble(p[i + 1])) {
                    raw[n] = (hi << 4) | lo;
                    n += 1;
                    i += 2;
                } else {
                    break;
                }
            }
            if n >= 10 {
                let _ = tx_prod.try_push_with(|slot| {
                    let dst = slot.write(MonTxSlot::EMPTY);
                    dst.rate_idx = rate_idx as u8;
                    dst.len = n as u16;
                    dst.data[..n].copy_from_slice(&raw[..n]);
                    dst
                });
            }
        }
        _ => {}
    }
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let mut uart = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("UART0 init")
    .with_tx(peripherals.GPIO43);

    let base_mac_slice = esp_hal::efuse::base_mac_address();
    let raw_mac = base_mac_slice.as_bytes();
    let base_mac = [
        raw_mac[0], raw_mac[1], raw_mac[2], raw_mac[3], raw_mac[4], raw_mac[5],
    ];

    let _ = writeln!(
        uart,
        "\r\n[wifi-monitor] booting mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} ch={DEFAULT_CHANNEL}",
        base_mac[0], base_mac[1], base_mac[2], base_mac[3], base_mac[4], base_mac[5],
    );
    let (bss_end, dma_base) = bss_dma_bounds();
    assert!(bss_end <= dma_base, ".bss overlaps 0x3FCB_0000 ceiling");
    let _ = writeln!(
        uart,
        "[WARN] RF TX enabled (--features tx): operator is responsible for complying with local RF regulations, band plans, and power limits."
    );

    let mut mac = WifiMac::new(base_mac, DEFAULT_CHANNEL).expect("WifiMac bringup");
    let ep_buf = USB_OTG_EP_BUF.take();
    let unstarted_otg = UsbOtgSerial::init_unstarted(
        &USB_OTG_CELL,
        peripherals.USB_FS,
        peripherals.GPIO20,
        peripherals.GPIO19,
        ep_buf,
    );

    let (mut rx_prod, mut rx_cons) = RX_RING.split();
    let (mut tx_prod, mut tx_cons) = TX_RING.split();
    let c1 = CORE1_BUFS.take();

    let mut cpu = CpuControl::new(peripherals.CPU_CTRL);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let otg = unstarted_otg.into_device();
            let mut cmd_len = 0usize;
            let mut pend_off = 0usize;
            let mut pend_len = 0usize;

            loop {
                otg.poll();

                while let Some(b) = otg.try_read_byte() {
                    if b == b'\n' || b == b'\r' {
                        if cmd_len > 0 {
                            handle_cmd(&c1.cmd[..cmd_len], &mut tx_prod);
                            cmd_len = 0;
                        }
                    } else if cmd_len < c1.cmd.len() {
                        c1.cmd[cmd_len] = b;
                        cmd_len += 1;
                    }
                }

                if !otg.is_configured() || !STREAM_EN.load(Ordering::Relaxed) {
                    pend_off = 0;
                    pend_len = 0;
                    while rx_cons.try_consume(|_| {}) {}
                    continue;
                }

                if pend_off < pend_len {
                    let n = otg.try_write_chunk(&c1.pending[pend_off..pend_len]);
                    pend_off += n;
                    if pend_off < pend_len {
                        continue;
                    }
                }

                if rx_cons.is_ready() {
                    let _ = rx_cons.try_consume(|slot| {
                        let len = usize::from(slot.len).min(MAX_WMON_FRAME);
                        c1.pending[..len].copy_from_slice(&slot.data[..len]);
                        pend_off = 0;
                        pend_len = len;
                    });
                    if pend_len > 0 {
                        let n = otg.try_write_chunk(&c1.pending[..pend_len]);
                        pend_off = n;
                        STAT_STREAM_PKTS.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
        })
        .expect("start Core 1 wifi-monitor");

    let _ = writeln!(uart, "[wifi-monitor] Core 1 USB-OTG WMON bridge online");

    let t_boot = Instant::now();
    let mut seen_cfg = CFG_GEN.load(Ordering::Acquire);
    let mut last_hop = Instant::now();
    let mut last_log = Instant::now();

    loop {
        let cfg = CFG_GEN.load(Ordering::Acquire);
        if cfg != seen_cfg {
            seen_cfg = cfg;
            let ch = TARGET_CHANNEL.load(Ordering::Acquire);
            if ch != mac.channel() {
                let _ = mac.set_channel(ch);
            }
            last_hop = Instant::now();
        }

        let hop_ms = HOP_MS.load(Ordering::Relaxed);
        if hop_ms > 0 && last_hop.elapsed() >= Duration::from_millis(u64::from(hop_ms)) {
            let next_ch = (mac.channel() % 13) + 1;
            let _ = mac.set_channel(next_ch);
            TARGET_CHANNEL.store(next_ch, Ordering::Relaxed);
            last_hop = Instant::now();
        }

        // Drain hardware-FCS-verified 802.11 frames into WMON SPSC ring.
        let cur_ch = mac.channel();
        let _ = mac.poll_rx(|meta, mpdu| {
            if !STREAM_EN.load(Ordering::Relaxed) || mpdu.is_empty() || mpdu.len() > WIFI_MAX_MPDU {
                return;
            }
            let ts_us = t_boot.elapsed().as_micros() as u32;
            let total_len = WMON_HDR_LEN + mpdu.len();
            if !rx_prod.try_push_with(|slot| {
                let dst = slot.write(MonRxSlot::EMPTY);
                dst.len = total_len as u16;
                let b = &mut dst.data;
                b[0..4].copy_from_slice(&WMON_MAGIC);
                b[4] = cur_ch;
                b[5] = meta.rssi as u8;
                b[6] = meta.sig_mode;
                b[7] = meta.rate;
                b[8..12].copy_from_slice(&ts_us.to_le_bytes());
                b[12..14].copy_from_slice(&(mpdu.len() as u16).to_le_bytes());
                b[WMON_HDR_LEN..total_len].copy_from_slice(mpdu);
                // CRC-16 over header bytes [4..14] + MPDU bytes (with CRC field zeroed during calc).
                b[14] = 0;
                b[15] = 0;
                let crc = crc16_ccitt_bytes(&b[4..total_len]);
                b[14..16].copy_from_slice(&crc.to_le_bytes());
                dst
            }) {
                STAT_RING_DROPS.fetch_add(1, Ordering::Relaxed);
            }
        });

        // Transmit any host-injected raw 802.11 MPDUs.
        while tx_cons.is_ready() {
            let _ = tx_cons.try_consume(|slot| {
                let len = usize::from(slot.len).min(WIFI_MAX_MPDU);
                if mac.tx_frame(&slot.data[..len], rate_from_idx(slot.rate_idx)) {
                    STAT_INJECT_OK.fetch_add(1, Ordering::Relaxed);
                }
            });
        }

        if last_log.elapsed() >= Duration::from_secs(5) {
            let _ = writeln!(
                uart,
                "[wmon] ch={} rx={}/{} usb={} drop={} inj={}",
                mac.channel(),
                mac.rx_ok,
                mac.rx_bad_fcs,
                STAT_STREAM_PKTS.load(Ordering::Relaxed),
                STAT_RING_DROPS.load(Ordering::Relaxed),
                STAT_INJECT_OK.load(Ordering::Relaxed),
            );
            last_log = Instant::now();
        }
    }
}
