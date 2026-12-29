//! Driverless USB-OTG CDC-NCM 1.0 Ethernet NIC backed by ESP32-S3's zero-CPU `RivieraWaves`
//! RW-BLE hardware link layer (`0x6003_1000`) + bare-metal HW `AES-128-CCM`.
//!
//! Architecture:
//! - **Core 0 (`RwBleController`):** Hardware-timed `15 ms` BLE connection events with
//!   `251 B` DLE multi-PDU chaining (`MD = 1`), hardware GFSK + CRC-24 + whitening + SN/NESN
//!   ARQ, and automatic Central/Peripheral discovery via eFuse MAC election.
//! - **Core 1 (`UsbNcmDevice` + `EthL3Shim` + `SarReassembler` + HW `AES-128-CCM`):** Presents
//!   a standard driverless OS Ethernet NIC (`cdc_ncm`) over native USB-OTG (`GPIO19`/`GPIO20`),
//!   fragments `1,280 B` IPv4/IPv6 packets into `237 B` encrypted BLE PDUs (`+ 6 B` nonce/seq
//!   `+ 8 B` AES-128-CCM MIC = `251 B`), and exchanges PDUs with Core 0 via lock-free SPSC rings.

#![no_std]
#![no_main]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use esp_hal::clock::CpuClock;
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp32_sdr_fw::hal::esp32s3::rw_ble::{BLE_MAX_PDU, BleRole, RwBleController};
use esp32_sdr_fw::hal::esp32s3::usb_ncm::{USB_NCM_EP_OUT_BUF_LEN, UsbNcmDevice};
use esp32_sdr_fw::hal::pie::{Esp32S3Pie, init_hw_aes};
use esp32_sdr_fw::hal::spsc::SpscChannel;
use sdr_bridge::ncm::{
    ETH_HDR_LEN, EthL3Action, EthL3Shim, NCM_ETH_MAX_SEGMENT, Ntb16Builder, Ntb16Decoder,
};
use sdr_core::sar::{SAR_HDR_LEN, SarHeader, SarReassembler};
use sdr_link::crypto::{ccm_decrypt_in_place_with, ccm_encrypt_in_place_with};
use static_cell::{ConstStaticCell, StaticCell};

/// Test-only AES-128 PSK (override with a unique key in production deployments).
const INSECURE_EXAMPLE_AES128_KEY: [u8; 16] = *b"esp32-sdr-ble2m!";

/// Encrypted PDU wire layout (`<= 251 B`): `[epoch: u16 LE][seq: u32 LE][ciphertext..][mic: 8 B]`.
const CRYPT_HDR_LEN: usize = 6;
const CRYPT_MIC_LEN: usize = 8;
const MAX_PLAIN_PDU: usize = BLE_MAX_PDU - CRYPT_HDR_LEN - CRYPT_MIC_LEN; // 237 B
const MAX_SAR_CHUNK: usize = MAX_PLAIN_PDU - SAR_HDR_LEN; // 231 B
const MAX_IP_MTU: usize = 1_280;
const PDU_RING_SLOTS: usize = 16;

#[derive(Clone, Copy)]
struct BlePduSlot {
    len: u8,
    data: [u8; BLE_MAX_PDU],
}

impl BlePduSlot {
    const EMPTY: Self = Self {
        len: 0,
        data: [0; BLE_MAX_PDU],
    };
}

static TX_RING: SpscChannel<BlePduSlot, PDU_RING_SLOTS> = SpscChannel::new();
static RX_RING: SpscChannel<BlePduSlot, PDU_RING_SLOTS> = SpscChannel::new();

struct Core1State {
    reasm: SarReassembler<1_300, 4, 21>,
    tx_ip: [u8; MAX_IP_MTU],
    local_reply: [u8; NCM_ETH_MAX_SEGMENT as usize],
    rx_eth: [u8; NCM_ETH_MAX_SEGMENT as usize],
    plain: [u8; MAX_PLAIN_PDU],
}

impl Core1State {
    const fn new() -> Self {
        Self {
            reasm: SarReassembler::new(1_500),
            tx_ip: [0; MAX_IP_MTU],
            local_reply: [0; NCM_ETH_MAX_SEGMENT as usize],
            rx_eth: [0; NCM_ETH_MAX_SEGMENT as usize],
            plain: [0; MAX_PLAIN_PDU],
        }
    }
}

static CORE1_STATE: ConstStaticCell<Core1State> = ConstStaticCell::new(Core1State::new());
static USB_NCM_EP_BUF: ConstStaticCell<[u8; USB_NCM_EP_OUT_BUF_LEN]> =
    ConstStaticCell::new([0u8; USB_NCM_EP_OUT_BUF_LEN]);
static USB_NCM_CELL: StaticCell<UsbNcmDevice<'static>> = StaticCell::new();
static CORE1_STACK: ConstStaticCell<Stack<8_192>> = ConstStaticCell::new(Stack::new());

static LINK_UP: AtomicBool = AtomicBool::new(false);
static LINK_GEN: AtomicU32 = AtomicU32::new(0);
static ROLE_IS_CENTRAL: AtomicU8 = AtomicU8::new(0);
static STAT_IP_TX: AtomicU32 = AtomicU32::new(0);
static STAT_IP_RX: AtomicU32 = AtomicU32::new(0);
static STAT_MIC_FAIL: AtomicU32 = AtomicU32::new(0);

fn build_nonce(dir_bit: u8, epoch: u16, seq: u32) -> [u8; 13] {
    let mut n = [0u8; 13];
    n[0] = dir_bit;
    n[1..3].copy_from_slice(&epoch.to_le_bytes());
    n[3..7].copy_from_slice(&seq.to_le_bytes());
    n[7..13].copy_from_slice(b"RWBLE!");
    n
}

#[allow(clippy::too_many_lines)]
#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let mut uart = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("UART0 init")
    .with_tx(peripherals.GPIO43);

    init_hw_aes(peripherals.AES);

    let base_mac_slice = esp_hal::efuse::base_mac_address();
    let raw_mac = base_mac_slice.as_bytes();
    let base_mac = [
        raw_mac[0], raw_mac[1], raw_mac[2], raw_mac[3], raw_mac[4], raw_mac[5],
    ];
    let shim = EthL3Shim::from_base_mac(base_mac);
    let boot_epoch = ((esp_hal::rng::Rng::new().random() & 0xFFFF) as u16).max(1);

    let _ = writeln!(
        uart,
        "\r\n[ble-ncm] booting mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} role=AUTO epoch={boot_epoch}",
        base_mac[0], base_mac[1], base_mac[2], base_mac[3], base_mac[4], base_mac[5],
    );

    let mut ble = RwBleController::new(base_mac).expect("RW-BLE bringup");
    let _ = writeln!(
        uart,
        "[ble-ncm] RW-BLE 0x60031000 online (VERSION=0x09001B00)"
    );

    let ep_buf = USB_NCM_EP_BUF.take();
    let unstarted_ncm = UsbNcmDevice::init_unstarted(
        &USB_NCM_CELL,
        peripherals.USB_FS,
        peripherals.GPIO20,
        peripherals.GPIO19,
        ep_buf,
        &shim,
    );

    let (mut tx_prod, mut tx_cons) = TX_RING.split();
    let (mut rx_prod, mut rx_cons) = RX_RING.split();

    let c1_state = CORE1_STATE.take();
    let mut cpu = CpuControl::new(peripherals.CPU_CTRL);
    let _guard = cpu
        .start_app_core(CORE1_STACK.take(), move || {
            let ncm = unstarted_ncm.into_device();
            let eth_shim = shim;
            let mut tx_ip_len = 0usize;
            let mut tx_ip_off = 0usize;
            let mut tx_msg_id = 0u16;
            let mut tx_seq = 1u32;
            let mut seen_link_gen = 0u32;
            let mut session_rx_epoch: Option<u16> = None;
            let mut last_rx_seq = 0u32;
            let mut rx_ntb_skip = 0usize;
            let mut local_reply_len = 0usize;
            let t_boot = Instant::now();

            loop {
                let now_ms = t_boot.elapsed().as_millis() as u32;
                ncm.poll(now_ms);

                // Reset RX replay latch only when a fresh BLE connection starts.
                let link_gen = LINK_GEN.load(Ordering::Acquire);
                if link_gen != seen_link_gen {
                    seen_link_gen = link_gen;
                    session_rx_epoch = None;
                    last_rx_seq = 0;
                }
                // Drop any in-flight IP fragmentation immediately on disconnect so local
                // ARP/ND handling never stalls and stale tail fragments never leak on reconnect.
                if !LINK_UP.load(Ordering::Acquire) && tx_ip_len > 0 {
                    tx_ip_len = 0;
                    tx_ip_off = 0;
                }

                // 1. Drain local ARP/ND replies + RX BLE PDUs -> HW AES-128-CCM -> SAR -> USB NTB IN.
                if ncm.tx_ready() && (local_reply_len > 0 || rx_cons.is_ready()) {
                    let mut commit_len = 0usize;
                    if let Some((ntb_buf, max_sz, seq)) = ncm.tx_ntb_mut()
                        && let Some(mut builder) = Ntb16Builder::new(ntb_buf, max_sz, seq)
                    {
                        if local_reply_len > 0
                            && builder.try_push(&c1_state.local_reply[..local_reply_len])
                        {
                            local_reply_len = 0;
                        }
                        while builder.remaining_slots() >= 2
                            && builder.can_fit(NCM_ETH_MAX_SEGMENT as usize)
                            && rx_cons.is_ready()
                        {
                            let _ = rx_cons.try_consume(|slot| {
                                let len = usize::from(slot.len);
                                if len <= CRYPT_HDR_LEN + CRYPT_MIC_LEN || len > BLE_MAX_PDU {
                                    return;
                                }
                                let epoch = u16::from_le_bytes([slot.data[0], slot.data[1]]);
                                let seq = u32::from_le_bytes([
                                    slot.data[2],
                                    slot.data[3],
                                    slot.data[4],
                                    slot.data[5],
                                ]);
                                let ct_len = len - CRYPT_HDR_LEN - CRYPT_MIC_LEN;
                                c1_state.plain[..ct_len].copy_from_slice(
                                    &slot.data[CRYPT_HDR_LEN..CRYPT_HDR_LEN + ct_len],
                                );
                                let mut mic = [0u8; CRYPT_MIC_LEN];
                                mic.copy_from_slice(&slot.data[CRYPT_HDR_LEN + ct_len..len]);
                                let dir_rx =
                                    1u8.saturating_sub(ROLE_IS_CENTRAL.load(Ordering::Acquire));
                                let nonce = build_nonce(dir_rx, epoch, seq);
                                if !ccm_decrypt_in_place_with(
                                    Esp32S3Pie,
                                    &INSECURE_EXAMPLE_AES128_KEY,
                                    &nonce,
                                    &slot.data[..CRYPT_HDR_LEN],
                                    &mut c1_state.plain[..ct_len],
                                    &mic,
                                ) {
                                    STAT_MIC_FAIL.fetch_add(1, Ordering::Relaxed);
                                    return;
                                }
                                // Session-latched monotonic (epoch, seq) replay/duplicate filter:
                                // once an authenticated peer epoch is latched for this link_gen,
                                // reject any mismatched epoch or non-increasing sequence number.
                                if let Some(latched) = session_rx_epoch {
                                    if epoch != latched || seq <= last_rx_seq {
                                        return;
                                    }
                                } else {
                                    session_rx_epoch = Some(epoch);
                                }
                                last_rx_seq = seq;
                                if let Some(ip_len) = c1_state.reasm.push_fragment(
                                    0,
                                    &c1_state.plain[..ct_len],
                                    now_ms,
                                    &mut c1_state.rx_eth[ETH_HDR_LEN..],
                                ) {
                                    let ver = c1_state.rx_eth[ETH_HDR_LEN] >> 4;
                                    let etype: Option<u16> = match ver {
                                        4 if ip_len >= 20 => Some(0x0800),
                                        6 if ip_len >= 40 => Some(0x86DD),
                                        _ => None,
                                    };
                                    if let Some(et) = etype {
                                        c1_state.rx_eth[0..6].copy_from_slice(&eth_shim.host_mac);
                                        c1_state.rx_eth[6..12].copy_from_slice(&eth_shim.peer_mac);
                                        c1_state.rx_eth[12..14].copy_from_slice(&et.to_be_bytes());
                                        STAT_IP_RX.fetch_add(1, Ordering::Relaxed);
                                        let _ = builder
                                            .try_push(&c1_state.rx_eth[..ETH_HDR_LEN + ip_len]);
                                    }
                                }
                            });
                        }
                        commit_len = builder.finish();
                    }
                    if commit_len > 0 {
                        ncm.commit_tx_ntb(commit_len);
                    }
                }

                // 3. Fragment in-flight IP packet into encrypted 251 B BLE PDUs.
                while tx_ip_off < tx_ip_len
                    && tx_prod.has_space()
                    && LINK_UP.load(Ordering::Relaxed)
                {
                    let take = (tx_ip_len - tx_ip_off).min(MAX_SAR_CHUNK);
                    let hdr = SarHeader {
                        msg_id: tx_msg_id,
                        offset: tx_ip_off as u16,
                        total_len: tx_ip_len as u16,
                    };
                    hdr.encode_into(&mut c1_state.plain[..SAR_HDR_LEN]);
                    c1_state.plain[SAR_HDR_LEN..SAR_HDR_LEN + take]
                        .copy_from_slice(&c1_state.tx_ip[tx_ip_off..tx_ip_off + take]);
                    let pt_len = SAR_HDR_LEN + take;
                    let seq = tx_seq;
                    tx_seq = tx_seq.wrapping_add(1);
                    let mut crypt_hdr = [0u8; CRYPT_HDR_LEN];
                    crypt_hdr[0..2].copy_from_slice(&boot_epoch.to_le_bytes());
                    crypt_hdr[2..6].copy_from_slice(&seq.to_le_bytes());
                    let dir_tx = ROLE_IS_CENTRAL.load(Ordering::Acquire);
                    let nonce = build_nonce(dir_tx, boot_epoch, seq);
                    if let Some(mic) = ccm_encrypt_in_place_with(
                        Esp32S3Pie,
                        &INSECURE_EXAMPLE_AES128_KEY,
                        &nonce,
                        &crypt_hdr,
                        &mut c1_state.plain[..pt_len],
                    ) {
                        let total_len = CRYPT_HDR_LEN + pt_len + CRYPT_MIC_LEN;
                        let pushed = tx_prod.try_push_with(|slot| {
                            let dst = slot.write(BlePduSlot::EMPTY);
                            dst.len = total_len as u8;
                            dst.data[..CRYPT_HDR_LEN].copy_from_slice(&crypt_hdr);
                            dst.data[CRYPT_HDR_LEN..CRYPT_HDR_LEN + pt_len]
                                .copy_from_slice(&c1_state.plain[..pt_len]);
                            dst.data[CRYPT_HDR_LEN + pt_len..total_len].copy_from_slice(&mic);
                            dst
                        });
                        if pushed {
                            tx_ip_off += take;
                            if tx_ip_off >= tx_ip_len {
                                tx_ip_len = 0;
                                tx_ip_off = 0;
                                STAT_IP_TX.fetch_add(1, Ordering::Relaxed);
                            }
                        } else {
                            break;
                        }
                    } else {
                        tx_ip_len = 0;
                        tx_ip_off = 0;
                        break;
                    }
                }

                // 4. Pull next IP packet from USB CDC-NCM OUT NTB (hardware NAK backpressure!).
                if tx_ip_len == 0 && local_reply_len == 0 {
                    let mut release = false;
                    if let Some(raw_ntb) = ncm.rx_ntb() {
                        if let Some(mut dec) = Ntb16Decoder::new(raw_ntb) {
                            let mut idx = 0usize;
                            let mut paused = false;
                            while let Some(eth) = dec.next_datagram() {
                                if idx < rx_ntb_skip {
                                    idx += 1;
                                    continue;
                                }
                                idx += 1;
                                match eth_shim.handle_tx_eth(eth, &mut c1_state.local_reply) {
                                    EthL3Action::ForwardIp(ip)
                                        if ip.len() <= c1_state.tx_ip.len() =>
                                    {
                                        if !LINK_UP.load(Ordering::Relaxed) {
                                            continue;
                                        }
                                        c1_state.tx_ip[..ip.len()].copy_from_slice(ip);
                                        tx_ip_len = ip.len();
                                        tx_ip_off = 0;
                                        tx_msg_id = tx_msg_id.wrapping_add(1);
                                        rx_ntb_skip = idx;
                                        paused = true;
                                        break;
                                    }
                                    EthL3Action::LocalReply(n) if n > 0 => {
                                        local_reply_len = n;
                                        rx_ntb_skip = idx;
                                        paused = true;
                                        break;
                                    }
                                    _ => {}
                                }
                            }
                            if !paused {
                                rx_ntb_skip = 0;
                                release = true;
                            }
                        } else {
                            rx_ntb_skip = 0;
                            release = true;
                        }
                    }
                    if release {
                        ncm.release_rx_ntb();
                    }
                }
            }
        })
        .expect("start Core 1 ble-ncm");

    let _ = writeln!(uart, "[ble-ncm] Core 1 CDC-NCM started; entering discovery");
    // Core 0: zero-CPU RW-BLE link-layer discovery + 15 ms connection event engine.
    let mut last_log = Instant::now();
    loop {
        if ble.is_connected() {
            // Move queued encrypted PDUs from Core 1 SPSC into RW-BLE hardware TX descriptor ring.
            while ble.tx_free_slots() > 0 && tx_cons.is_ready() {
                let _ = tx_cons.try_consume(|slot| {
                    let _ = ble.enqueue_tx_pdu(&slot.data[..usize::from(slot.len)]);
                });
            }
            if !ble.step_conn_event(|pdu| {
                let _ = rx_prod.try_push_with(|slot| {
                    let dst = slot.write(BlePduSlot::EMPTY);
                    let len = pdu.len().min(BLE_MAX_PDU);
                    dst.len = len as u8;
                    dst.data[..len].copy_from_slice(&pdu[..len]);
                    dst
                });
            }) {
                LINK_UP.store(false, Ordering::Relaxed);
                let _ = writeln!(uart, "[ble-ncm] LINK LOST -> re-discovering");
            }
        } else {
            LINK_UP.store(false, Ordering::Relaxed);
            // Discard stale TX PDUs while disconnected.
            while tx_cons.try_consume(|_| {}) {}
            if ble.auto_discover_step(350) {
                ROLE_IS_CENTRAL.store(u8::from(ble.role() == BleRole::Central), Ordering::Release);
                LINK_GEN.fetch_add(1, Ordering::Release);
                LINK_UP.store(true, Ordering::Release);
                let _ = writeln!(
                    uart,
                    "[ble-ncm] LINK UP role={:?} interval=15ms",
                    ble.role()
                );
            }
        }

        if last_log.elapsed() >= Duration::from_secs(2) {
            let _ = writeln!(
                uart,
                "[ble-ncm] up={} role={:?} ev={} rx_ev={} tx_ack={} rx_pdu={} rssi={}dBm scan={} magic={} init={} ci={} st=0x{:02x} ip_tx={} ip_rx={} mic_fail={}",
                ble.is_connected(),
                ble.role(),
                ble.events,
                ble.rx_events,
                ble.tx_acked,
                ble.rx_pdus,
                ble.last_rssi,
                ble.dbg_scan_rx,
                ble.dbg_magic_rx,
                ble.dbg_init_ok,
                ble.dbg_ci_rx,
                ble.dbg_adv_st,
                STAT_IP_TX.load(Ordering::Relaxed),
                STAT_IP_RX.load(Ordering::Relaxed),
                STAT_MIC_FAIL.load(Ordering::Relaxed),
            );
            last_log = Instant::now();
        }
    }
}
