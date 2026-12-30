//! Driverless USB-OTG CDC-NCM 1.0 Ethernet NIC backed by ESP32-S3's zero-CPU `RivieraWaves`
//! RW-BLE hardware link layer (`0x6003_1000`) + bare-metal HW `AES-128-CCM` / `AES-128-CMAC`.
//!
//! Architecture:
//! - **Core 0 (`RwBleController`):** Hardware-timed `15 ms` BLE connection events with
//!   `251 B` DLE multi-PDU chaining (`MD = 1`), LE 2M PHY, CSA #2 dynamic AFH, hardware
//!   GFSK + CRC-24 + whitening + SN/NESN ARQ, and automatic Central/Peripheral discovery.
//! - **Core 1 (`UsbNcmDevice` + `EthL3Shim` + `SessionAuth` + `SarReassembler` + HW AES):**
//!   Presents a standard driverless OS Ethernet NIC (`cdc_ncm`) over native USB-OTG,
//!   runs an authenticated 4-message `AES-128-CMAC` challenge/response handshake using
//!   post-PHY hardware TRNG on every new BLE link (`LINK_GEN`) to derive a fresh 128-bit
//!   per-session AES-CCM key (eliminating `(key, nonce)` reuse across reboots), and
//!   fragments `1,280 B` IPv4/IPv6 packets into PHY-adaptive encrypted BLE PDUs (`251 B` on
//!   `1M`/`2M`, `116 B` on `Coded S=2`, `76 B` on `Coded S=8`).

#![no_std]
#![no_main]
#![deny(unsafe_code)]

use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use esp_hal::clock::CpuClock;
use esp_hal::rng::Rng;
use esp_hal::system::{CpuControl, Stack};
use esp_hal::time::{Duration, Instant};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp32_sdr_fw::boot::{INSECURE_EXAMPLE_AES128_KEY, warn_example_key};
use esp32_sdr_fw::hal::bss_dma_bounds;
use esp32_sdr_fw::hal::esp32s3::rw_ble::{BLE_MAX_PDU, BleLinkPhy, BleRole, RwBleController};
use esp32_sdr_fw::hal::esp32s3::usb_ncm::{USB_NCM_EP_OUT_BUF_LEN, UsbNcmDevice};
use esp32_sdr_fw::hal::pie::{Esp32S3Pie, init_hw_aes};
use esp32_sdr_fw::hal::spsc::SpscChannel;
use sdr_bridge::ncm::{
    ETH_HDR_LEN, EthL3Action, EthL3Shim, NCM_ETH_MAX_SEGMENT, Ntb16Builder, Ntb16Decoder,
};
use sdr_core::sar::{SAR_HDR_LEN, SarHeader, SarReassembler};
use sdr_link::crypto::{
    HANDSHAKE_MSG_LEN, SessionAuth, ccm_decrypt_in_place_with, ccm_encrypt_in_place_with,
};
use static_cell::{ConstStaticCell, StaticCell};

/// Encrypted data PDU layout (`<= 251 B`): `[session_tag: u16 LE (bit15=0)][seq: u32 LE][ct..][mic: 8 B]`.
/// Handshake control PDU layout (`52 B`): `[0x00, 0x80 (bit15=1)][HANDSHAKE_MSG: 50 B]`.
const CRYPT_HDR_LEN: usize = 6;
const CRYPT_MIC_LEN: usize = 8;
const HS_PDU_TAG: u16 = 0x8000;
const HS_PDU_LEN: usize = 2 + HANDSHAKE_MSG_LEN;
const MAX_PLAIN_PDU: usize = BLE_MAX_PDU - CRYPT_HDR_LEN - CRYPT_MIC_LEN; // 237 B
const MAX_SAR_CHUNK: usize = MAX_PLAIN_PDU - SAR_HDR_LEN; // 231 B (251 B PDU for 1M/2M)
/// `LE Coded S=2` (`500 kbps`, `16 us/B`) SAR chunk: `6 + 6 + 96 + 8 = 116 B` PDU
/// (`2.34 ms` one-way, `4.82 ms` full-duplex; `14 <= 24` frags for `1,280 B` IP).
const MAX_SAR_CHUNK_S2: usize = 96;
/// `LE Coded S=8` (`125 kbps`, `64 us/B`) SAR chunk: `6 + 6 + 56 + 8 = 76 B` PDU
/// (`5.58 ms` one-way, `11.3 ms` full-duplex <= `12.5 ms` event budget; `23 <= 24` frags for `1,280 B` IP).
const MAX_SAR_CHUNK_S8: usize = 56;
const MAX_IP_MTU: usize = 1_280;
const PDU_RING_SLOTS: usize = 32;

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
    reasm: SarReassembler<1_300, 4, 24>,
    tx_ip: [u8; MAX_IP_MTU],
    local_reply: [u8; NCM_ETH_MAX_SEGMENT as usize],
    rx_eth: [u8; NCM_ETH_MAX_SEGMENT as usize],
    plain: [u8; MAX_PLAIN_PDU],
}

impl Core1State {
    const fn new() -> Self {
        Self {
            reasm: SarReassembler::new(2_500),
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
/// Active/pending BLE PHY code for TX SAR sizing (`0=1M/2M, 2=S2, 3=S8`).
static TX_PHY_MODE: AtomicU8 = AtomicU8::new(0);
static STAT_IP_TX: AtomicU32 = AtomicU32::new(0);
static STAT_IP_RX: AtomicU32 = AtomicU32::new(0);
static STAT_MIC_FAIL: AtomicU32 = AtomicU32::new(0);
static STAT_SESS_TAG: AtomicU16 = AtomicU16::new(0);

#[inline]
fn build_nonce(dir_bit: u8, session_tag: u16, seq: u32) -> [u8; 13] {
    let mut n = [0u8; 13];
    n[0] = dir_bit;
    n[1..3].copy_from_slice(&session_tag.to_le_bytes());
    n[3..7].copy_from_slice(&seq.to_le_bytes());
    n[7..13].copy_from_slice(b"RWBLE!");
    n
}

fn enqueue_hs_pdu(
    tx_prod: &mut esp32_sdr_fw::hal::spsc::SpscProducer<'static, BlePduSlot, PDU_RING_SLOTS>,
    msg: &[u8; HANDSHAKE_MSG_LEN],
) -> bool {
    tx_prod.try_push_with(|slot| {
        let dst = slot.write(BlePduSlot::EMPTY);
        dst.len = HS_PDU_LEN as u8;
        dst.data[0..2].copy_from_slice(&HS_PDU_TAG.to_le_bytes());
        dst.data[2..HS_PDU_LEN].copy_from_slice(msg);
        dst
    })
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
    .with_tx(peripherals.GPIO43)
    .with_rx(peripherals.GPIO44);

    init_hw_aes(peripherals.AES);

    let base_mac_slice = esp_hal::efuse::base_mac_address();
    let raw_mac = base_mac_slice.as_bytes();
    let base_mac = [
        raw_mac[0], raw_mac[1], raw_mac[2], raw_mac[3], raw_mac[4], raw_mac[5],
    ];
    let shim = EthL3Shim::from_base_mac(base_mac);

    let _ = writeln!(
        uart,
        "\r\n[ble-ncm] booting mac={:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} role=AUTO",
        base_mac[0], base_mac[1], base_mac[2], base_mac[3], base_mac[4], base_mac[5],
    );
    let (bss_end, dma_base) = bss_dma_bounds();
    assert!(bss_end <= dma_base, ".bss overlaps 0x3FCB_0000 ceiling");
    let _ = writeln!(
        uart,
        "[WARN] RF TX enabled (--features tx): operator is responsible for complying with local RF regulations, band plans, and power limits."
    );
    warn_example_key(&mut uart);

    // Enable RW-BLE RF PHY FIRST so hardware RNG draws true physical RF noise entropy!
    let mut ble = RwBleController::new(base_mac).expect("RW-BLE bringup");
    let mut init_salt = [0u8; 16];
    Rng::new().read(&mut init_salt);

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
            let rng = Rng::new();
            let mut auth = SessionAuth::new(
                *b"BLHS",
                *INSECURE_EXAMPLE_AES128_KEY.as_bytes(),
                [0u8; 6],
                init_salt,
            );
            let mut tx_ip_len = 0usize;
            let mut tx_ip_off = 0usize;
            let mut tx_msg_id = 0u16;
            let mut seen_link_gen = 0u32;
            let mut last_hello_ms = 0u32;
            let mut init_commit_ms = 0u32;
            let mut rx_ntb_skip = 0usize;
            let mut local_reply_len = 0usize;
            let t_boot = Instant::now();

            loop {
                let now_ms = t_boot.elapsed().as_millis() as u32;
                ncm.poll(now_ms);

                // Start a fresh 128-bit TRNG session handshake whenever a new BLE link connects.
                let link_gen = LINK_GEN.load(Ordering::Acquire);
                if link_gen != seen_link_gen {
                    seen_link_gen = link_gen;
                    let dir_tx = ROLE_IS_CENTRAL.load(Ordering::Acquire);
                    let mut fresh = [0u8; 16];
                    rng.read(&mut fresh);
                    auth.reset([dir_tx, 0, 0, 0, 0, 0], fresh);
                    STAT_SESS_TAG.store(0, Ordering::Relaxed);
                    last_hello_ms = 0;
                    tx_ip_len = 0;
                    tx_ip_off = 0;
                }
                let link_up = LINK_UP.load(Ordering::Acquire);
                if !link_up && tx_ip_len > 0 {
                    tx_ip_len = 0;
                    tx_ip_off = 0;
                }

                // If we committed as initiator (`HELLO_FINISH` sent) and `HELLO_CONFIRM` has not
                // yet arrived, retry `HELLO_FINISH` every 150 ms; fall back to a fresh reset after
                // 1.5 s if the responder genuinely lost state mid-handshake.
                if link_up && auth.is_unconfirmed_initiator() {
                    if init_commit_ms == 0 {
                        init_commit_ms = now_ms.max(1);
                        last_hello_ms = now_ms.max(1);
                    } else if now_ms.wrapping_sub(init_commit_ms) >= 1_500 {
                        let dir_tx = ROLE_IS_CENTRAL.load(Ordering::Acquire);
                        let mut fresh = [0u8; 16];
                        rng.read(&mut fresh);
                        auth.reset([dir_tx, 0, 0, 0, 0, 0], fresh);
                        STAT_SESS_TAG.store(0, Ordering::Relaxed);
                        init_commit_ms = 0;
                        last_hello_ms = 0;
                    } else if now_ms.wrapping_sub(last_hello_ms) >= 150
                        && tx_prod.has_space()
                        && let Some((_, fin)) = auth.pending_finish_msg(Esp32S3Pie)
                        && enqueue_hs_pdu(&mut tx_prod, &fin)
                    {
                        last_hello_ms = now_ms.max(1);
                    }
                } else {
                    init_commit_ms = 0;
                }

                // Initiate CMAC challenge/response over BLE PDUs once link is up.
                if link_up
                    && !auth.is_established()
                    && tx_prod.has_space()
                    && (last_hello_ms == 0 || now_ms.wrapping_sub(last_hello_ms) >= 120)
                {
                    let req = auth.build_hello_req(Esp32S3Pie);
                    if enqueue_hs_pdu(&mut tx_prod, &req) {
                        last_hello_ms = now_ms.max(1);
                    }
                }

                // 0b. If USB host interface is not yet up, still process BLE session handshakes.
                if !ncm.is_link_up() {
                    while rx_cons.is_ready() {
                        let _ = rx_cons.try_consume(|slot| {
                            let len = usize::from(slot.len);
                            if len != HS_PDU_LEN {
                                return;
                            }
                            let tag = u16::from_le_bytes([slot.data[0], slot.data[1]]);
                            if tag != HS_PDU_TAG {
                                return;
                            }
                            let dir_rx =
                                1u8.saturating_sub(ROLE_IS_CENTRAL.load(Ordering::Acquire));
                            let peer_id = [dir_rx, 0, 0, 0, 0, 0];
                            let mut chal = [0u8; 16];
                            rng.read(&mut chal);
                            if let Some(reply) = auth.on_rx_handshake(
                                Esp32S3Pie,
                                peer_id,
                                &slot.data[2..HS_PDU_LEN],
                                chal,
                            ) {
                                let _ = enqueue_hs_pdu(&mut tx_prod, &reply);
                            }
                            if let Some(s) = auth.active() {
                                STAT_SESS_TAG.store(s.session_tag, Ordering::Relaxed);
                            }
                        });
                    }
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
                                if !(2..=BLE_MAX_PDU).contains(&len) {
                                    return;
                                }
                                let dir_rx =
                                    1u8.saturating_sub(ROLE_IS_CENTRAL.load(Ordering::Acquire));
                                let peer_id = [dir_rx, 0, 0, 0, 0, 0];
                                let tag = u16::from_le_bytes([slot.data[0], slot.data[1]]);
                                if tag == HS_PDU_TAG {
                                    if len != HS_PDU_LEN {
                                        return;
                                    }
                                    let mut chal = [0u8; 16];
                                    rng.read(&mut chal);
                                    if let Some(reply) = auth.on_rx_handshake(
                                        Esp32S3Pie,
                                        peer_id,
                                        &slot.data[2..HS_PDU_LEN],
                                        chal,
                                    ) {
                                        let _ = enqueue_hs_pdu(&mut tx_prod, &reply);
                                    }
                                    if let Some(s) = auth.active() {
                                        STAT_SESS_TAG.store(s.session_tag, Ordering::Relaxed);
                                    }
                                    return;
                                }

                                if len <= CRYPT_HDR_LEN + CRYPT_MIC_LEN {
                                    return;
                                }
                                let seq = u32::from_le_bytes([
                                    slot.data[2],
                                    slot.data[3],
                                    slot.data[4],
                                    slot.data[5],
                                ]);
                                let Some(skey) = auth.check_rx_data(&peer_id, tag, seq).copied()
                                else {
                                    return;
                                };
                                let ct_len = len - CRYPT_HDR_LEN - CRYPT_MIC_LEN;
                                c1_state.plain[..ct_len].copy_from_slice(
                                    &slot.data[CRYPT_HDR_LEN..CRYPT_HDR_LEN + ct_len],
                                );
                                let mut mic = [0u8; CRYPT_MIC_LEN];
                                mic.copy_from_slice(&slot.data[CRYPT_HDR_LEN + ct_len..len]);
                                let nonce = build_nonce(dir_rx, tag, seq);
                                if !ccm_decrypt_in_place_with(
                                    Esp32S3Pie,
                                    &skey,
                                    &nonce,
                                    &slot.data[..CRYPT_HDR_LEN],
                                    &mut c1_state.plain[..ct_len],
                                    &mic,
                                ) {
                                    STAT_MIC_FAIL.fetch_add(1, Ordering::Relaxed);
                                    return;
                                }
                                auth.commit_rx_seq(seq);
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
                    && link_up
                    && auth.is_established()
                {
                    let Some((_, skey, stag, seq)) = auth.next_tx_seq() else {
                        let dir_tx = ROLE_IS_CENTRAL.load(Ordering::Acquire);
                        let mut fresh = [0u8; 16];
                        rng.read(&mut fresh);
                        auth.reset([dir_tx, 0, 0, 0, 0, 0], fresh);
                        STAT_SESS_TAG.store(0, Ordering::Relaxed);
                        tx_ip_len = 0;
                        tx_ip_off = 0;
                        break;
                    };
                    let sar_limit = match TX_PHY_MODE.load(Ordering::Acquire) {
                        3 => MAX_SAR_CHUNK_S8,
                        2 => MAX_SAR_CHUNK_S2,
                        _ => MAX_SAR_CHUNK,
                    };
                    let take = (tx_ip_len - tx_ip_off).min(sar_limit);
                    let hdr = SarHeader {
                        msg_id: tx_msg_id,
                        offset: tx_ip_off as u16,
                        total_len: tx_ip_len as u16,
                    };
                    hdr.encode_into(&mut c1_state.plain[..SAR_HDR_LEN]);
                    c1_state.plain[SAR_HDR_LEN..SAR_HDR_LEN + take]
                        .copy_from_slice(&c1_state.tx_ip[tx_ip_off..tx_ip_off + take]);
                    let pt_len = SAR_HDR_LEN + take;
                    let mut crypt_hdr = [0u8; CRYPT_HDR_LEN];
                    crypt_hdr[0..2].copy_from_slice(&stag.to_le_bytes());
                    crypt_hdr[2..6].copy_from_slice(&seq.to_le_bytes());
                    let dir_tx = ROLE_IS_CENTRAL.load(Ordering::Acquire);
                    let nonce = build_nonce(dir_tx, stag, seq);
                    if let Some(mic) = ccm_encrypt_in_place_with(
                        Esp32S3Pie,
                        &skey,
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
                                        if !link_up || !auth.is_established() {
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
    let mut cmd_buf = [0u8; 32];
    let mut cmd_len = 0usize;
    let mut last_log = Instant::now();
    loop {
        // Non-blocking UART0 PHY control (`phy 1m|2m|s2|s8`, issued on Central).
        if uart.read_ready() {
            let mut tmp = [0u8; 16];
            if let Ok(n) = uart.read_buffered(&mut tmp) {
                for &b in &tmp[..n] {
                    if b == b'\n' || b == b'\r' {
                        if cmd_len > 0 {
                            if let Ok(s) = core::str::from_utf8(&cmd_buf[..cmd_len])
                                && let Some(arg) = s.trim().strip_prefix("phy ")
                            {
                                let req = match arg.trim() {
                                    "1m" => Some(BleLinkPhy::Le1M),
                                    "2m" => Some(BleLinkPhy::Le2M),
                                    "s2" => Some(BleLinkPhy::LeCodedS2),
                                    "s8" => Some(BleLinkPhy::LeCodedS8),
                                    _ => None,
                                };
                                if let Some(p) = req {
                                    let ok = ble.request_phy(p);
                                    let mode = match ble.effective_tx_phy() {
                                        BleLinkPhy::LeCodedS8 => 3,
                                        BleLinkPhy::LeCodedS2 => 2,
                                        BleLinkPhy::Le1M | BleLinkPhy::Le2M => 0,
                                    };
                                    TX_PHY_MODE.store(mode, Ordering::Release);
                                    let _ = writeln!(
                                        uart,
                                        "[ble-ncm] cmd: phy={} queued={}",
                                        p.label(),
                                        ok
                                    );
                                }
                            }
                            cmd_len = 0;
                        }
                    } else if cmd_len < cmd_buf.len() {
                        cmd_buf[cmd_len] = b;
                        cmd_len += 1;
                    }
                }
            }
        }

        if ble.is_connected() {
            let mode = match ble.effective_tx_phy() {
                BleLinkPhy::LeCodedS8 => 3,
                BleLinkPhy::LeCodedS2 => 2,
                BleLinkPhy::Le1M | BleLinkPhy::Le2M => 0,
            };
            TX_PHY_MODE.store(mode, Ordering::Release);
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
                let _ = writeln!(
                    uart,
                    "[ble-ncm] LINK LOST (ev={} rx_ev={} tx_ack={} rx_pdu={}) -> re-discovering",
                    ble.events, ble.rx_events, ble.tx_acked, ble.rx_pdus
                );
            }
        } else {
            LINK_UP.store(false, Ordering::Relaxed);
            TX_PHY_MODE.store(0, Ordering::Release);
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
                "[ble-ncm] up={} role={:?} phy={} ch={} sess=0x{:04x} ev={} rx_ev={} tx_ack={} rx_pdu={} rssi={}dBm ip_tx={} ip_rx={} mic_fail={}",
                ble.is_connected(),
                ble.role(),
                ble.active_phy().label(),
                ble.active_channel_count(),
                STAT_SESS_TAG.load(Ordering::Relaxed),
                ble.events,
                ble.rx_events,
                ble.tx_acked,
                ble.rx_pdus,
                ble.last_rssi,
                STAT_IP_TX.load(Ordering::Relaxed),
                STAT_IP_RX.load(Ordering::Relaxed),
                STAT_MIC_FAIL.load(Ordering::Relaxed),
            );
            last_log = Instant::now();
        }
    }
}
