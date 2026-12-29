//! `sdr-tun` — Native Layer-3 TUN daemon and raw radio benchmark client for
//! `esp32-sdr-rs` `link_modem` (`ESP32-S3` dual-core adaptive packet radio).
//!
//! Bridges standard OS IPv4/IPv6 networking (`tun0` on Linux, `utunN` on macOS) over
//! `sdr-bridge`'s credit-based COBS+CRC16 stream using `sdr-core`'s dynamic-MTU
//! [`SarBatchBuilder`] / [`SarReassembler`] so normal `1280..=1500 B` IP packets flow
//! seamlessly even as `sdr-link` shifts MCS tiers mid-stream.

mod os;
mod tune;

use std::collections::VecDeque;
use std::env;
use std::io;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use sdr_bridge::CobsStreamDecoder;
use sdr_bridge::modem::{
    MAX_MODEM_RAW_MSG, MAX_MODEM_WIRE_FRAME, ModemConfig, ModemDevMsg, ModemErrCode, ModemHostMsg,
    ModemStatus, ModemTelemetry, decode_dev_msg, encode_host_msg,
};
use sdr_core::sar::{SAR_HDR_LEN, SarBatchBuilder, SarHeader, SarReassembler};
use sdr_link::Mcs;

use crate::os::{SerialPort, TunDevice, install_signal_handlers, poll_fds, stop_requested};
use crate::tune::{TunGuard, TuneConfig};

/// Default pre-shared AES-128-CCM key (matches bench examples unless overridden via `--key`).
const DEFAULT_BENCH_KEY: [u8; 16] = [
    0x42, 0x13, 0x37, 0xA5, 0x5A, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD,
];

/// Host-side bulk datagram queue cap (keeps queueing bounded so `fq_codel`/BBR stay crisp).
const HOST_TX_QUEUE_CAP: usize = 32;

/// Small-packet priority threshold (bytes): TCP ACKs, ICMP pings, DNS, and interactive
/// keystrokes bypass bulk data queues and coalesce into L2 batches via [`SarBatchBuilder`].
const HI_PRIO_MAX_BYTES: usize = 128;

/// Just-in-time dynamic-MTU SAR + L2 multi-packet batching scheduler with TCP ACK priority.
struct TxScheduler {
    hi_queue: VecDeque<Vec<u8>>,
    lo_queue: VecDeque<Vec<u8>>,
    active_frag: Option<(u16, Vec<u8>, usize)>,
    next_msg_id: u16,
}

impl TxScheduler {
    fn new() -> Self {
        Self {
            hi_queue: VecDeque::with_capacity(HOST_TX_QUEUE_CAP),
            lo_queue: VecDeque::with_capacity(HOST_TX_QUEUE_CAP),
            active_frag: None,
            next_msg_id: 1,
        }
    }

    fn is_empty(&self) -> bool {
        self.active_frag.is_none() && self.hi_queue.is_empty() && self.lo_queue.is_empty()
    }

    fn total_queued(&self) -> usize {
        self.hi_queue.len() + self.lo_queue.len() + usize::from(self.active_frag.is_some())
    }

    fn enqueue(&mut self, pkt: &[u8]) -> bool {
        if pkt.is_empty() || pkt.len() > u16::MAX as usize {
            return false;
        }
        if pkt.len() <= HI_PRIO_MAX_BYTES {
            if let Some(new_ack) = parse_pure_tcp_ack(pkt) {
                for i in (0..self.hi_queue.len()).rev() {
                    let queued = &self.hi_queue[i];
                    if tcp_flow_key(queued) != Some(new_ack.flow) {
                        continue;
                    }
                    // Stop at the most recent same-flow TCP packet so we never reorder a newer
                    // TSval ahead of an intervening DUPACK, SACK, FIN, or data segment (RFC 7323).
                    if let Some(old_ack) = parse_pure_tcp_ack(queued)
                        && old_ack.window == new_ack.window
                        && new_ack
                            .ack_seq
                            .wrapping_sub(old_ack.ack_seq)
                            .wrapping_sub(1)
                            < 0x7FFF_FFFF
                    {
                        self.hi_queue.remove(i);
                    }
                    break;
                }
            }
            if self.hi_queue.len() >= HOST_TX_QUEUE_CAP {
                return false;
            }
            self.hi_queue.push_back(pkt.to_vec());
            true
        } else {
            if self.lo_queue.len() >= HOST_TX_QUEUE_CAP {
                return false;
            }
            self.lo_queue.push_back(pkt.to_vec());
            true
        }
    }

    /// Emits the next radio payload sized dynamically for the LIVE `max_payload`.
    fn next_payload(&mut self, max_payload: usize, out: &mut [u8]) -> Option<usize> {
        let cap = max_payload.min(out.len());
        if cap <= SAR_HDR_LEN {
            return None;
        }
        let max_chunk = cap - SAR_HDR_LEN;

        // 1. Continue an in-progress fragmented datagram at the live `max_payload`.
        if let Some((msg_id, dgram, mut offset)) = self.active_frag.take() {
            let take = (dgram.len() - offset).min(max_chunk);
            let hdr = SarHeader {
                msg_id,
                offset: offset as u16,
                total_len: dgram.len() as u16,
            };
            hdr.encode_into(out);
            out[SAR_HDR_LEN..SAR_HDR_LEN + take].copy_from_slice(&dgram[offset..offset + take]);
            offset += take;
            if offset < dgram.len() {
                self.active_frag = Some((msg_id, dgram, offset));
            }
            return Some(SAR_HDR_LEN + take);
        }

        // 2. Coalesce >= 2 small queued datagrams into one L2 batch when they fit together.
        let peek_small = self
            .hi_queue
            .front()
            .or_else(|| self.lo_queue.front())
            .map(Vec::len)?;
        let total_ready = self.hi_queue.len() + self.lo_queue.len();
        if total_ready >= 2
            && peek_small + 2 + SAR_HDR_LEN <= cap
            && let Some(mut batch) = SarBatchBuilder::new(out, cap)
        {
            while let Some(front) = self.hi_queue.front() {
                if !batch.can_fit(front.len()) {
                    break;
                }
                if let Some(pkt) = self.hi_queue.pop_front() {
                    let _ = batch.try_push(&pkt);
                }
            }
            while let Some(front) = self.lo_queue.front() {
                if !batch.can_fit(front.len()) {
                    break;
                }
                if let Some(pkt) = self.lo_queue.pop_front() {
                    let _ = batch.try_push(&pkt);
                }
            }
            let n = batch.finish();
            if n > 0 {
                return Some(n);
            }
        }

        // 3. Emit a single datagram (1-shot if it fits, else start dynamic fragmentation).
        let dgram = self
            .hi_queue
            .pop_front()
            .or_else(|| self.lo_queue.pop_front())?;
        let msg_id = self.next_msg_id;
        self.next_msg_id = self.next_msg_id.wrapping_add(1);
        let take = dgram.len().min(max_chunk);
        let hdr = SarHeader {
            msg_id,
            offset: 0,
            total_len: dgram.len() as u16,
        };
        hdr.encode_into(out);
        out[SAR_HDR_LEN..SAR_HDR_LEN + take].copy_from_slice(&dgram[..take]);
        if take < dgram.len() {
            self.active_frag = Some((msg_id, dgram, take));
        }
        Some(SAR_HDR_LEN + take)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct PureTcpAckInfo {
    flow: [u8; 36],
    ack_seq: u32,
    window: u16,
}

/// Extracts the canonical `(src_ip, dst_ip, src_port, dst_port)` flow key for any unfragmented
/// IPv4 or IPv6 TCP packet.
fn tcp_flow_key(pkt: &[u8]) -> Option<[u8; 36]> {
    let ver = pkt.first()? >> 4;
    let mut flow = [0u8; 36];
    let tcp_off = match ver {
        4 => {
            if pkt.len() < 20 || pkt[9] != 6 {
                return None;
            }
            if (u16::from_be_bytes([pkt[6], pkt[7]]) & 0x3FFF) != 0 {
                return None;
            }
            let ihl = usize::from(pkt[0] & 0x0F) * 4;
            if ihl < 20 || pkt.len() < ihl + 20 {
                return None;
            }
            flow[0..8].copy_from_slice(&pkt[12..20]);
            ihl
        }
        6 => {
            if pkt.len() < 60 || pkt[6] != 6 {
                return None;
            }
            flow[0..32].copy_from_slice(&pkt[8..40]);
            40
        }
        _ => return None,
    };
    flow[32..36].copy_from_slice(&pkt[tcp_off..tcp_off + 4]);
    Some(flow)
}

/// Parses a zero-payload unfragmented pure TCP ACK (IPv4 or IPv6, flags == `ACK` only,
/// no TCP SACK options) so redundant queued cumulative ACKs can be coalesced safely.
fn parse_pure_tcp_ack(pkt: &[u8]) -> Option<PureTcpAckInfo> {
    let flow = tcp_flow_key(pkt)?;
    let (tcp_off, ip_total) = match pkt[0] >> 4 {
        4 => {
            let ihl = usize::from(pkt[0] & 0x0F) * 4;
            let total = usize::from(u16::from_be_bytes([pkt[2], pkt[3]]));
            if total > pkt.len() || total < ihl + 20 {
                return None;
            }
            (ihl, total)
        }
        6 => {
            let pay_len = usize::from(u16::from_be_bytes([pkt[4], pkt[5]]));
            let total = 40 + pay_len;
            if total > pkt.len() || pay_len < 20 {
                return None;
            }
            (40, total)
        }
        _ => return None,
    };
    let tcp = &pkt[tcp_off..ip_total];
    let data_off = usize::from(tcp[12] >> 4) * 4;
    // Must be zero-payload with ACK-only flags (no SYN/FIN/RST/PSH/URG/ECE/CWR).
    if data_off < 20 || data_off != tcp.len() || tcp[13] != 0x10 {
        return None;
    }
    // Reject packets carrying SACK options (kind 5) so selective-ACK signaling is preserved.
    let mut i = 20usize;
    while i < data_off {
        match tcp[i] {
            0 => break,
            1 => i += 1,
            5 => return None,
            _ => {
                if i + 1 >= data_off {
                    return None;
                }
                let opt_len = usize::from(tcp[i + 1]);
                if opt_len < 2 || i + opt_len > data_off {
                    return None;
                }
                i += opt_len;
            }
        }
    }
    let ack_seq = u32::from_be_bytes([tcp[8], tcp[9], tcp[10], tcp[11]]);
    let window = u16::from_be_bytes([tcp[14], tcp[15]]);
    Some(PureTcpAckInfo {
        flow,
        ack_seq,
        window,
    })
}

/// Race-free monotonic credit tracker with automatic serial-drop resync via `host_tx_accepted`.
struct CreditTracker {
    max_credits: u32,
    host_frags_sent: u32,
    modem_frags_done: u32,
    host_dropped_errs: u32,
    idle_mismatch_ticks: u8,
}

impl CreditTracker {
    fn new(max_credits: u8) -> Self {
        Self {
            max_credits: u32::from(max_credits.max(1)),
            host_frags_sent: 0,
            modem_frags_done: 0,
            host_dropped_errs: 0,
            idle_mismatch_ticks: 0,
        }
    }

    fn has_credit(&self) -> bool {
        self.host_frags_sent.wrapping_sub(self.modem_frags_done) < self.max_credits
    }

    fn is_drained(&self) -> bool {
        self.host_frags_sent == self.modem_frags_done
    }

    fn on_sent(&mut self) {
        self.host_frags_sent = self.host_frags_sent.wrapping_add(1);
        self.idle_mismatch_ticks = 0;
    }

    fn on_drop_error(&mut self) {
        self.host_dropped_errs = self.host_dropped_errs.wrapping_add(1);
        self.modem_frags_done = self.modem_frags_done.wrapping_add(1);
    }

    fn on_telemetry(&mut self, tel: ModemTelemetry, prefix: &str) {
        self.modem_frags_done = tel
            .tx_ok
            .wrapping_add(tel.tx_fail)
            .wrapping_add(self.host_dropped_errs);
        let modem_idle = u32::from(tel.tx_credits) >= self.max_credits;
        let expected_accepted = self.host_frags_sent.wrapping_sub(self.host_dropped_errs);
        if modem_idle && tel.host_tx_accepted != expected_accepted {
            self.idle_mismatch_ticks = self.idle_mismatch_ticks.saturating_add(1);
            if self.idle_mismatch_ticks >= 2 {
                eprintln!(
                    "[{prefix}] credit resync: host_sent={} modem_accepted={} sdrop={}",
                    expected_accepted, tel.host_tx_accepted, tel.serial_rx_drops
                );
                self.host_frags_sent = tel.host_tx_accepted;
                self.host_dropped_errs = 0;
                self.modem_frags_done = tel.tx_ok.wrapping_add(tel.tx_fail);
                self.idle_mismatch_ticks = 0;
            }
        } else {
            self.idle_mismatch_ticks = 0;
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum RunMode {
    Tun,
    SelftestTx,
    SelftestRx,
}

struct CliArgs {
    port: String,
    baud: u32,
    dev: String,
    local_cidr: String,
    peer_ip: String,
    ipv6_cidr: Option<String>,
    mtu: u16,
    enable_tune: bool,
    enable_bbr: bool,
    net_id: u16,
    node_addr: u16,
    peer_addr: u16,
    freq_khz: u32,
    mcs_mask: u8,
    initial_mcs: u8,
    ack_mode: u8,
    max_retries: u8,
    up_streak: u8,
    rx_gain: u8,
    msk_tx_amp: u8,
    ofdm_tx_amp: u16,
    max_airtime_us: u32,
    tx_burst_max: u8,
    csa_home_ch: u8,
    initial_epoch: u32,
    hw_crypto: bool,
    key: [u8; 16],
    mode: RunMode,
    selftest_count: u32,
    selftest_size: usize,
    selftest_timeout_s: u64,
}

fn default_epoch() -> u32 {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(1, |d| d.as_secs());
    ((secs & 0xFFFF_FFFF) as u32).max(1)
}

fn parse_u16_auto(s: &str) -> Result<u16, String> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u16::from_str_radix(hex, 16).map_err(|e| format!("invalid hex u16 '{s}': {e}"))
    } else {
        s.parse::<u16>()
            .map_err(|e| format!("invalid u16 '{s}': {e}"))
    }
}

fn parse_key_hex(s: &str) -> Result<[u8; 16], String> {
    let clean = s.strip_prefix("0x").unwrap_or(s);
    if clean.len() != 32 {
        return Err(format!("--key must be 32 hex chars (got {})", clean.len()));
    }
    let mut out = [0u8; 16];
    for (i, slot) in out.iter_mut().enumerate() {
        *slot = u8::from_str_radix(&clean[i * 2..i * 2 + 2], 16)
            .map_err(|e| format!("invalid hex in --key: {e}"))?;
    }
    Ok(out)
}

fn parse_mcs_token(tok: &str) -> Result<Mcs, String> {
    match tok.trim().to_ascii_lowercase().as_str() {
        "0" | "css8" | "css-sf8" => Ok(Mcs::CssSf8),
        "1" | "css7" | "css-sf7" => Ok(Mcs::CssSf7),
        "2" | "msk1" | "msk1m" | "msk-1m-fec" => Ok(Mcs::Msk1mFec),
        "3" | "msk2" | "msk2m" | "msk-2m" => Ok(Mcs::Msk2m),
        "4" | "msk4" | "msk4m" | "msk-4m" => Ok(Mcs::Msk4m),
        "5" | "qpsk" | "ofdm-qpsk" => Ok(Mcs::OfdmQpsk),
        "6" | "16qam" | "ofdm-16qam" => Ok(Mcs::Ofdm16Qam),
        "7" | "64qam" | "ofdm-64qam" => Ok(Mcs::Ofdm64Qam),
        other => Err(format!(
            "unknown MCS '{other}' (expected 2..=7 or msk1/msk2/msk4/qpsk/16qam/64qam)"
        )),
    }
}

fn parse_mcs_steps(spec: &str) -> Result<u8, String> {
    let mut mask = 0u8;
    for part in spec.split(',') {
        let trimmed = part.trim();
        if trimmed.is_empty() {
            return Err(format!("empty entry in --mcs-steps '{spec}'"));
        }
        let mcs = parse_mcs_token(trimmed)?;
        mask |= mcs.bit();
    }
    if mask == 0 {
        return Err("--mcs-steps must enable at least one MCS tier".to_string());
    }
    Ok(mask)
}

fn format_mcs_mask(mask: u8) -> String {
    let mut out = String::new();
    for idx in 0..8u8 {
        if (mask & (1u8 << idx)) != 0 {
            if !out.is_empty() {
                out.push(',');
            }
            out.push(char::from(b'0' + idx));
        }
    }
    out
}

fn parse_args() -> Result<CliArgs, String> {
    let args: Vec<String> = env::args().skip(1).collect();
    parse_args_from(&args)
}

#[allow(clippy::too_many_lines)]
fn parse_args_from(args: &[String]) -> Result<CliArgs, String> {
    let mut a = CliArgs {
        port: String::new(),
        baud: 4_000_000,
        dev: "sdr0".to_string(),
        local_cidr: "10.77.0.1/30".to_string(),
        peer_ip: "10.77.0.2".to_string(),
        ipv6_cidr: None,
        mtu: 1_280,
        enable_tune: true,
        enable_bbr: true,
        net_id: 0x1337,
        node_addr: 0x0012,
        peer_addr: 0x0000,
        freq_khz: 2_475_000,
        mcs_mask: Mcs::MASK_PACKET_DEFAULT,
        initial_mcs: Mcs::Msk1mFec.as_u8(),
        ack_mode: 4,
        max_retries: 3,
        up_streak: 4,
        rx_gain: sdr_core::DEFAULT_RX_GAIN_PCT,
        msk_tx_amp: 192,
        ofdm_tx_amp: 340,
        max_airtime_us: 1_600,
        tx_burst_max: 8,
        csa_home_ch: 75,
        initial_epoch: default_epoch(),
        hw_crypto: true,
        key: DEFAULT_BENCH_KEY,
        mode: RunMode::Tun,
        selftest_count: 100,
        selftest_size: 1_280,
        selftest_timeout_s: 20,
    };

    let mut steps_opt: Option<u8> = None;
    let mut min_opt: Option<u8> = None;
    let mut max_opt: Option<u8> = None;
    let mut init_opt: Option<u8> = None;

    let mut i = 0usize;
    while i < args.len() {
        let flag = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {flag}"))
        };
        match flag {
            "--port" => a.port = next(&mut i)?,
            "--baud" => a.baud = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--dev" => a.dev = next(&mut i)?,
            "--local" => a.local_cidr = next(&mut i)?,
            "--peer" => a.peer_ip = next(&mut i)?,
            "--ipv6" => a.ipv6_cidr = Some(next(&mut i)?),
            "--mtu" => a.mtu = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--no-tune" => a.enable_tune = false,
            "--no-bbr" => a.enable_bbr = false,
            "--net-id" => a.net_id = parse_u16_auto(&next(&mut i)?)?,
            "--node-addr" => a.node_addr = parse_u16_auto(&next(&mut i)?)?,
            "--peer-addr" => a.peer_addr = parse_u16_auto(&next(&mut i)?)?,
            "--freq-khz" => a.freq_khz = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--mcs-steps" => steps_opt = Some(parse_mcs_steps(&next(&mut i)?)?),
            "--min-mcs" => min_opt = Some(parse_mcs_token(&next(&mut i)?)?.as_u8()),
            "--max-mcs" => max_opt = Some(parse_mcs_token(&next(&mut i)?)?.as_u8()),
            "--initial-mcs" => init_opt = Some(parse_mcs_token(&next(&mut i)?)?.as_u8()),
            "--ack-mode" => a.ack_mode = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--max-retries" => a.max_retries = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--up-streak" => a.up_streak = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--rx-gain" => a.rx_gain = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--msk-amp" => a.msk_tx_amp = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--ofdm-amp" => a.ofdm_tx_amp = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--max-airtime-us" => {
                a.max_airtime_us = next(&mut i)?.parse().map_err(|e| format!("{e}"))?;
            }
            "--tx-burst-max" => {
                a.tx_burst_max = next(&mut i)?.parse().map_err(|e| format!("{e}"))?;
            }
            "--csa-home-ch" => a.csa_home_ch = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--epoch" => a.initial_epoch = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--no-hw-crypto" => a.hw_crypto = false,
            "--key" => {
                a.key = parse_key_hex(&next(&mut i)?)?;
                a.hw_crypto = true;
            }
            "--selftest" => {
                let m = next(&mut i)?;
                a.mode = match m.as_str() {
                    "tx" => RunMode::SelftestTx,
                    "rx" => RunMode::SelftestRx,
                    _ => return Err(format!("--selftest expects 'tx' or 'rx', got '{m}'")),
                };
            }
            "--count" => a.selftest_count = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--size" => a.selftest_size = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--timeout-s" => {
                a.selftest_timeout_s = next(&mut i)?.parse().map_err(|e| format!("{e}"))?;
            }
            "-h" | "--help" => {
                return Err(
                    "Usage: sdr-tun --port <tty> [--dev sdr0] [--local 10.77.0.1/30] [--peer 10.77.0.2] \
                     [--ipv6 fd77::1/64] [--mtu 1280] [--node-addr 0x0012] [--peer-addr 0x0000] \
                     [--mcs-steps 2,3,5,6,7 | --min-mcs 2 --max-mcs 7] [--initial-mcs 2] \
                     [--ack-mode 4] [--max-airtime-us 1600] [--key <32-hex> | --no-hw-crypto] \
                     [--no-bbr] [--no-tune] [--selftest tx|rx --count 100 --size 1280]"
                        .to_string(),
                );
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }

    if let Some(mask) = steps_opt {
        if min_opt.is_some() || max_opt.is_some() {
            return Err("--mcs-steps cannot be combined with --min-mcs or --max-mcs".to_string());
        }
        a.mcs_mask = mask;
    } else if min_opt.is_some() || max_opt.is_some() {
        let lo = min_opt.unwrap_or(2);
        let hi = max_opt.unwrap_or(7);
        if lo > hi {
            return Err(format!("--min-mcs ({lo}) must be <= --max-mcs ({hi})"));
        }
        a.mcs_mask = Mcs::mask_range(Mcs::from_u8(lo), Mcs::from_u8(hi));
    }

    if (a.mcs_mask & 0b0000_0011) != 0 {
        return Err(
            "link_modem supports MSK/OFDM MCS tiers 2..=7; CSS tiers 0..=1 are not supported"
                .to_string(),
        );
    }

    let min_allowed = Mcs::min_in_mask(a.mcs_mask)
        .ok_or_else(|| "empty MCS mask".to_string())?
        .as_u8();
    if let Some(init) = init_opt {
        if (a.mcs_mask & (1u8 << init)) == 0 {
            return Err(format!(
                "--initial-mcs {init} is not enabled in allowed MCS steps [{}]",
                format_mcs_mask(a.mcs_mask)
            ));
        }
        a.initial_mcs = init;
    } else {
        a.initial_mcs = min_allowed;
    }

    if a.port.is_empty() {
        return Err("missing required --port <serial_device>".to_string());
    }
    Ok(a)
}

fn send_host_msg(serial: &SerialPort, msg: ModemHostMsg<'_>) -> io::Result<()> {
    let mut wire = [0u8; MAX_MODEM_WIRE_FRAME];
    let n = encode_host_msg(msg, &mut wire)
        .map_err(|e| io::Error::other(format!("COBS encode error: {e:?}")))?;
    serial.write_all_blocking(&wire[..n])
}

fn configure_modem(serial: &SerialPort, cfg: ModemConfig) -> io::Result<ModemStatus> {
    let mut dec: CobsStreamDecoder<MAX_MODEM_WIRE_FRAME> = CobsStreamDecoder::new();
    let mut raw = [0u8; MAX_MODEM_RAW_MSG];
    let mut rbuf = [0u8; 512];

    for attempt in 0..8 {
        // Send a leading 0x00 delimiter to resync after boot logs, then Configure.
        serial.write_all_blocking(&[0x00])?;
        send_host_msg(serial, ModemHostMsg::Configure(cfg))?;
        let deadline = Instant::now() + Duration::from_millis(400);
        while Instant::now() < deadline && !stop_requested() {
            let (s_rdy, _) = poll_fds(serial.raw_fd(), None, 20);
            if !s_rdy {
                continue;
            }
            let n = serial.try_read(&mut rbuf)?;
            for &b in &rbuf[..n] {
                if let Ok(Some(rn)) = dec.push_byte(b, &mut raw) {
                    match decode_dev_msg(&raw[..rn]) {
                        Some(ModemDevMsg::ConfigAck(st)) => return Ok(st),
                        Some(ModemDevMsg::Error(ModemErrCode::BadConfig)) => {
                            return Err(io::Error::new(
                                io::ErrorKind::InvalidInput,
                                "link_modem rejected ModemConfig (BadConfig)",
                            ));
                        }
                        _ => {}
                    }
                }
            }
        }
        if attempt == 7 {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "timed out waiting for ConfigAck from link_modem",
            ));
        }
    }
    unreachable!()
}

fn print_telemetry(prefix: &str, t: ModemTelemetry, sent_pkts: u64, recv_pkts: u64) {
    let mcs = Mcs::from_u8(t.current_mcs);
    eprintln!(
        "[{prefix}] mcs={} ch={}({}kHz) snr={}/{}dB rf_mtu={}B cred={} \
         rf_tx={} retx={} fail={} rf_rx={} rtt={:.2}ms shifts={} fb={} csma={} ovr={} qdrop={} harq={} sdrop={} \
         ip_tx={} ip_rx={}",
        mcs.name(),
        t.active_ch,
        t.active_freq_khz,
        t.local_snr_db,
        t.peer_snr_db,
        t.active_max_payload,
        t.tx_credits,
        t.tx_ok,
        t.tx_retries,
        t.tx_fail,
        t.rx_ok,
        f64::from(t.last_rtt_us) / 1_000.0,
        t.mcs_shifts,
        t.anchor_fallbacks,
        t.csma_defers,
        t.rx_overruns,
        t.rx_ring_drops,
        t.harq_combines,
        t.serial_rx_drops,
        sent_pkts,
        recv_pkts,
    );
}

#[allow(clippy::too_many_lines)]
fn run_tun_loop(serial: &SerialPort, args: &CliArgs, init_status: ModemStatus) -> io::Result<()> {
    let tun = TunDevice::open(&args.dev)?;
    let _guard = if args.enable_tune {
        Some(TunGuard::apply(&TuneConfig {
            ifname: tun.name().to_string(),
            local_cidr: args.local_cidr.clone(),
            peer_ip: args.peer_ip.clone(),
            ipv6_cidr: args.ipv6_cidr.clone(),
            mtu: args.mtu,
            enable_bbr: args.enable_bbr,
        })?)
    } else {
        None
    };

    eprintln!(
        "[sdr-tun] UP dev={} local={} peer={} mtu={} hw_aes={} steps=[{}] mcs={} rf_mtu={}B cred={}",
        tun.name(),
        args.local_cidr,
        args.peer_ip,
        args.mtu,
        args.hw_crypto,
        format_mcs_mask(args.mcs_mask),
        Mcs::from_u8(init_status.current_mcs).name(),
        init_status.active_max_payload,
        init_status.tx_credits,
    );

    let mut dec: CobsStreamDecoder<MAX_MODEM_WIRE_FRAME> = CobsStreamDecoder::new();
    let mut raw = [0u8; MAX_MODEM_RAW_MSG];
    let mut serial_buf = [0u8; 2_048];
    let mut tun_buf = [0u8; 2_048];
    let mut reasm_out = [0u8; 2_048];
    let mut reasm = Box::new(SarReassembler::<1_536, 8, 24>::new(2_500));

    let mut credits = CreditTracker::new(init_status.tx_credits);
    let mut active_max_payload = usize::from(init_status.active_max_payload);
    let mut sched = TxScheduler::new();
    let mut fbuf = [0u8; MAX_MODEM_RAW_MSG];
    let mut sent_pkts = 0u64;
    let mut recv_pkts = 0u64;
    let t_start = Instant::now();
    let mut last_log = Instant::now();
    let mut last_tel: Option<ModemTelemetry> = None;

    while !stop_requested() {
        let (s_rdy, t_rdy) = poll_fds(serial.raw_fd(), Some(tun.raw_fd()), 2);

        if s_rdy {
            let n = serial.try_read(&mut serial_buf)?;
            let now_ms = t_start.elapsed().as_millis() as u32;
            for &b in &serial_buf[..n] {
                if let Ok(Some(rn)) = dec.push_byte(b, &mut raw)
                    && let Some(msg) = decode_dev_msg(&raw[..rn])
                {
                    match msg {
                        ModemDevMsg::RxFrame {
                            active_max_payload: mtu_rf,
                            payload,
                            ..
                        } => {
                            if mtu_rf > SAR_HDR_LEN as u16 {
                                active_max_payload = usize::from(mtu_rf);
                            }
                            let delivered = reasm.push_frame(
                                args.peer_addr,
                                payload,
                                now_ms,
                                &mut reasm_out,
                                |dgram| {
                                    let _ = tun.write_packet(dgram);
                                },
                            );
                            recv_pkts += delivered as u64;
                        }
                        ModemDevMsg::Telemetry(tel) => {
                            credits.on_telemetry(tel, "sdr-tun");
                            if tel.active_max_payload > SAR_HDR_LEN as u16 {
                                active_max_payload = usize::from(tel.active_max_payload);
                            }
                            last_tel = Some(tel);
                        }
                        ModemDevMsg::ConfigAck(st) => {
                            active_max_payload = usize::from(st.active_max_payload);
                        }
                        ModemDevMsg::Error(code) => {
                            if matches!(
                                code,
                                sdr_bridge::modem::ModemErrCode::QueueFull
                                    | sdr_bridge::modem::ModemErrCode::PayloadTooLarge
                            ) {
                                credits.on_drop_error();
                            }
                            eprintln!("[sdr-tun] modem error: {code:?}");
                        }
                    }
                }
            }
        }

        if t_rdy {
            loop {
                let n = tun.try_read_packet(&mut tun_buf)?;
                if n == 0 {
                    break;
                }
                if sched.enqueue(&tun_buf[..n]) {
                    sent_pkts += 1;
                }
            }
        }

        // Just-in-time dynamic SAR + L2 multi-packet batching under race-free credit pacing.
        while credits.has_credit() {
            let Some(flen) = sched.next_payload(active_max_payload, &mut fbuf) else {
                break;
            };
            send_host_msg(serial, ModemHostMsg::TxFrame(&fbuf[..flen]))?;
            credits.on_sent();
        }

        if last_log.elapsed() >= Duration::from_secs(2) {
            if let Some(tel) = last_tel {
                print_telemetry(tun.name(), tel, sent_pkts, recv_pkts);
            }
            last_log = Instant::now();
        }
    }

    eprintln!("[sdr-tun] shutting down cleanly (rolling back interface & routes)");
    Ok(())
}

#[allow(clippy::too_many_lines)]
fn run_selftest(serial: &SerialPort, args: &CliArgs, init_status: ModemStatus) -> io::Result<()> {
    let mut dec: CobsStreamDecoder<MAX_MODEM_WIRE_FRAME> = CobsStreamDecoder::new();
    let mut raw = [0u8; MAX_MODEM_RAW_MSG];
    let mut serial_buf = [0u8; 2_048];
    let mut reasm_out = [0u8; 2_048];
    let mut reasm = Box::new(SarReassembler::<1_536, 8, 24>::new(3_000));

    let mut credits = CreditTracker::new(init_status.tx_credits);
    let mut active_max_payload = usize::from(init_status.active_max_payload);
    let mut sched = TxScheduler::new();
    let mut fbuf = [0u8; MAX_MODEM_RAW_MSG];
    let mut sent_dgrams = 0u32;
    let mut recv_dgrams = 0u32;
    let mut recv_bytes = 0u64;
    let mut last_tel: Option<ModemTelemetry> = None;

    let t_start = Instant::now();
    let deadline = t_start + Duration::from_secs(args.selftest_timeout_s);
    let mut last_log = Instant::now();

    eprintln!(
        "[selftest] mode={} count={} size={}B hw_aes={} steps=[{}] init_mcs={} rf_mtu={}B cred={}",
        if args.mode == RunMode::SelftestTx {
            "TX"
        } else {
            "RX"
        },
        args.selftest_count,
        args.selftest_size,
        args.hw_crypto,
        format_mcs_mask(args.mcs_mask),
        Mcs::from_u8(init_status.current_mcs).name(),
        active_max_payload,
        credits.max_credits
    );

    while Instant::now() < deadline && !stop_requested() {
        let (s_rdy, _) = poll_fds(serial.raw_fd(), None, 1);
        if s_rdy {
            let n = serial.try_read(&mut serial_buf)?;
            let now_ms = t_start.elapsed().as_millis() as u32;
            for &b in &serial_buf[..n] {
                if let Ok(Some(rn)) = dec.push_byte(b, &mut raw)
                    && let Some(msg) = decode_dev_msg(&raw[..rn])
                {
                    match msg {
                        ModemDevMsg::RxFrame {
                            active_max_payload: mtu_rf,
                            payload,
                            ..
                        } => {
                            if mtu_rf > SAR_HDR_LEN as u16 {
                                active_max_payload = usize::from(mtu_rf);
                            }
                            let delivered = reasm.push_frame(
                                args.peer_addr,
                                payload,
                                now_ms,
                                &mut reasm_out,
                                |dgram| {
                                    recv_bytes += dgram.len() as u64;
                                },
                            );
                            recv_dgrams += delivered as u32;
                        }
                        ModemDevMsg::Telemetry(tel) => {
                            credits.on_telemetry(tel, "selftest");
                            if tel.active_max_payload > SAR_HDR_LEN as u16 {
                                active_max_payload = usize::from(tel.active_max_payload);
                            }
                            last_tel = Some(tel);
                        }
                        ModemDevMsg::ConfigAck(st) => {
                            active_max_payload = usize::from(st.active_max_payload);
                        }
                        ModemDevMsg::Error(code) => {
                            if matches!(
                                code,
                                sdr_bridge::modem::ModemErrCode::QueueFull
                                    | sdr_bridge::modem::ModemErrCode::PayloadTooLarge
                            ) {
                                credits.on_drop_error();
                            }
                            eprintln!("[selftest] modem error: {code:?}");
                        }
                    }
                }
            }
        }

        while args.mode == RunMode::SelftestTx
            && sent_dgrams < args.selftest_count
            && sched.total_queued() < 4
        {
            let mut dgram = vec![0u8; args.selftest_size.min(1_500)];
            dgram[0..4].copy_from_slice(&sent_dgrams.to_le_bytes());
            for (idx, b) in dgram[4..].iter_mut().enumerate() {
                *b = ((idx as u8).wrapping_mul(37)) ^ (sent_dgrams as u8);
            }
            if sched.enqueue(&dgram) {
                sent_dgrams += 1;
            }
        }

        while credits.has_credit() {
            let Some(flen) = sched.next_payload(active_max_payload, &mut fbuf) else {
                break;
            };
            send_host_msg(serial, ModemHostMsg::TxFrame(&fbuf[..flen]))?;
            credits.on_sent();
        }

        if args.mode == RunMode::SelftestTx
            && sent_dgrams >= args.selftest_count
            && sched.is_empty()
            && credits.is_drained()
        {
            break;
        }
        if args.mode == RunMode::SelftestRx && recv_dgrams >= args.selftest_count {
            break;
        }

        if last_log.elapsed() >= Duration::from_secs(2) {
            if let Some(tel) = last_tel {
                print_telemetry(
                    "selftest",
                    tel,
                    u64::from(sent_dgrams),
                    u64::from(recv_dgrams),
                );
            }
            last_log = Instant::now();
        }
    }

    let _ = send_host_msg(serial, ModemHostMsg::PollTelemetry);
    std::thread::sleep(Duration::from_millis(60));
    if let Ok(n) = serial.try_read(&mut serial_buf) {
        for &b in &serial_buf[..n] {
            if let Ok(Some(rn)) = dec.push_byte(b, &mut raw)
                && let Some(ModemDevMsg::Telemetry(tel)) = decode_dev_msg(&raw[..rn])
            {
                last_tel = Some(tel);
            }
        }
    }

    let elapsed_s = t_start.elapsed().as_secs_f64().max(0.001);
    #[allow(clippy::cast_precision_loss)]
    let kbps = (recv_bytes as f64 * 8.0) / (elapsed_s * 1_000.0);
    if let Some(tel) = last_tel {
        print_telemetry(
            "selftest-final",
            tel,
            u64::from(sent_dgrams),
            u64::from(recv_dgrams),
        );
    }
    println!(
        "SELFTEST_SUMMARY mode={} sent={} recv={} bytes={} elapsed_s={:.2} rx_kbps={:.1}",
        if args.mode == RunMode::SelftestTx {
            "tx"
        } else {
            "rx"
        },
        sent_dgrams,
        recv_dgrams,
        recv_bytes,
        elapsed_s,
        kbps
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    install_signal_handlers();
    let args = match parse_args() {
        Ok(a) => a,
        Err(msg) => {
            eprintln!("{msg}");
            std::process::exit(2);
        }
    };

    let serial = SerialPort::open(&args.port, args.baud)?;
    let cfg = ModemConfig {
        net_id: args.net_id,
        node_addr: args.node_addr,
        peer_addr: args.peer_addr,
        freq_khz: args.freq_khz,
        mcs_mask: args.mcs_mask,
        initial_mcs: args.initial_mcs,
        ack_mode: args.ack_mode,
        max_retries: args.max_retries,
        up_streak: args.up_streak,
        rx_gain: args.rx_gain,
        msk_tx_amp: args.msk_tx_amp,
        ofdm_tx_amp: args.ofdm_tx_amp,
        max_airtime_us: args.max_airtime_us,
        tx_burst_max: args.tx_burst_max,
        csa_home_ch: args.csa_home_ch,
        initial_epoch: args.initial_epoch,
        key_present: u8::from(args.hw_crypto),
        key: args.key,
    };

    let status = configure_modem(&serial, cfg)?;
    match args.mode {
        RunMode::Tun => run_tun_loop(&serial, &args, status)?,
        RunMode::SelftestTx | RunMode::SelftestRx => run_selftest(&serial, &args, status)?,
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy_tel(
        tx_ok: u32,
        tx_fail: u32,
        tx_credits: u8,
        host_tx_accepted: u32,
    ) -> ModemTelemetry {
        ModemTelemetry {
            current_mcs: Mcs::Ofdm64Qam.as_u8(),
            active_ch: 75,
            local_snr_db: 22,
            peer_snr_db: 22,
            tx_credits,
            active_max_payload: 654,
            active_freq_khz: 2_475_000,
            tx_ok,
            tx_retries: 0,
            tx_fail,
            rx_ok: 0,
            last_rtt_us: 10_000,
            mcs_shifts: 0,
            anchor_fallbacks: 0,
            csma_defers: 0,
            rx_overruns: 0,
            rx_ring_drops: 0,
            harq_combines: 0,
            host_tx_accepted,
            serial_rx_drops: 1,
        }
    }

    #[test]
    fn tx_scheduler_handles_mid_datagram_mtu_shrink() {
        let mut sched = TxScheduler::new();
        let orig: Vec<u8> = (0..1_280).map(|i| ((i * 31) ^ (i >> 3)) as u8).collect();
        assert!(sched.enqueue(&orig));

        let mut reasm = SarReassembler::<1_536, 8, 24>::new(2_500);
        let mut fbuf = [0u8; MAX_MODEM_RAW_MSG];
        let mut out = [0u8; 2_048];
        let mut delivered: Vec<Vec<u8>> = Vec::new();

        // Emit first fragment at OFDM-64QAM MTU (654 B), then shrink mid-datagram to MSK-2M (163 B).
        let n0 = sched.next_payload(654, &mut fbuf).expect("frag 0");
        assert_eq!(n0, 654);
        reasm.push_frame(0x0012, &fbuf[..n0], 10, &mut out, |d| {
            delivered.push(d.to_vec());
        });
        assert_eq!(delivered.len(), 0);

        while let Some(n) = sched.next_payload(163, &mut fbuf) {
            assert!(n <= 163);
            reasm.push_frame(0x0012, &fbuf[..n], 20, &mut out, |d| {
                delivered.push(d.to_vec());
            });
        }
        assert!(sched.is_empty());
        assert_eq!(delivered.len(), 1);
        assert_eq!(delivered[0], orig);
    }

    #[test]
    fn tx_scheduler_prioritizes_small_packets_and_batches_them() {
        let mut sched = TxScheduler::new();
        let bulk = vec![0xABu8; 1_280];
        let ack1 = vec![0x11u8; 52];
        let ack2 = vec![0x22u8; 64];
        assert!(sched.enqueue(&bulk));
        assert!(sched.enqueue(&ack1));
        assert!(sched.enqueue(&ack2));

        let mut reasm = SarReassembler::<1_536, 8, 24>::new(2_500);
        let mut fbuf = [0u8; MAX_MODEM_RAW_MSG];
        let mut out = [0u8; 2_048];
        let mut delivered: Vec<Vec<u8>> = Vec::new();

        // First emitted RF payload must batch both small priority packets ahead of the bulk datagram.
        let n0 = sched.next_payload(654, &mut fbuf).expect("batched acks");
        assert!(n0 < 200);
        let cnt0 = reasm.push_frame(0x0012, &fbuf[..n0], 10, &mut out, |d| {
            delivered.push(d.to_vec());
        });
        assert_eq!(cnt0, 2);
        assert_eq!(delivered[0], ack1);
        assert_eq!(delivered[1], ack2);

        // Remaining RF payloads deliver the bulk datagram cleanly.
        while let Some(n) = sched.next_payload(654, &mut fbuf) {
            reasm.push_frame(0x0012, &fbuf[..n], 20, &mut out, |d| {
                delivered.push(d.to_vec());
            });
        }
        assert_eq!(delivered.len(), 3);
        assert_eq!(delivered[2], bulk);
    }

    #[test]
    fn credit_tracker_resyncs_after_two_idle_telemetries_without_overgrant() {
        let mut ct = CreditTracker::new(4);
        for _ in 0..4 {
            assert!(ct.has_credit());
            ct.on_sent();
        }
        assert!(!ct.has_credit());

        // Suppose 1 of the 4 serial frames was lost: modem accepted 3 and retired 3.
        // While modem is not idle (tx_credits < 4), resync must NOT trigger.
        ct.on_telemetry(dummy_tel(2, 0, 3, 3), "test");
        assert_eq!(ct.host_frags_sent, 4);
        assert_eq!(ct.modem_frags_done, 2);

        // First idle telemetry tick: must wait for a second consecutive idle tick to avoid racing
        // frames still in flight over serial.
        ct.on_telemetry(dummy_tel(3, 0, 4, 3), "test");
        assert_eq!(ct.host_frags_sent, 4);
        assert!(!ct.is_drained());

        // Second consecutive idle tick: resyncs cleanly to modem's accepted=3, done=3.
        ct.on_telemetry(dummy_tel(3, 0, 4, 3), "test");
        assert_eq!(ct.host_frags_sent, 3);
        assert_eq!(ct.modem_frags_done, 3);
        assert!(ct.is_drained());

        // Must allow exactly max_credits (4) new frames — never over-granting.
        for _ in 0..4 {
            assert!(ct.has_credit());
            ct.on_sent();
        }
        assert!(!ct.has_credit());
    }

    #[test]
    fn tx_scheduler_coalesces_advancing_pure_tcp_acks_without_dropping_dupacks_or_sack() {
        fn make_ipv4_tcp_ack(ack_seq: u32, flags: u8, opts: &[u8]) -> Vec<u8> {
            let tcp_len = 20 + opts.len();
            let total = (20 + tcp_len) as u16;
            let mut p = vec![0u8; usize::from(total)];
            p[0] = 0x45;
            p[2..4].copy_from_slice(&total.to_be_bytes());
            p[9] = 6;
            p[12..16].copy_from_slice(&[10, 77, 0, 2]);
            p[16..20].copy_from_slice(&[10, 77, 0, 1]);
            p[20..22].copy_from_slice(&5201u16.to_be_bytes());
            p[22..24].copy_from_slice(&44321u16.to_be_bytes());
            p[28..32].copy_from_slice(&ack_seq.to_be_bytes());
            p[32] = ((tcp_len / 4) as u8) << 4;
            p[33] = flags;
            p[34..36].copy_from_slice(&4096u16.to_be_bytes());
            p[40..40 + opts.len()].copy_from_slice(opts);
            p
        }

        let ts_opts = [1, 1, 8, 10, 0, 0, 0, 1, 0, 0, 0, 2];
        let sack_opts = [1, 1, 5, 10, 0, 0, 0, 1, 0, 0, 0, 2];
        let mut sched = TxScheduler::new();

        // Advancing pure TCP ACK (with Timestamps) replaces the older queued pure ACK in place.
        let ack1 = make_ipv4_tcp_ack(1000, 0x10, &ts_opts);
        let ack2 = make_ipv4_tcp_ack(2200, 0x10, &ts_opts);
        assert!(sched.enqueue(&ack1));
        assert!(sched.enqueue(&ack2));
        assert_eq!(sched.hi_queue.len(), 1);
        assert_eq!(sched.hi_queue[0], ack2);

        // Duplicate ACK (same ack_seq) MUST NOT be coalesced (preserves fast retransmit).
        assert!(sched.enqueue(&ack2));
        assert_eq!(sched.hi_queue.len(), 2);

        // SACK-option ACK and FIN-ACK MUST NOT be coalesced, and a later pure ACK MUST NOT
        // jump ahead of an intervening SACK/FIN-ACK for the same flow (RFC 7323 PAWS order).
        let sack_ack = make_ipv4_tcp_ack(3400, 0x10, &sack_opts);
        let fin_ack = make_ipv4_tcp_ack(4600, 0x11, &ts_opts);
        let ack3 = make_ipv4_tcp_ack(5800, 0x10, &ts_opts);
        assert!(sched.enqueue(&sack_ack));
        assert!(sched.enqueue(&fin_ack));
        assert!(sched.enqueue(&ack3));
        assert_eq!(sched.hi_queue.len(), 5);
        assert_eq!(sched.hi_queue[4], ack3);

        // Fragmented IPv4 TCP packet must be ignored by pure-ACK parser.
        let mut frag_ack = make_ipv4_tcp_ack(7000, 0x10, &ts_opts);
        frag_ack[6] = 0x20; // MF flag set
        assert!(parse_pure_tcp_ack(&frag_ack).is_none());
    }

    #[test]
    fn cli_mcs_steps_and_range_validation() {
        let s = |vals: &[&str]| vals.iter().map(|v| (*v).to_string()).collect::<Vec<_>>();

        // Default mask skips uncoded MSK-4M: 2,3,5,6,7.
        let def = parse_args_from(&s(&["--port", "/dev/ttyACM0"])).expect("default");
        assert_eq!(def.mcs_mask, Mcs::MASK_PACKET_DEFAULT);
        assert_eq!(def.initial_mcs, 2);
        assert_eq!(format_mcs_mask(def.mcs_mask), "2,3,5,6,7");

        // Explicit low-latency MSK ladder (2,3,4).
        let msk = parse_args_from(&s(&["--port", "/dev/ttyACM0", "--mcs-steps", "2,3,4"]))
            .expect("msk steps");
        assert_eq!(msk.mcs_mask, Mcs::MASK_LOW_LATENCY_MSK);
        assert_eq!(msk.initial_mcs, 2);

        // Named tokens + auto initial_mcs = lowest enabled bit.
        let named = parse_args_from(&s(&[
            "--port",
            "/dev/ttyACM0",
            "--mcs-steps",
            "msk2,qpsk,64qam",
        ]))
        .expect("named steps");
        assert_eq!(
            named.mcs_mask,
            Mcs::Msk2m.bit() | Mcs::OfdmQpsk.bit() | Mcs::Ofdm64Qam.bit()
        );
        assert_eq!(named.initial_mcs, 3);

        // Single-tier --mcs-steps auto-sets initial_mcs to that tier.
        let fixed =
            parse_args_from(&s(&["--port", "/dev/ttyACM0", "--mcs-steps", "7"])).expect("fixed");
        assert_eq!(fixed.mcs_mask, Mcs::Ofdm64Qam.bit());
        assert_eq!(fixed.initial_mcs, 7);

        // --min-mcs / --max-mcs range shorthand works and auto-sets initial_mcs.
        let range = parse_args_from(&s(&[
            "--port",
            "/dev/ttyACM0",
            "--min-mcs",
            "4",
            "--max-mcs",
            "4",
        ]))
        .expect("range");
        assert_eq!(range.mcs_mask, Mcs::Msk4m.bit());
        assert_eq!(range.initial_mcs, 4);

        // Reject conflicting flags, CSS tiers, disallowed initial_mcs, and empty items.
        assert!(
            parse_args_from(&s(&[
                "--port",
                "/dev/ttyACM0",
                "--mcs-steps",
                "2,3,4",
                "--max-mcs",
                "7"
            ]))
            .is_err()
        );
        assert!(parse_args_from(&s(&["--port", "/dev/ttyACM0", "--mcs-steps", "0,2,3"])).is_err());
        assert!(
            parse_args_from(&s(&[
                "--port",
                "/dev/ttyACM0",
                "--mcs-steps",
                "2,3,5,6,7",
                "--initial-mcs",
                "4"
            ]))
            .is_err()
        );
        assert!(parse_args_from(&s(&["--port", "/dev/ttyACM0", "--mcs-steps", "2,,7"])).is_err());
    }
}
