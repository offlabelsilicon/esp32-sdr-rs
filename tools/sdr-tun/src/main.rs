//! `sdr-tun` — Native Layer-3 TUN daemon and raw radio benchmark client for
//! `esp32-sdr-rs` `link_modem` (`ESP32-S3` dual-core adaptive packet radio).
//!
//! Bridges standard OS IPv4/IPv6 networking (`tun0` on Linux, `utunN` on macOS) over
//! `sdr-bridge`'s credit-based COBS+CRC16 stream using `sdr-core`'s dynamic-MTU
//! [`SarFragmenter`] / [`SarReassembler`] so normal `1280..=1500 B` IP packets flow
//! seamlessly even as `sdr-link` shifts MCS tiers mid-stream.

mod os;
mod tune;

use std::collections::VecDeque;
use std::env;
use std::io;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use sdr_bridge::CobsStreamDecoder;
use sdr_bridge::modem::{
    MAX_MODEM_RAW_MSG, MAX_MODEM_WIRE_FRAME, ModemConfig, ModemDevMsg, ModemHostMsg, ModemStatus,
    ModemTelemetry, decode_dev_msg, encode_host_msg,
};
use sdr_core::sar::{SAR_HDR_LEN, SarFragmenter, SarReassembler};
use sdr_link::Mcs;

use crate::os::{SerialPort, TunDevice, install_signal_handlers, poll_fds, stop_requested};
use crate::tune::{TunGuard, TuneConfig};

/// Default pre-shared AES-128-CCM key (matches bench examples unless overridden via `--key`).
const DEFAULT_BENCH_KEY: [u8; 16] = [
    0x42, 0x13, 0x37, 0xA5, 0x5A, 0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD,
];

/// Host-side TX fragment queue cap (keeps queueing bounded so `fq_codel`/BBR stay crisp).
const HOST_TX_QUEUE_CAP: usize = 64;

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
    min_mcs: u8,
    max_mcs: u8,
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

#[allow(clippy::too_many_lines)]
fn parse_args() -> Result<CliArgs, String> {
    let mut a = CliArgs {
        port: String::new(),
        baud: 921_600,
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
        min_mcs: 2,
        max_mcs: 7,
        initial_mcs: 2,
        ack_mode: 4,
        max_retries: 3,
        up_streak: 4,
        rx_gain: sdr_core::DEFAULT_RX_GAIN_PCT,
        msk_tx_amp: 192,
        ofdm_tx_amp: 340,
        max_airtime_us: 1_600,
        tx_burst_max: 4,
        csa_home_ch: 75,
        initial_epoch: default_epoch(),
        hw_crypto: true,
        key: DEFAULT_BENCH_KEY,
        mode: RunMode::Tun,
        selftest_count: 100,
        selftest_size: 1_280,
        selftest_timeout_s: 20,
    };

    let args: Vec<String> = env::args().skip(1).collect();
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
            "--min-mcs" => a.min_mcs = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--max-mcs" => a.max_mcs = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
            "--initial-mcs" => a.initial_mcs = next(&mut i)?.parse().map_err(|e| format!("{e}"))?,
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
                     [--min-mcs 2] [--max-mcs 7] [--initial-mcs 2] [--ack-mode 4] \
                     [--max-airtime-us 1600] [--key <32-hex> | --no-hw-crypto] [--no-bbr] [--no-tune] \
                     [--selftest tx|rx --count 100 --size 1280]"
                        .to_string(),
                );
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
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
                if let Ok(Some(rn)) = dec.push_byte(b, &mut raw)
                    && let Some(ModemDevMsg::ConfigAck(st)) = decode_dev_msg(&raw[..rn])
                {
                    return Ok(st);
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
         rf_tx={} retx={} fail={} rf_rx={} rtt={:.2}ms shifts={} fb={} csma={} ovr={} harq={} \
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
        t.harq_combines,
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
        "[sdr-tun] UP dev={} local={} peer={} mtu={} hw_aes={} mcs={} rf_mtu={}B cred={}",
        tun.name(),
        args.local_cidr,
        args.peer_ip,
        args.mtu,
        args.hw_crypto,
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

    let max_credits = u32::from(init_status.tx_credits.max(1));
    let mut host_frags_sent = 0u32;
    let mut modem_frags_done = 0u32;
    let mut host_dropped_errs = 0u32;
    let mut active_max_payload = usize::from(init_status.active_max_payload);
    let mut tx_queue: VecDeque<Vec<u8>> = VecDeque::with_capacity(HOST_TX_QUEUE_CAP);
    let mut next_msg_id = 1u16;
    let mut sent_pkts = 0u64;
    let mut recv_pkts = 0u64;
    let t_start = Instant::now();
    let mut last_log = Instant::now();
    let mut last_tel: Option<ModemTelemetry> = None;

    while !stop_requested() {
        let (s_rdy, t_rdy) = poll_fds(serial.raw_fd(), Some(tun.raw_fd()), 5);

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
                            if let Some(dlen) =
                                reasm.push_fragment(args.peer_addr, payload, now_ms, &mut reasm_out)
                            {
                                let _ = tun.write_packet(&reasm_out[..dlen]);
                                recv_pkts += 1;
                            }
                        }
                        ModemDevMsg::Telemetry(tel) => {
                            modem_frags_done = tel
                                .tx_ok
                                .wrapping_add(tel.tx_fail)
                                .wrapping_add(host_dropped_errs);
                            if tel.active_max_payload > SAR_HDR_LEN as u16 {
                                active_max_payload = usize::from(tel.active_max_payload);
                            }
                            last_tel = Some(tel);
                        }
                        ModemDevMsg::ConfigAck(st) => {
                            active_max_payload = usize::from(st.active_max_payload);
                        }
                        ModemDevMsg::Error(code) => {
                            // Keep monotonic accounting synchronized if modem dropped a frame.
                            if matches!(
                                code,
                                sdr_bridge::modem::ModemErrCode::QueueFull
                                    | sdr_bridge::modem::ModemErrCode::PayloadTooLarge
                            ) {
                                host_dropped_errs = host_dropped_errs.wrapping_add(1);
                                modem_frags_done = modem_frags_done.wrapping_add(1);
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
                if tx_queue.len() >= HOST_TX_QUEUE_CAP {
                    // Drop tail cleanly so kernel TCP/fq_codel sees congestion instead of bufferbloat.
                    continue;
                }
                let msg_id = next_msg_id;
                next_msg_id = next_msg_id.wrapping_add(1);
                if active_max_payload > SAR_HDR_LEN
                    && let Some(mut frag) = SarFragmenter::new(msg_id, &tun_buf[..n])
                {
                    let mut fbuf = [0u8; MAX_MODEM_RAW_MSG];
                    while let Some(flen) = frag.next_fragment(active_max_payload, &mut fbuf) {
                        tx_queue.push_back(fbuf[..flen].to_vec());
                    }
                    sent_pkts += 1;
                }
            }
        }

        // Race-free monotonic credit pacing: `in_flight` never exceeds `max_credits`.
        while host_frags_sent.wrapping_sub(modem_frags_done) < max_credits {
            let Some(frag) = tx_queue.pop_front() else {
                break;
            };
            if frag.len() <= active_max_payload {
                send_host_msg(serial, ModemHostMsg::TxFrame(&frag))?;
                host_frags_sent = host_frags_sent.wrapping_add(1);
            }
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

    let max_credits = u32::from(init_status.tx_credits.max(1));
    let mut host_frags_sent = 0u32;
    let mut modem_frags_done = 0u32;
    let mut host_dropped_errs = 0u32;
    let mut active_max_payload = usize::from(init_status.active_max_payload);
    let mut tx_queue: VecDeque<Vec<u8>> = VecDeque::new();
    let mut sent_dgrams = 0u32;
    let mut recv_dgrams = 0u32;
    let mut recv_bytes = 0u64;
    let mut last_tel: Option<ModemTelemetry> = None;

    let t_start = Instant::now();
    let deadline = t_start + Duration::from_secs(args.selftest_timeout_s);
    let mut last_log = Instant::now();

    eprintln!(
        "[selftest] mode={} count={} size={}B hw_aes={} init_mcs={} rf_mtu={}B cred={}",
        if args.mode == RunMode::SelftestTx {
            "TX"
        } else {
            "RX"
        },
        args.selftest_count,
        args.selftest_size,
        args.hw_crypto,
        Mcs::from_u8(init_status.current_mcs).name(),
        active_max_payload,
        max_credits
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
                            if let Some(dlen) =
                                reasm.push_fragment(args.peer_addr, payload, now_ms, &mut reasm_out)
                            {
                                recv_dgrams += 1;
                                recv_bytes += dlen as u64;
                            }
                        }
                        ModemDevMsg::Telemetry(tel) => {
                            modem_frags_done = tel
                                .tx_ok
                                .wrapping_add(tel.tx_fail)
                                .wrapping_add(host_dropped_errs);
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
                                host_dropped_errs = host_dropped_errs.wrapping_add(1);
                                modem_frags_done = modem_frags_done.wrapping_add(1);
                            }
                            eprintln!("[selftest] modem error: {code:?}");
                        }
                    }
                }
            }
        }

        while args.mode == RunMode::SelftestTx
            && sent_dgrams < args.selftest_count
            && tx_queue.len() < (max_credits as usize)
        {
            let mut dgram = vec![0u8; args.selftest_size.min(1_500)];
            dgram[0..4].copy_from_slice(&sent_dgrams.to_le_bytes());
            for (idx, b) in dgram[4..].iter_mut().enumerate() {
                *b = ((idx as u8).wrapping_mul(37)) ^ (sent_dgrams as u8);
            }
            if active_max_payload > SAR_HDR_LEN
                && let Some(mut frag) = SarFragmenter::new((sent_dgrams & 0xFFFF) as u16, &dgram)
            {
                let mut fbuf = [0u8; MAX_MODEM_RAW_MSG];
                while let Some(flen) = frag.next_fragment(active_max_payload, &mut fbuf) {
                    tx_queue.push_back(fbuf[..flen].to_vec());
                }
            }
            sent_dgrams += 1;
        }

        while host_frags_sent.wrapping_sub(modem_frags_done) < max_credits {
            let Some(frag) = tx_queue.pop_front() else {
                break;
            };
            if frag.len() <= active_max_payload {
                send_host_msg(serial, ModemHostMsg::TxFrame(&frag))?;
                host_frags_sent = host_frags_sent.wrapping_add(1);
            }
        }

        if args.mode == RunMode::SelftestTx
            && sent_dgrams >= args.selftest_count
            && tx_queue.is_empty()
            && host_frags_sent == modem_frags_done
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
        min_mcs: args.min_mcs,
        max_mcs: args.max_mcs,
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
