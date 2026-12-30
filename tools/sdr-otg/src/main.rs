//! Host bridge for ESP32-S3 `otg_sdr`:
//! - `rtl-tcp`: standards-compliant `rtl_tcp` server (SDR++, GQRX, GNU Radio, `SoapyRTLSDR`)
//!   streaming `400 kS/s` `cu8` IQ over native USB-OTG (`1.842..2.790 GHz`).
//! - `rtsa`: live `80 MHz` (`2401..2481 MHz`) spectrum waterfall viewer (`330..1,080 FPS`).
//! - `burst`: one-shot `80 MS/s` (`16,383` IQ, `±35 MHz` usable BW) wideband capture with `SigMF` metadata.

#![deny(unsafe_code)]
#![allow(clippy::cast_precision_loss)]

mod os;
mod proto;

use std::env;
use std::fs;
use std::io::{self, Read as _, Write as _};
use std::net::{TcpListener, TcpStream};
use std::os::fd::AsRawFd as _;
use std::path::Path;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use os::{SerialPort, install_signal_handlers, poll_fd, poll_two, stop_requested};
use proto::{
    BURST_TOTAL_BYTES, BurstHeader, RtlTcpCmd, RtsaParser, WifiMonParser, clamp_freq_khz,
    cs8_to_cu8_inplace, decim_for_sample_rate, encode_pcapng_epb, encode_pcapng_header,
    encode_radiotap_packet, encode_rtl0_header, format_sigmf_meta, gain_tenths_db_to_pct,
};

fn usage() {
    eprintln!(
        "\
sdr-otg — ESP32-S3 native USB-OTG SDR host bridge

USAGE:
  sdr-otg rtl-tcp --port <TTY> [--listen 127.0.0.1:1234] [--freq 2422000000]
                  [--rate 400000] [--gain 30] [--filter 63] [--allow-overdrive] [--once]
  sdr-otg rtsa      --port <TTY> [--avg 8] [--gain 30] [--seconds 0] [--ansi]
  sdr-otg burst     --port <TTY> [--freq 2422000000] [--gain 30] [--out capture.cs8]
  sdr-otg wifi-pcap --port <TTY> --out <capture.pcapng|-> [--channel 3] [--hop-ms 0]
                    [--seconds 0] [--inject-hex <HEX>] [--inject-rate 0]
"
    );
}

fn next_arg(args: &[String], i: &mut usize, flag: &str) -> Result<String, String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn run_rtl_tcp(args: &[String]) -> Result<(), String> {
    let mut port_path = String::new();
    let mut listen = "127.0.0.1:1234".to_string();
    let mut freq_hz = 2_422_000_000u32;
    let mut rate_hz = 400_000u32;
    let mut gain_pct = 30u32;
    let mut filter_code = 63u32;
    let mut allow_overdrive = false;
    let mut once = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" => port_path = next_arg(args, &mut i, "--port")?,
            "--listen" => listen = next_arg(args, &mut i, "--listen")?,
            "--freq" => {
                freq_hz = next_arg(args, &mut i, "--freq")?
                    .parse()
                    .map_err(|_| "invalid --freq".to_string())?;
            }
            "--rate" => {
                rate_hz = next_arg(args, &mut i, "--rate")?
                    .parse()
                    .map_err(|_| "invalid --rate".to_string())?;
            }
            "--gain" => {
                gain_pct = next_arg(args, &mut i, "--gain")?
                    .parse::<u32>()
                    .map_err(|_| "invalid --gain".to_string())?;
            }
            "--filter" => {
                filter_code = next_arg(args, &mut i, "--filter")?
                    .parse::<u32>()
                    .map_err(|_| "invalid --filter".to_string())?
                    .min(63);
            }
            "--allow-overdrive" => allow_overdrive = true,
            "--once" => once = true,
            other => return Err(format!("unknown flag `{other}`")),
        }
        i += 1;
    }
    if port_path.is_empty() {
        return Err("--port is required".to_string());
    }

    let serial = SerialPort::open(&port_path).map_err(|e| format!("open {port_path}: {e}"))?;
    let listener = TcpListener::bind(&listen).map_err(|e| format!("bind {listen}: {e}"))?;
    listener
        .set_nonblocking(true)
        .map_err(|e| format!("set_nonblocking: {e}"))?;

    let (init_decim, actual_rate) = decim_for_sample_rate(rate_hz, allow_overdrive);
    eprintln!(
        "[sdr-otg] rtl_tcp listening on {listen} -> {port_path} (init freq={} kHz rate={actual_rate} S/s D={init_decim} gain={gain_pct} filt={filter_code})",
        clamp_freq_khz(freq_hz)
    );

    while !stop_requested() {
        match listener.accept() {
            Ok((stream, peer)) => {
                eprintln!("[sdr-otg] client connected: {peer}");
                if let Err(e) = serve_rtl_tcp_client(
                    &serial,
                    stream,
                    freq_hz,
                    rate_hz,
                    gain_pct,
                    filter_code,
                    allow_overdrive,
                ) {
                    eprintln!("[sdr-otg] client ended: {e}");
                }
                let _ = serial.send_cmd("S");
                serial.drain_for_ms(50);
                if once {
                    break;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                std::thread::sleep(Duration::from_millis(25));
            }
            Err(e) => return Err(format!("accept: {e}")),
        }
    }
    let _ = serial.send_cmd("S");
    Ok(())
}

fn serve_rtl_tcp_client(
    serial: &SerialPort,
    mut stream: TcpStream,
    init_freq_hz: u32,
    init_rate_hz: u32,
    init_gain_pct: u32,
    filter_code: u32,
    allow_overdrive: bool,
) -> io::Result<()> {
    stream.set_nodelay(true)?;
    stream.set_nonblocking(false)?;
    stream.write_all(&encode_rtl0_header())?;
    stream.set_nonblocking(true)?;

    let mut cur_gain_pct = init_gain_pct;
    let (decim, _) = decim_for_sample_rate(init_rate_hz, allow_overdrive);
    serial.send_cmd("S")?;
    serial.drain_for_ms(30);
    serial.send_cmd(&format!("F {}", clamp_freq_khz(init_freq_hz)))?;
    serial.send_cmd(&format!("G {cur_gain_pct}"))?;
    serial.send_cmd(&format!("R {filter_code}"))?;
    serial.send_cmd(&format!("I {decim}"))?;

    let mut iq_buf = [0u8; 16_384];
    let mut cmd_buf = [0u8; 5];
    let mut cmd_pos = 0usize;
    let mut total_bytes = 0u64;
    let t0 = Instant::now();

    while !stop_requested() {
        let (ser_ready, tcp_ready, ser_err, tcp_err) =
            poll_two(serial.raw_fd(), stream.as_raw_fd(), 50)?;
        if ser_err {
            return Err(io::Error::new(
                io::ErrorKind::BrokenPipe,
                "serial device disconnected",
            ));
        }

        if tcp_ready || tcp_err {
            loop {
                match stream.read(&mut cmd_buf[cmd_pos..]) {
                    Ok(0) => {
                        let dt = t0.elapsed().as_secs_f64().max(1e-6);
                        eprintln!(
                            "[sdr-otg] client closed after {total_bytes} B ({:.1} KB/s)",
                            total_bytes as f64 / dt / 1000.0
                        );
                        return Ok(());
                    }
                    Ok(n) => {
                        cmd_pos += n;
                        if cmd_pos == 5 {
                            cmd_pos = 0;
                            apply_rtl_cmd(
                                serial,
                                RtlTcpCmd::parse(cmd_buf),
                                &mut cur_gain_pct,
                                allow_overdrive,
                            )?;
                        }
                    }
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                    Err(e) => return Err(e),
                }
            }
        }

        if ser_ready {
            let n = serial.try_read(&mut iq_buf)?;
            if n > 0 {
                cs8_to_cu8_inplace(&mut iq_buf[..n]);
                let mut off = 0;
                while off < n {
                    match stream.write(&iq_buf[off..n]) {
                        Ok(0) => return Ok(()),
                        Ok(w) => off += w,
                        Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                            let _ = poll_fd(stream.as_raw_fd(), libc::POLLOUT, 50)?;
                        }
                        Err(e) => return Err(e),
                    }
                }
                total_bytes += n as u64;
            }
        }
    }
    Ok(())
}

fn apply_rtl_cmd(
    serial: &SerialPort,
    cmd: RtlTcpCmd,
    cur_gain_pct: &mut u32,
    allow_overdrive: bool,
) -> io::Result<()> {
    match cmd {
        RtlTcpCmd::SetFreq(hz) => {
            let khz = clamp_freq_khz(hz);
            eprintln!("[sdr-otg] rtl_tcp SET_FREQ {hz} Hz -> F {khz}");
            serial.send_cmd(&format!("F {khz}"))?;
        }
        RtlTcpCmd::SetSampleRate(hz) => {
            let (decim, actual) = decim_for_sample_rate(hz, allow_overdrive);
            eprintln!("[sdr-otg] rtl_tcp SET_SAMPLE_RATE {hz} Hz -> I {decim} ({actual} S/s)");
            serial.send_cmd(&format!("I {decim}"))?;
        }
        RtlTcpCmd::SetGainMode(mode) => {
            if mode == 0 {
                eprintln!("[sdr-otg] rtl_tcp SET_GAIN_MODE auto -> G 255");
                serial.send_cmd("G 255")?;
            } else {
                eprintln!("[sdr-otg] rtl_tcp SET_GAIN_MODE manual -> G {cur_gain_pct}");
                serial.send_cmd(&format!("G {cur_gain_pct}"))?;
            }
        }
        RtlTcpCmd::SetGain(tenths_db) => {
            *cur_gain_pct = gain_tenths_db_to_pct(tenths_db);
            eprintln!(
                "[sdr-otg] rtl_tcp SET_GAIN {:.1} dB -> G {cur_gain_pct}",
                f64::from(tenths_db) * 0.1
            );
            serial.send_cmd(&format!("G {cur_gain_pct}"))?;
        }
        RtlTcpCmd::SetAgcMode(on) => {
            let g = if on != 0 { 255 } else { *cur_gain_pct };
            eprintln!("[sdr-otg] rtl_tcp SET_AGC_MODE {on} -> G {g}");
            serial.send_cmd(&format!("G {g}"))?;
        }
        RtlTcpCmd::Other { .. } => {}
    }
    Ok(())
}

#[allow(clippy::too_many_lines)]
fn run_rtsa(args: &[String]) -> Result<(), String> {
    let mut port_path = String::new();
    let mut avg = 8u16;
    let mut gain = 30u32;
    let mut seconds = 0.0f64;
    let mut ansi = false;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" => port_path = next_arg(args, &mut i, "--port")?,
            "--avg" => {
                avg = next_arg(args, &mut i, "--avg")?
                    .parse::<u16>()
                    .map_err(|_| "invalid --avg".to_string())?
                    .clamp(1, 256);
            }
            "--gain" => {
                gain = next_arg(args, &mut i, "--gain")?
                    .parse()
                    .map_err(|_| "invalid --gain".to_string())?;
            }
            "--seconds" => {
                seconds = next_arg(args, &mut i, "--seconds")?
                    .parse()
                    .map_err(|_| "invalid --seconds".to_string())?;
            }
            "--ansi" => ansi = true,
            other => return Err(format!("unknown flag `{other}`")),
        }
        i += 1;
    }
    if port_path.is_empty() {
        return Err("--port is required".to_string());
    }

    let serial = SerialPort::open(&port_path).map_err(|e| format!("open {port_path}: {e}"))?;
    serial.send_cmd("S").map_err(|e| e.to_string())?;
    serial.drain_for_ms(50);
    serial
        .send_cmd(&format!("G {gain}"))
        .map_err(|e| e.to_string())?;
    serial
        .send_cmd(&format!("W {avg}"))
        .map_err(|e| e.to_string())?;

    let mut parser = RtsaParser::default();
    let mut scratch = [0u8; 16_384];
    let mut frames = 0u64;
    let mut prev_seq: Option<u16> = None;
    let mut lost = 0u64;
    let mut max_bins = [0u8; 256];
    let mut min_bins = [255u8; 256];
    let mut last_drops = 0u16;
    let t0 = Instant::now();
    let mut last_draw = Instant::now();

    while !stop_requested() {
        if seconds > 0.0 && t0.elapsed().as_secs_f64() >= seconds {
            break;
        }
        if poll_fd(serial.raw_fd(), libc::POLLIN, 50).map_err(|e| e.to_string())? {
            let n = serial.try_read(&mut scratch).map_err(|e| e.to_string())?;
            if n > 0 {
                parser.push(&scratch[..n]);
                while let Some(f) = parser.next_frame(Some(avg)) {
                    if let Some(prev) = prev_seq {
                        let delta = f.seq.wrapping_sub(prev);
                        if delta > 1 {
                            lost += u64::from(delta - 1);
                        }
                    }
                    prev_seq = Some(f.seq);
                    last_drops = f.drops;
                    frames += 1;
                    for k in 0..256 {
                        if f.bins[k] > max_bins[k] {
                            max_bins[k] = f.bins[k];
                        }
                        if f.bins[k] < min_bins[k] {
                            min_bins[k] = f.bins[k];
                        }
                    }
                    if ansi && last_draw.elapsed() >= Duration::from_millis(100) {
                        draw_ansi_spectrum(&f.bins, &max_bins, frames, t0.elapsed().as_secs_f64());
                        last_draw = Instant::now();
                    }
                }
            }
        }
    }

    let _ = serial.send_cmd("S");
    let dt = t0.elapsed().as_secs_f64().max(1e-6);
    let mut sorted_floor = min_bins[16..240].to_vec();
    sorted_floor.sort_unstable();
    let floor = sorted_floor.get(32).copied().unwrap_or(0);
    let (best_k, best_v) = max_bins
        .iter()
        .enumerate()
        .skip(4)
        .take(248)
        .max_by_key(|&(_, v)| v)
        .map_or((128, 0), |(k, &v)| (k, v));
    let peak_mhz = 2441.0 + (best_k as f64 - 128.0) * (80.0 / 256.0);
    let rise_db = f64::from(best_v.saturating_sub(floor)) * 0.5;
    println!(
        "[sdr-otg rtsa] frames={frames} dt={dt:.2}s fps={:.1} lost={lost} dev_drops={last_drops} peak={peak_mhz:.2}MHz (+{rise_db:.1} dB over floor)",
        frames as f64 / dt
    );
    Ok(())
}

fn draw_ansi_spectrum(cur: &[u8; 256], peak: &[u8; 256], frames: u64, dt: f64) {
    let mut sorted = *cur;
    sorted.sort_unstable();
    let floor = sorted[32];
    let mut line = String::with_capacity(96);
    for col in 0..64 {
        let mut mv = 0u8;
        let mut pv = 0u8;
        for j in 0..4 {
            mv = mv.max(cur[col * 4 + j]);
            pv = pv.max(peak[col * 4 + j]);
        }
        let d_cur = mv.saturating_sub(floor) / 4;
        let d_pk = pv.saturating_sub(floor) / 4;
        let ch = match d_cur.max(d_pk / 2) {
            0 => '.',
            1 => ':',
            2 => '-',
            3 => '=',
            4 => '+',
            5 => '*',
            6 => '#',
            _ => '@',
        };
        line.push(ch);
    }
    print!(
        "\r2401MHz |{line}| 2481MHz  {:.0} FPS  ",
        frames as f64 / dt.max(1e-3)
    );
    let _ = io::stdout().flush();
}

fn run_burst(args: &[String]) -> Result<(), String> {
    let mut port_path = String::new();
    let mut freq_hz = 2_422_000_000u32;
    let mut gain = 30u32;
    let mut out_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" => port_path = next_arg(args, &mut i, "--port")?,
            "--freq" => {
                freq_hz = next_arg(args, &mut i, "--freq")?
                    .parse()
                    .map_err(|_| "invalid --freq".to_string())?;
            }
            "--gain" => {
                gain = next_arg(args, &mut i, "--gain")?
                    .parse()
                    .map_err(|_| "invalid --gain".to_string())?;
            }
            "--out" => out_path = Some(next_arg(args, &mut i, "--out")?),
            other => return Err(format!("unknown flag `{other}`")),
        }
        i += 1;
    }
    if port_path.is_empty() {
        return Err("--port is required".to_string());
    }

    let serial = SerialPort::open(&port_path).map_err(|e| format!("open {port_path}: {e}"))?;
    serial.send_cmd("S").map_err(|e| e.to_string())?;
    serial.drain_for_ms(50);
    serial
        .send_cmd(&format!("F {}", clamp_freq_khz(freq_hz)))
        .map_err(|e| e.to_string())?;
    serial
        .send_cmd(&format!("G {gain}"))
        .map_err(|e| e.to_string())?;
    std::thread::sleep(Duration::from_millis(30));

    let t0 = Instant::now();
    serial.send_cmd("B").map_err(|e| e.to_string())?;
    let mut buf = Vec::with_capacity(BURST_TOTAL_BYTES);
    let mut scratch = [0u8; 16_384];
    while buf.len() < BURST_TOTAL_BYTES && t0.elapsed() < Duration::from_secs(2) {
        if poll_fd(serial.raw_fd(), libc::POLLIN, 50).map_err(|e| e.to_string())? {
            let n = serial.try_read(&mut scratch).map_err(|e| e.to_string())?;
            if n > 0 {
                buf.extend_from_slice(&scratch[..n]);
            }
        }
    }
    let dt_ms = t0.elapsed().as_secs_f64() * 1000.0;
    if buf.len() < BURST_TOTAL_BYTES {
        return Err(format!(
            "short burst: received {} / {BURST_TOTAL_BYTES} B",
            buf.len()
        ));
    }
    let hdr = BurstHeader::parse(&buf[..16]).ok_or_else(|| "invalid ESP32IQ8 magic".to_string())?;
    let iq = &buf[16..BURST_TOTAL_BYTES];
    let n_samp = iq.len() / 2;
    let mut sum_p = 0.0f64;
    let mut peak_abs = 0i32;
    for pair in iq.as_chunks::<2>().0 {
        let re = i32::from(pair[0] as i8);
        let im = i32::from(pair[1] as i8);
        sum_p += f64::from(re * re + im * im);
        peak_abs = peak_abs.max(re.abs().max(im.abs()));
    }
    let rms = (sum_p / n_samp as f64).sqrt();
    println!(
        "[sdr-otg burst] ok: {n_samp} cs8 samples @ {} kS/s, center={} kHz, rms={rms:.2}, peak={peak_abs}, xfer={dt_ms:.1} ms",
        hdr.rate_khz, hdr.freq_khz
    );

    if let Some(out) = out_path {
        fs::write(&out, iq).map_err(|e| format!("write {out}: {e}"))?;
        let meta_path = Path::new(&out).with_extension("sigmf-meta");
        let meta = format_sigmf_meta(
            u64::from(hdr.freq_khz) * 1_000,
            u64::from(hdr.rate_khz) * 1_000,
            "ESP32-S3 80 MS/s wideband burst capture",
        );
        fs::write(&meta_path, meta).map_err(|e| format!("write {}: {e}", meta_path.display()))?;
        println!(
            "[sdr-otg burst] wrote {out} ({} B) + {}",
            iq.len(),
            meta_path.display()
        );
    }
    Ok(())
}

struct WifiPcapArgs {
    port_path: String,
    out_path: String,
    channel: u8,
    hop_ms: u32,
    seconds: f64,
    inject_hex: Option<String>,
    inject_rate: u8,
}

fn parse_wifi_pcap_args(args: &[String]) -> Result<WifiPcapArgs, String> {
    let mut cfg = WifiPcapArgs {
        port_path: String::new(),
        out_path: String::new(),
        channel: 3,
        hop_ms: 0,
        seconds: 0.0,
        inject_hex: None,
        inject_rate: 0,
    };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" => cfg.port_path = next_arg(args, &mut i, "--port")?,
            "--out" => cfg.out_path = next_arg(args, &mut i, "--out")?,
            "--channel" => {
                cfg.channel = next_arg(args, &mut i, "--channel")?
                    .parse::<u8>()
                    .map_err(|_| "invalid --channel".to_string())?
                    .clamp(1, 13);
            }
            "--hop-ms" => {
                cfg.hop_ms = next_arg(args, &mut i, "--hop-ms")?
                    .parse::<u32>()
                    .map_err(|_| "invalid --hop-ms".to_string())?;
            }
            "--seconds" => {
                cfg.seconds = next_arg(args, &mut i, "--seconds")?
                    .parse::<f64>()
                    .map_err(|_| "invalid --seconds".to_string())?;
            }
            "--inject-hex" => cfg.inject_hex = Some(next_arg(args, &mut i, "--inject-hex")?),
            "--inject-rate" => {
                cfg.inject_rate = next_arg(args, &mut i, "--inject-rate")?
                    .parse::<u8>()
                    .map_err(|_| "invalid --inject-rate".to_string())?;
            }
            other => return Err(format!("unknown flag `{other}`")),
        }
        i += 1;
    }
    if cfg.port_path.is_empty() {
        return Err("--port is required".to_string());
    }
    if cfg.out_path.is_empty() {
        return Err("--out is required (use `-` for stdout / Wireshark pipe)".to_string());
    }
    Ok(cfg)
}

fn run_wifi_pcap(args: &[String]) -> Result<(), String> {
    let cfg = parse_wifi_pcap_args(args)?;
    let serial =
        SerialPort::open(&cfg.port_path).map_err(|e| format!("open {}: {e}", cfg.port_path))?;
    let mut writer: Box<dyn io::Write> = if cfg.out_path == "-" {
        Box::new(io::BufWriter::new(io::stdout()))
    } else {
        let f =
            fs::File::create(&cfg.out_path).map_err(|e| format!("create {}: {e}", cfg.out_path))?;
        Box::new(io::BufWriter::new(f))
    };

    writer
        .write_all(&encode_pcapng_header())
        .map_err(|e| format!("write pcapng header: {e}"))?;
    writer.flush().map_err(|e| format!("flush: {e}"))?;

    let init_cmd = if cfg.hop_ms > 0 {
        format!("C {}\nH {}\nM 1\n", cfg.channel, cfg.hop_ms)
    } else {
        format!("H 0\nC {}\nM 1\n", cfg.channel)
    };
    serial
        .write_all_blocking(init_cmd.as_bytes())
        .map_err(|e| format!("write init cmd: {e}"))?;
    if let Some(hex) = &cfg.inject_hex {
        let cmd = format!("T {} {hex}\n", cfg.inject_rate);
        serial
            .write_all_blocking(cmd.as_bytes())
            .map_err(|e| format!("write inject cmd: {e}"))?;
    }

    let mut parser = WifiMonParser::default();
    let mut scratch = [0u8; 4096];
    let t0 = Instant::now();
    let mut pkts = 0u64;
    let mut bytes = 0u64;
    let mut last_ts = 0u32;
    let mut ts_wrap = 0u64;

    while !stop_requested() {
        if cfg.seconds > 0.0 && t0.elapsed().as_secs_f64() >= cfg.seconds {
            break;
        }
        if poll_fd(serial.raw_fd(), libc::POLLIN, 50).map_err(|e| e.to_string())? {
            let n = serial.try_read(&mut scratch).map_err(|e| e.to_string())?;
            if n > 0 {
                parser.push(&scratch[..n]);
                while let Some(frame) = parser.next_frame() {
                    if frame.ts_us < last_ts {
                        ts_wrap += 1u64 << 32;
                    }
                    last_ts = frame.ts_us;
                    let ts64 = ts_wrap | u64::from(frame.ts_us);
                    let rt = encode_radiotap_packet(&frame);
                    let epb = encode_pcapng_epb(ts64, &rt);
                    writer
                        .write_all(&epb)
                        .map_err(|e| format!("write epb: {e}"))?;
                    pkts += 1;
                    bytes += frame.mpdu.len() as u64;
                }
                if cfg.out_path == "-" {
                    let _ = writer.flush();
                }
            }
        }
    }
    let _ = serial.write_all_blocking(b"S\n");
    writer.flush().map_err(|e| format!("flush pcapng: {e}"))?;
    eprintln!(
        "[sdr-otg wifi-pcap] captured {pkts} frames ({bytes} MPDU B) in {:.2}s -> {}",
        t0.elapsed().as_secs_f64(),
        cfg.out_path
    );
    Ok(())
}

fn main() -> ExitCode {
    install_signal_handlers();
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || matches!(args[0].as_str(), "-h" | "--help") {
        usage();
        return ExitCode::SUCCESS;
    }
    let res = match args[0].as_str() {
        "rtl-tcp" => run_rtl_tcp(&args[1..]),
        "rtsa" => run_rtsa(&args[1..]),
        "burst" => run_burst(&args[1..]),
        "wifi-pcap" => run_wifi_pcap(&args[1..]),
        other => {
            usage();
            Err(format!("unknown subcommand `{other}`"))
        }
    };
    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}
