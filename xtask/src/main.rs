//! Workspace task runner for host checks, zero-hardware protocol demos, Xtensa
//! firmware cross-compilation, and flashing.

mod demo;
mod sweeps;

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

#[derive(Clone, Copy, PartialEq, Eq)]
enum TxMode {
    /// Pure RX binary (does not use TX).
    RxOnly,
    /// Works RX-only by default; gains TX/ACK capabilities when `--tx` is passed.
    Optional,
    /// Requires `--tx` (`--features tx`) to compile.
    Required,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum UsbTransport {
    Default,
    Jtag,
    Otg,
    Ncm,
}

struct AppSpec {
    /// CLI alias (kebab-case) and exact Cargo `[[bin]]` name (`snake_case`).
    cli_name: &'static str,
    bin_name: &'static str,
    soc_feature: &'static str,
    target: &'static str,
    default_baud: &'static str,
    tx_mode: TxMode,
}

const APPS: &[AppSpec] = &[
    // Classic ESP32 (RX-only)
    AppSpec {
        cli_name: "esp32-esb-rx",
        bin_name: "esp32_esb_rx",
        soc_feature: "esp32",
        target: "xtensa-esp32-none-elf",
        default_baud: "460800",
        tx_mode: TxMode::RxOnly,
    },
    AppSpec {
        cli_name: "esp32-dect-rx",
        bin_name: "esp32_dect_rx",
        soc_feature: "esp32",
        target: "xtensa-esp32-none-elf",
        default_baud: "460800",
        tx_mode: TxMode::RxOnly,
    },
    // ESP32-S3 RX-capable (work RX-only; gain TX/ACK with --tx)
    AppSpec {
        cli_name: "esb-prx",
        bin_name: "esb_prx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Optional,
    },
    AppSpec {
        cli_name: "cc2510-rx",
        bin_name: "cc2510_rx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::RxOnly,
    },
    AppSpec {
        cli_name: "scan-rtsa",
        bin_name: "scan_rtsa",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::RxOnly,
    },
    AppSpec {
        cli_name: "zigbee-peer",
        bin_name: "zigbee_peer",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Optional,
    },
    AppSpec {
        cli_name: "ble-sniffer",
        bin_name: "ble_sniffer",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Optional,
    },
    AppSpec {
        cli_name: "css-deep-rx",
        bin_name: "css_deep_rx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::RxOnly,
    },
    AppSpec {
        cli_name: "multich-rx",
        bin_name: "multich_rx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::RxOnly,
    },
    AppSpec {
        cli_name: "bridge",
        bin_name: "bridge",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Optional,
    },
    AppSpec {
        cli_name: "otg-sdr",
        bin_name: "otg_sdr",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::RxOnly,
    },
    // ESP32-S3 active TX / transceiver examples (require --tx)
    AppSpec {
        cli_name: "ble-ncm",
        bin_name: "ble_ncm",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "460800",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "wifi-ncm",
        bin_name: "wifi_ncm",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "460800",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "wifi-monitor",
        bin_name: "wifi_monitor",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "link-modem",
        bin_name: "link_modem",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "460800",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "esb-ptx",
        bin_name: "esb_ptx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "cc2510-tx",
        bin_name: "cc2510_tx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "cc2510-ping",
        bin_name: "cc2510_ping",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "cc2510-pong",
        bin_name: "cc2510_pong",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "link-node",
        bin_name: "link_node",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "link-peer",
        bin_name: "link_peer",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "ofdm-turbo-rx",
        bin_name: "ofdm_turbo_rx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "ofdm-turbo-tx",
        bin_name: "ofdm_turbo_tx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "css-deep-tx",
        bin_name: "css_deep_tx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "multich-tx",
        bin_name: "multich_tx",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "radar-init",
        bin_name: "radar_init",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
    AppSpec {
        cli_name: "radar-resp",
        bin_name: "radar_resp",
        soc_feature: "esp32s3",
        target: "xtensa-esp32s3-none-elf",
        default_baud: "921600",
        tx_mode: TxMode::Required,
    },
];

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives under workspace root")
        .to_path_buf()
}

fn find_app(name: &str) -> Result<&'static AppSpec, String> {
    APPS.iter()
        .find(|a| a.cli_name == name || a.bin_name == name)
        .ok_or_else(|| {
            format!("unknown app `{name}` (run `cargo xtask list` to see available apps)")
        })
}

/// Builds an environment with `rustup` shims and `~/export-esp.sh` applied (macOS + Linux).
fn esp_env() -> Vec<(String, String)> {
    let mut path_parts: Vec<String> = Vec::new();
    for candidate in ["/opt/homebrew/opt/rustup/bin", "/usr/local/opt/rustup/bin"] {
        if Path::new(candidate).is_dir() {
            path_parts.push(candidate.to_string());
        }
    }
    let mut extras: Vec<(String, String)> = Vec::new();
    if let Ok(home) = env::var("HOME") {
        let cargo_bin = PathBuf::from(&home).join(".cargo/bin");
        if cargo_bin.is_dir() {
            path_parts.push(cargo_bin.display().to_string());
        }
        let export_file = PathBuf::from(&home).join("export-esp.sh");
        if let Ok(text) = fs::read_to_string(export_file) {
            for line in text.lines() {
                let Some(rest) = line.trim().strip_prefix("export ") else {
                    continue;
                };
                let Some((k, raw_v)) = rest.split_once('=') else {
                    continue;
                };
                let v = raw_v.trim().trim_matches('"');
                if k == "PATH" {
                    for seg in v.split(':') {
                        if seg != "$PATH" && !seg.is_empty() {
                            path_parts.push(seg.to_string());
                        }
                    }
                } else {
                    extras.push((k.to_string(), v.to_string()));
                }
            }
        }
    }
    if let Ok(cur) = env::var("PATH") {
        path_parts.push(cur);
    }
    extras.push(("PATH".to_string(), path_parts.join(":")));
    extras
}

fn run(cmd: &mut Command, label: &str) -> Result<(), String> {
    eprintln!("==> {label}");
    let status = cmd
        .status()
        .map_err(|e| format!("failed to launch `{label}`: {e}"))?;
    if !status.success() {
        return Err(format!("`{label}` failed with {status}"));
    }
    Ok(())
}

fn host_test(root: &Path) -> Result<(), String> {
    run(
        Command::new("cargo")
            .current_dir(root)
            .args(["fmt", "--all", "--check"]),
        "cargo fmt --all --check (host)",
    )?;
    run(
        Command::new("cargo").current_dir(root).args([
            "clippy",
            "--workspace",
            "--all-features",
            "--all-targets",
            "--",
            "-D",
            "warnings",
        ]),
        "cargo clippy --all-features (host)",
    )?;
    run(
        Command::new("cargo").current_dir(root).args([
            "clippy",
            "-p",
            "sdr-link",
            "--no-default-features",
            "--all-targets",
            "--",
            "-D",
            "warnings",
        ]),
        "cargo clippy sdr-link --no-default-features (host)",
    )?;
    run(
        Command::new("cargo")
            .current_dir(root)
            .args(["test", "--workspace", "--all-features"]),
        "cargo test --all-features (host)",
    )?;
    run(
        Command::new("cargo").current_dir(root).args([
            "test",
            "-p",
            "sdr-link",
            "--no-default-features",
        ]),
        "cargo test sdr-link --no-default-features (host)",
    )?;
    run(
        Command::new("cargo")
            .current_dir(root)
            .env("RUSTDOCFLAGS", "-D warnings")
            .args(["doc", "--workspace", "--all-features", "--no-deps"]),
        "cargo doc -D warnings (host)",
    )
}

fn fw_cargo(
    root: &Path,
    env_vars: &[(String, String)],
    args: &[&str],
    label: &str,
) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(root.join("firmware"));
    for (k, v) in env_vars {
        cmd.env(k, v);
    }
    cmd.arg("+esp").args(args);
    run(&mut cmd, label)
}

fn fw_build_one(
    root: &Path,
    app: &AppSpec,
    enable_tx: bool,
    transport: UsbTransport,
) -> Result<PathBuf, String> {
    if app.tx_mode == TxMode::Required && !enable_tx {
        return Err(format!(
            "app `{}` requires RF transmit opt-in: re-run with `--tx`",
            app.cli_name
        ));
    }
    match transport {
        UsbTransport::Default => {}
        UsbTransport::Jtag if matches!(app.bin_name, "bridge" | "link_modem") => {}
        UsbTransport::Jtag => {
            return Err("`--usb-jtag` is only supported for `bridge` and `link-modem`".to_string());
        }
        UsbTransport::Otg if matches!(app.bin_name, "link_modem" | "otg_sdr" | "wifi_monitor") => {}
        UsbTransport::Ncm if matches!(app.bin_name, "link_modem" | "ble_ncm" | "wifi_ncm") => {}
        UsbTransport::Otg => {
            return Err(
                "`--usb-otg` is only supported for `link-modem`, `otg-sdr`, and `wifi-monitor`"
                    .to_string(),
            );
        }
        UsbTransport::Ncm => {
            return Err(
                "`--usb-ncm` is only supported for `link-modem`, `ble-ncm`, and `wifi-ncm`"
                    .to_string(),
            );
        }
    }
    let env_vars = esp_env();
    let mut features = app.soc_feature.to_string();
    if enable_tx && app.tx_mode != TxMode::RxOnly {
        features.push_str(",tx");
    }
    match transport {
        UsbTransport::Default if matches!(app.bin_name, "otg_sdr" | "wifi_monitor") => {
            features.push_str(",bridge-usb-otg");
        }
        UsbTransport::Default if matches!(app.bin_name, "ble_ncm" | "wifi_ncm") => {
            features.push_str(",bridge-usb-ncm");
        }
        UsbTransport::Default => {}
        UsbTransport::Jtag => features.push_str(",bridge-usb-jtag"),
        UsbTransport::Otg => features.push_str(",bridge-usb-otg"),
        UsbTransport::Ncm => features.push_str(",bridge-usb-ncm"),
    }
    let label = format!(
        "cargo +esp build --release --bin {} ({features})",
        app.bin_name
    );
    fw_cargo(
        root,
        &env_vars,
        &[
            "build",
            "--release",
            "--target",
            app.target,
            "--no-default-features",
            "--features",
            &features,
            "--bin",
            app.bin_name,
        ],
        &label,
    )?;
    Ok(root
        .join("firmware/target")
        .join(app.target)
        .join("release")
        .join(app.bin_name))
}

fn fw_build_all(root: &Path, enable_tx: bool) -> Result<(), String> {
    let env_vars = esp_env();
    fw_cargo(
        root,
        &env_vars,
        &[
            "build",
            "--release",
            "--target",
            "xtensa-esp32-none-elf",
            "--no-default-features",
            "--features",
            "esp32",
            "--bins",
        ],
        "cargo +esp build --release (esp32 RX-only bins)",
    )?;
    let s3_feats = if enable_tx { "esp32s3,tx" } else { "esp32s3" };
    fw_cargo(
        root,
        &env_vars,
        &[
            "build",
            "--release",
            "--target",
            "xtensa-esp32s3-none-elf",
            "--no-default-features",
            "--features",
            s3_feats,
            "--bins",
        ],
        &format!("cargo +esp build --release ({s3_feats} bins)"),
    )?;
    fw_cargo(
        root,
        &env_vars,
        &[
            "build",
            "--release",
            "--target",
            "xtensa-esp32s3-none-elf",
            "--no-default-features",
            "--features",
            "esp32s3,bridge-usb-otg",
            "--bin",
            "otg_sdr",
        ],
        "cargo +esp build --release (otg_sdr +usb-otg)",
    )?;
    if enable_tx {
        fw_cargo(
            root,
            &env_vars,
            &[
                "build",
                "--release",
                "--target",
                "xtensa-esp32s3-none-elf",
                "--no-default-features",
                "--features",
                "esp32s3,tx,bridge-usb-otg",
                "--bin",
                "wifi_monitor",
            ],
            "cargo +esp build --release (wifi_monitor +usb-otg)",
        )?;
        fw_cargo(
            root,
            &env_vars,
            &[
                "build",
                "--release",
                "--target",
                "xtensa-esp32s3-none-elf",
                "--no-default-features",
                "--features",
                "esp32s3,tx,bridge-usb-ncm",
                "--bin",
                "ble_ncm",
                "--bin",
                "wifi_ncm",
            ],
            "cargo +esp build --release (ble_ncm + wifi_ncm +usb-ncm)",
        )?;
    }
    Ok(())
}

fn fw_clippy(root: &Path) -> Result<(), String> {
    let env_vars = esp_env();
    fw_cargo(
        root,
        &env_vars,
        &["fmt", "--check"],
        "cargo fmt --check (firmware)",
    )?;
    let matrices: &[(&str, &str, Option<&str>, &str)] = &[
        (
            "xtensa-esp32-none-elf",
            "esp32",
            None,
            "cargo +esp clippy (esp32 bins)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3",
            None,
            "cargo +esp clippy (esp32s3 RX-only bins)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx",
            None,
            "cargo +esp clippy (esp32s3 +tx bins)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,ota-dump",
            None,
            "cargo +esp clippy (esp32s3 +tx, +ota-dump bins)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-jtag",
            Some("bridge"),
            "cargo +esp clippy (bridge +usb-jtag)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-jtag",
            Some("link_modem"),
            "cargo +esp clippy (link_modem +usb-jtag)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-otg",
            Some("link_modem"),
            "cargo +esp clippy (link_modem +usb-otg)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,bridge-usb-otg",
            Some("otg_sdr"),
            "cargo +esp clippy (otg_sdr +usb-otg)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-ncm",
            Some("link_modem"),
            "cargo +esp clippy (link_modem +usb-ncm)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-ncm",
            Some("ble_ncm"),
            "cargo +esp clippy (ble_ncm +usb-ncm)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-ncm",
            Some("wifi_ncm"),
            "cargo +esp clippy (wifi_ncm +usb-ncm)",
        ),
        (
            "xtensa-esp32s3-none-elf",
            "esp32s3,tx,bridge-usb-otg",
            Some("wifi_monitor"),
            "cargo +esp clippy (wifi_monitor +usb-otg)",
        ),
    ];
    for &(target, features, bin, label) in matrices {
        let mut args = vec![
            "clippy",
            "--release",
            "--target",
            target,
            "--no-default-features",
            "--features",
            features,
        ];
        if let Some(b) = bin {
            args.extend(["--bin", b]);
        } else {
            args.push("--bins");
        }
        args.extend(["--", "-D", "warnings"]);
        fw_cargo(root, &env_vars, &args, label)?;
    }
    Ok(())
}

fn fw_flash(
    root: &Path,
    app: &AppSpec,
    port: &str,
    baud: Option<&str>,
    enable_tx: bool,
    transport: UsbTransport,
) -> Result<(), String> {
    let elf = fw_build_one(root, app, enable_tx, transport)?;
    let mut cmd = Command::new("espflash");
    cmd.args([
        "flash",
        "--port",
        port,
        "--baud",
        baud.unwrap_or(app.default_baud),
    ])
    .arg(&elf);
    run(
        &mut cmd,
        &format!("espflash flash {} -> {port}", app.cli_name),
    )
}

fn print_apps() {
    println!("{:<16} {:<10} {:<10}", "APP", "SOC", "TX");
    for a in APPS {
        let tx = match a.tx_mode {
            TxMode::RxOnly => "rx-only",
            TxMode::Optional => "optional",
            TxMode::Required => "requires --tx",
        };
        println!("{:<16} {:<10} {:<10}", a.cli_name, a.soc_feature, tx);
    }
}

fn usage() -> &'static str {
    "usage: cargo xtask <command> [args] [--tx] [--usb-jtag|--usb-otg|--usb-ncm] [--plot]\n\
     commands:\n\
       list                                       list all firmware apps and targets\n\
       test                                       host fmt + clippy + unit tests + docs\n\
       demo [--plot]                              run zero-hardware RF protocol demo (+ optional plots)\n\
       clippy                                     host + all firmware targets clippy\n\
       build [app|all] [--tx] [--usb-jtag|--usb-otg|--usb-ncm]  release-build firmware app(s)\n\
       flash <app> <port> [baud] [--tx] [--usb-jtag|--usb-otg|--usb-ncm]  build and flash via espflash\n\
     flags:\n\
       --tx                                       enable compile-time RF TX (`--features tx`)\n\
       --usb-jtag                                 use native USB-Serial-JTAG on `bridge` / `link-modem`\n\
       --usb-otg                                  use native USB-OTG CDC-ACM (`link-modem`; default for `otg-sdr`/`wifi-monitor`)\n\
       --usb-ncm                                  use driverless USB-OTG CDC-NCM NIC (`link-modem`; default for `ble-ncm`/`wifi-ncm`)\n\
       --plot                                     regenerate scientific plots in docs/plots/"
}

fn run_demo_cmd(root: &Path, make_plots: bool) -> Result<(), String> {
    let data_path = root.join("target/demo_data.json");
    demo::run_demo(&data_path)?;
    if make_plots {
        let script = root.join("tools/plot_demo.py");
        let out_dir = root.join("docs/plots");
        let ota_path = root.join("docs/ota_silicon_data.json");
        let mut cmd = Command::new("uv");
        cmd.current_dir(root.join("tools")).args([
            "run",
            "--with",
            "matplotlib",
            "--with",
            "numpy",
            "python",
            script.to_str().ok_or("non-UTF8 script path")?,
            "--data",
            data_path.to_str().ok_or("non-UTF8 data path")?,
            "--out-dir",
            out_dir.to_str().ok_or("non-UTF8 out path")?,
        ]);
        if ota_path.is_file() {
            cmd.args(["--ota-data", ota_path.to_str().ok_or("non-UTF8 ota path")?]);
        }
        run(&mut cmd, "uv run plot_demo.py")?;
    }
    Ok(())
}

fn main() -> ExitCode {
    let raw_args: Vec<String> = env::args().skip(1).collect();
    let enable_tx = raw_args.iter().any(|a| a == "--tx");
    let usb_jtag = raw_args.iter().any(|a| a == "--usb-jtag");
    let usb_otg = raw_args.iter().any(|a| a == "--usb-otg");
    let usb_ncm = raw_args.iter().any(|a| a == "--usb-ncm");
    let transport = match (usb_jtag, usb_otg, usb_ncm) {
        (false, false, false) => Ok(UsbTransport::Default),
        (true, false, false) => Ok(UsbTransport::Jtag),
        (false, true, false) => Ok(UsbTransport::Otg),
        (false, false, true) => Ok(UsbTransport::Ncm),
        _ => Err("enable at most one of `--usb-jtag`, `--usb-otg`, or `--usb-ncm`".to_string()),
    };
    let make_plots = raw_args.iter().any(|a| a == "--plot");
    let args: Vec<String> = raw_args
        .into_iter()
        .filter(|a| {
            a != "--tx"
                && a != "--usb-jtag"
                && a != "--usb-otg"
                && a != "--usb-ncm"
                && a != "--plot"
        })
        .collect();
    let root = repo_root();

    let res = match args.first().map(String::as_str) {
        Some("list") => {
            print_apps();
            Ok(())
        }
        Some("test") => host_test(&root),
        Some("demo") => run_demo_cmd(&root, make_plots),
        Some("clippy") => host_test(&root).and_then(|()| fw_clippy(&root)),
        Some("build") => match args.get(1).map_or("all", String::as_str) {
            "all" => fw_build_all(&root, enable_tx),
            name => transport.and_then(|t| {
                find_app(name).and_then(|a| fw_build_one(&root, a, enable_tx, t).map(|_| ()))
            }),
        },
        Some("flash") => match (args.get(1), args.get(2)) {
            (Some(name), Some(port)) => transport.and_then(|t| {
                find_app(name).and_then(|a| {
                    fw_flash(
                        &root,
                        a,
                        port,
                        args.get(3).map(String::as_str),
                        enable_tx,
                        t,
                    )
                })
            }),
            _ => Err(usage().to_string()),
        },
        _ => Err(usage().to_string()),
    };

    match res {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("error: {msg}");
            ExitCode::FAILURE
        }
    }
}
