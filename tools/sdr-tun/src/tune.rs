//! Rollbackable, interface-scoped host network configuration and tuning for `sdr-tun`.
//!
//! Strictly avoids mutating global kernel `sysctl` state: all tuning (`MTU`, `txqueuelen`,
//! `fq_codel`, per-route `advmss`, and optional per-route `congctl bbr`) lives on the
//! ephemeral TUN device and its peer route, and is torn down automatically on [`Drop`].

use std::io;
use std::process::Command;

/// Parameters for configuring and tuning the ephemeral TUN interface.
pub struct TuneConfig {
    pub ifname: String,
    pub local_cidr: String,
    pub peer_ip: String,
    pub ipv6_cidr: Option<String>,
    pub mtu: u16,
    #[allow(dead_code)] // Used on Linux per-route congctl; ignored on macOS.
    pub enable_bbr: bool,
}

/// RAII guard that applies rollbackable interface/route tuning and cleans up on drop.
pub struct TunGuard {
    ifname: String,
    peer_ip: String,
    active: bool,
}

fn run_cmd(prog: &str, args: &[&str]) -> io::Result<()> {
    let status = Command::new(prog).args(args).status()?;
    if !status.success() {
        return Err(io::Error::other(format!(
            "command failed ({status}): {prog} {}",
            args.join(" ")
        )));
    }
    Ok(())
}

impl TunGuard {
    /// Brings up `cfg.ifname`, assigns addresses & MTU, and applies reversible queue/route tuning.
    #[allow(clippy::too_many_lines)]
    pub fn apply(cfg: &TuneConfig) -> io::Result<Self> {
        let mtu_s = cfg.mtu.to_string();
        #[cfg(target_os = "linux")]
        {
            run_cmd(
                "ip",
                &[
                    "link",
                    "set",
                    "dev",
                    &cfg.ifname,
                    "mtu",
                    &mtu_s,
                    "qlen",
                    "16",
                    "up",
                ],
            )?;
            run_cmd(
                "ip",
                &["addr", "replace", &cfg.local_cidr, "dev", &cfg.ifname],
            )?;
            if let Some(v6) = &cfg.ipv6_cidr {
                run_cmd("ip", &["-6", "addr", "replace", v6, "dev", &cfg.ifname])?;
            }
            // Attach fq_codel to keep interactive SSH/ping latency low during bulk flows.
            let _ = run_cmd(
                "tc",
                &[
                    "qdisc",
                    "replace",
                    "dev",
                    &cfg.ifname,
                    "root",
                    "fq_codel",
                    "target",
                    "15ms",
                    "interval",
                    "150ms",
                    "limit",
                    "64",
                ],
            );
            // Clamp TCP MSS cleanly to MTU - 40 and optionally attach per-route BBR.
            let advmss = cfg.mtu.saturating_sub(40).max(536).to_string();
            let peer_route = format!("{}/32", cfg.peer_ip);
            let applied_bbr = cfg.enable_bbr
                && run_cmd(
                    "ip",
                    &[
                        "route",
                        "replace",
                        &peer_route,
                        "dev",
                        &cfg.ifname,
                        "advmss",
                        &advmss,
                        "congctl",
                        "bbr",
                    ],
                )
                .is_ok();
            if !applied_bbr {
                let _ = run_cmd(
                    "ip",
                    &[
                        "route",
                        "replace",
                        &peer_route,
                        "dev",
                        &cfg.ifname,
                        "advmss",
                        &advmss,
                    ],
                );
            }
        }

        #[cfg(target_os = "macos")]
        {
            let local_ip = cfg.local_cidr.split('/').next().unwrap_or(&cfg.local_cidr);
            run_cmd(
                "ifconfig",
                &[
                    &cfg.ifname,
                    "inet",
                    local_ip,
                    &cfg.peer_ip,
                    "mtu",
                    &mtu_s,
                    "up",
                ],
            )?;
            if let Some(v6) = &cfg.ipv6_cidr {
                let _ = run_cmd("ifconfig", &[&cfg.ifname, "inet6", v6, "up"]);
            }
            let _ = run_cmd(
                "route",
                &[
                    "-n",
                    "add",
                    "-host",
                    &cfg.peer_ip,
                    "-interface",
                    &cfg.ifname,
                ],
            );
        }

        Ok(Self {
            ifname: cfg.ifname.clone(),
            peer_ip: cfg.peer_ip.clone(),
            active: true,
        })
    }
}

impl Drop for TunGuard {
    fn drop(&mut self) {
        if !self.active {
            return;
        }
        self.active = false;
        #[cfg(target_os = "linux")]
        {
            let peer_route = format!("{}/32", self.peer_ip);
            let _ = Command::new("ip")
                .args(["route", "del", &peer_route, "dev", &self.ifname])
                .status();
            let _ = Command::new("ip")
                .args(["link", "set", "dev", &self.ifname, "down"])
                .status();
        }
        #[cfg(target_os = "macos")]
        {
            let _ = Command::new("route")
                .args(["-n", "delete", "-host", &self.peer_ip])
                .status();
            let _ = Command::new("ifconfig")
                .args([&self.ifname, "down"])
                .status();
        }
    }
}
