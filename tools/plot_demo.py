#!/usr/bin/env python3
"""Generate clean scientific-paper RF & DSP figures for esp32-sdr-rs.

Reads real waveform/constellation/spectrum/CIR arrays exported by `cargo xtask demo`
(`target/demo_data.json`) alongside verified silicon benchmark tables and renders
three publication-grade 300 DPI PNG figures in `docs/plots/`:

  1. `waveforms_4panel.png` — 2x2 real-crate signal gallery (OFDM 64-QAM, CSS SF10,
                              4-protocol FDM, Zadoff-Chu ZC-256 Radar CIR)
  2. `dsp_speedup.png`      — ESP32-S3 240 MHz Scalar vs. 128-bit PIE SIMD timings
  3. `rf_envelope.png`      — Link goodput vs. SNR envelope & bidirectional RTT ladder

Usage:
  cargo xtask demo --plot
  # or directly:
  uv run --with matplotlib --with numpy python plot_demo.py \
      --data ../target/demo_data.json --out-dir ../docs/plots
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import matplotlib as mpl  # type: ignore[import-not-found]
import matplotlib.patches as patches  # type: ignore[import-not-found]
import matplotlib.pyplot as plt  # type: ignore[import-not-found]
import numpy as np  # type: ignore[import-not-found]

# Crisp scientific-paper palette (high-contrast, colorblind-safe Okabe-Ito / editorial).
NAVY = "#1B365D"
TEAL = "#0E8A7D"
CORAL = "#D94F3D"
AMBER = "#C97A16"
SLATE = "#64748B"
LIGHT_SLATE = "#94A3B8"
GRID = "#E2E8F0"
PANEL_BG = "#FAFBFD"
INK = "#0F172A"
MUTED = "#475569"
BADGE_BG = "#F1F5F9"
BADGE_EDGE = "#CBD5E1"


def configure_style() -> None:
    """Configure global matplotlib aesthetics for publication-grade clarity."""
    mpl.rcParams.update(
        {
            "figure.facecolor": "#FFFFFF",
            "axes.facecolor": PANEL_BG,
            "axes.edgecolor": "#334155",
            "axes.linewidth": 0.85,
            "axes.labelcolor": INK,
            "axes.titlesize": 10.5,
            "axes.titleweight": "bold",
            "axes.labelsize": 9.2,
            "xtick.color": MUTED,
            "ytick.color": MUTED,
            "xtick.labelsize": 8.4,
            "ytick.labelsize": 8.4,
            "grid.color": GRID,
            "grid.linewidth": 0.7,
            "grid.linestyle": "--",
            "font.family": "sans-serif",
            "font.sans-serif": ["Helvetica", "Arial", "DejaVu Sans"],
            "savefig.dpi": 300,
            "savefig.facecolor": "#FFFFFF",
        }
    )


def style_axes(ax: Any) -> None:
    """Apply clean despined axes with subtle background gridlines."""
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.grid(True, zorder=0, alpha=0.9)
    ax.set_axisbelow(True)


def add_panel_title(ax: Any, letter: str, title: str) -> None:
    """Place a Nature/IEEE-style bold letter tag + crisp left-aligned title."""
    ax.set_title(
        f"{letter}   {title}",
        loc="left",
        pad=10,
        fontsize=10.2,
        fontweight="bold",
        color=INK,
    )


def add_badge(
    ax: Any,
    text: str,
    x: float = 0.03,
    y: float = 0.95,
    ha: str = "left",
    va: str = "top",
    fontsize: float = 7.8,
) -> None:
    """Add a clean monospace telemetry callout box."""
    ax.text(
        x,
        y,
        text,
        transform=ax.transAxes,
        ha=ha,
        va=va,
        fontsize=fontsize,
        fontfamily="monospace",
        color=INK,
        bbox={
            "boxstyle": "round,pad=0.35,rounding_size=0.15",
            "facecolor": BADGE_BG,
            "edgecolor": BADGE_EDGE,
            "linewidth": 0.8,
            "alpha": 0.95,
        },
        zorder=10,
    )


def plot_waveforms_4panel(
    data: dict[str, Any], out_path: Path, ota_data: dict[str, Any] | None = None
) -> None:
    """Render Figure 1: 2x2 signal gallery (live 2x ESP32-S3 OTA if provided, else host demo)."""
    is_ota = ota_data is not None
    src = ota_data if ota_data is not None else data
    fig, axes = plt.subplots(2, 2, figsize=(11.4, 7.8))
    if is_ota:
        fig.suptitle(
            "esp32-sdr-rs: Live Over-the-Air Signal Gallery (2x ESP32-S3-N8R2 Silicon)",
            x=0.04,
            y=0.985,
            ha="left",
            fontsize=13.0,
            fontweight="bold",
            color=INK,
        )
        fig.text(
            0.04,
            0.952,
            "Captured live over the air at 2,475 MHz on paired ESP32-S3 boards running "
            "post-refactor #![no_std] firmware with PIE SIMD & HW AES-128-CCM",
            ha="left",
            fontsize=8.8,
            color=MUTED,
        )
    else:
        fig.suptitle(
            "esp32-sdr-rs: End-to-End Pure-Rust DSP Signal Gallery (Zero-Hardware Demo)",
            x=0.04,
            y=0.985,
            ha="left",
            fontsize=13.0,
            fontweight="bold",
            color=INK,
        )
        fig.text(
            0.04,
            0.952,
            "Generated directly from #![no_std] fixed-point crate output "
            "(cargo xtask demo) over noisy synthetic complex I/Q channels",
            ha="left",
            fontsize=8.8,
            color=MUTED,
        )

    # --- Panel a: OFDM 64-QAM Equalized Constellation ---
    ax = axes[0, 0]
    style_axes(ax)
    ofdm = src["ofdm"]
    oi = np.asarray(ofdm["i"], dtype=float)
    oq = np.asarray(ofdm["q"], dtype=float)
    levels = np.array([-7, -5, -3, -1, 1, 3, 5, 7], dtype=float)
    gx, gy = np.meshgrid(levels, levels)
    ax.scatter(
        gx.ravel(),
        gy.ravel(),
        s=22,
        marker="+",
        color=LIGHT_SLATE,
        linewidths=0.75,
        zorder=2,
        label="Ideal 64-QAM grid",
    )
    ax.scatter(
        oi,
        oq,
        s=7.5,
        color=NAVY,
        alpha=0.52,
        edgecolors="none",
        zorder=3,
        label="Equalized data subcarriers",
    )
    ax.set_xlim(-8.8, 8.8)
    ax.set_ylim(-8.6, 12.2)
    ax.set_xticks(levels)
    ax.set_yticks(levels)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("In-Phase (I, normalized PAM-8 units)")
    ax.set_ylabel("Quadrature (Q, normalized PAM-8 units)")
    add_panel_title(ax, "a", "OFDM 64-QAM Equalized Constellation (sdr-link MCS 7)")
    if is_ota:
        ofdm_badge = (
            f"Live OTA MER = {ofdm['mer_db']:.1f} dB  |  CFO = {ofdm['cfo_khz']:+d} kHz\n"
            f"{len(oi)} syms  |  HW AES-CCM {ofdm['frames_ok']}/{ofdm['frames_total']} ACK"
        )
    else:
        ofdm_badge = (
            f"MER = {ofdm['mer_db']:.1f} dB  |  CFO = {ofdm['cfo_khz']:+d} kHz\n"
            f"{len(oi)} syms  |  AES-128-CCM 3/3 OK"
        )
    add_badge(ax, ofdm_badge, x=0.50, y=0.975, ha="center")

    # --- Panel b: CSS SF10 Sub-Noise Dechirp Spectrum ---
    ax = axes[0, 1]
    style_axes(ax)
    css = src["css"]
    bins_db = np.asarray(css["bins_db"], dtype=float)
    x_bins = np.arange(len(bins_db))
    peak_bin = int(css["peak_bin"])
    peak_val = float(bins_db[peak_bin])

    ax.axhline(0.0, color=LIGHT_SLATE, linewidth=0.9, linestyle=":", zorder=1)
    ax.plot(x_bins, bins_db, color=TEAL, linewidth=0.75, alpha=0.88, zorder=3)
    ax.scatter(
        [peak_bin],
        [peak_val],
        color=CORAL,
        s=36,
        zorder=5,
        edgecolors="#FFFFFF",
        linewidths=0.7,
    )
    if peak_bin < 512:
        txt_x = min(peak_bin + 95, 620)
        txt_y = peak_val - 7.5 if peak_bin < 10 else peak_val - 2.6
        badge_x, badge_ha = 0.97, "right"
    else:
        txt_x = max(peak_bin - 300, 40)
        txt_y = peak_val - 8.5
        badge_x, badge_ha = 0.03, "left"
    ax.annotate(
        f"Symbol bin {peak_bin}\n+{peak_val:.1f} dB above median",
        xy=(peak_bin, peak_val),
        xytext=(txt_x, txt_y),
        fontsize=8.1,
        fontweight="bold",
        color=CORAL,
        arrowprops={"arrowstyle": "->", "color": CORAL, "lw": 1.0, "shrinkA": 2, "shrinkB": 5},
        zorder=6,
    )
    ax.set_xlim(-18 if peak_bin < 10 else 0, 1024)
    ax.set_ylim(-14.0, max(24.0, peak_val + 4.5))
    ax.set_xlabel("1,024-Point Dechirped FFT Bin (SF10, M = 1,024)")
    ax.set_ylabel("Power Relative to Median Floor (dB)")
    if is_ota:
        add_panel_title(
            ax, "b", f"CSS SF10 Live Sub-Noise Dechirp ({css['snr_db']:.1f} dB OTA SNR)"
        )
        add_badge(
            ax,
            f"Live OTA SNR = {css['snr_db']:.1f} dB (amp={css['amp']}, g={css['gain_pct']}%)\n"
            f"Sweep floor {css['min_sweep_snr_db']:.1f} dB | K=7 Viterbi + CCM OK",
            x=badge_x,
            y=0.97,
            ha=badge_ha,
        )
    else:
        add_panel_title(ax, "b", "CSS SF10 Sub-Noise Dechirp Spectrum (-15.0 dB SNR)")
        add_badge(
            ax,
            f"Input SNR = {css['snr_db']:.1f} dB (AWGN)\n30.1 dB spreading + K=7 Viterbi OK",
            x=0.97,
            y=0.97,
            ha="right",
        )

    # --- Panel c: Zero-Hop 4-Protocol Simultaneous FDM ---
    ax = axes[1, 0]
    style_axes(ax)
    fdm = src["fdm"]
    freq = np.asarray(fdm["freq_mhz"], dtype=float)
    fdm_psd = np.asarray(fdm["fdm_psd_db"], dtype=float)
    zb_psd = np.asarray(fdm["zigbee_psd_db"], dtype=float)
    floor_y = -40.0

    ax.fill_between(freq, floor_y, np.maximum(fdm_psd, floor_y), color=NAVY, alpha=0.14, zorder=2)
    ax.plot(
        freq,
        fdm_psd,
        color=NAVY,
        linewidth=1.35,
        zorder=4,
        label="Simultaneous FDM burst (3 protocols)",
    )
    ax.fill_between(freq, floor_y, np.maximum(zb_psd, floor_y), color=TEAL, alpha=0.12, zorder=2)
    ax.plot(
        freq,
        zb_psd,
        color=TEAL,
        linewidth=1.2,
        linestyle="--",
        zorder=3,
        label="Companion slot (Zigbee ch 25)",
    )

    ch_labels = [
        (2470.0, 2.2, "CC2510\n-5 MHz", NAVY),
        (2475.0, 5.2, "Zigbee\n0 MHz", TEAL),
        (2476.0, 0.8, "sdr-link\n+1 MHz", AMBER),
        (2480.0, 2.2, "BLE ch39\n+5 MHz", CORAL),
    ]
    for f0, y_pos, txt, col in ch_labels:
        ax.axvline(f0, color=col, linewidth=0.75, linestyle=":", alpha=0.65, zorder=1)
        ax.text(
            f0,
            y_pos,
            txt,
            ha="center",
            va="bottom",
            fontsize=7.6,
            fontweight="bold",
            color=col,
        )

    if is_ota:
        ax.set_xlim(2466.8, 2483.2)
        ax.set_xlabel("RF Frequency (MHz, Fixed LO = 2,475.0 MHz @ 16 MS/s Live RX)")
    else:
        ax.set_xlim(2465.5, 2484.5)
        ax.set_xlabel("RF Frequency (MHz, Fixed LO = 2,475.0 MHz @ 40 MS/s)")
    ax.set_ylim(floor_y, 12.5)
    ax.set_ylabel("Normalized PSD (dB)")
    ax.legend(
        loc="lower right", frameon=True, facecolor="#FFFFFF", edgecolor=BADGE_EDGE, fontsize=7.6
    )
    add_panel_title(ax, "c", "Zero-Hop 4-Protocol FDM Composite Spectrum")

    # --- Panel d: Zadoff-Chu ZC-256 Radar CIR ---
    ax = axes[1, 1]
    style_axes(ax)
    radar = src["radar"]
    delay_ns = np.asarray(radar["delay_ns"], dtype=float)
    cir_db = np.asarray(radar["cir_db"], dtype=float)
    floor_cir = -46.0 if is_ota else -42.0
    cir_clip = np.maximum(cir_db, floor_cir)

    ax.vlines(delay_ns, floor_cir, cir_clip, color=NAVY, linewidth=1.4, zorder=3)
    ax.plot(delay_ns, cir_clip, color=NAVY, linewidth=0.85, alpha=0.5, zorder=2)
    ax.scatter(delay_ns, cir_clip, s=16, color=NAVY, zorder=4)

    los_idx = int(np.argmin(np.abs(delay_ns - 0.0)))
    ax.scatter([delay_ns[los_idx]], [cir_clip[los_idx]], s=46, color=CORAL, zorder=6)
    ax.annotate(
        "Direct LOS\n(0 ns)",
        xy=(delay_ns[los_idx], cir_clip[los_idx]),
        xytext=(16.0, -1.8),
        fontsize=7.8,
        fontweight="bold",
        color=CORAL,
        arrowprops={"arrowstyle": "->", "color": CORAL, "lw": 0.9},
    )
    if is_ota:
        # Highlight real measured indoor multipath reflections at +50 ns and +100 ns.
        mp1_idx = int(np.argmin(np.abs(delay_ns - 50.0)))
        mp2_idx = int(np.argmin(np.abs(delay_ns - 100.0)))
        ax.scatter(
            [delay_ns[mp1_idx], delay_ns[mp2_idx]],
            [cir_clip[mp1_idx], cir_clip[mp2_idx]],
            s=38,
            color=TEAL,
            zorder=6,
        )
        ax.annotate(
            f"Room multipath (+50 ns)\n{cir_db[mp1_idx]:.1f} dB",
            xy=(delay_ns[mp1_idx], cir_clip[mp1_idx]),
            xytext=(68.0, cir_clip[mp1_idx] + 5.5),
            fontsize=7.6,
            fontweight="bold",
            color=TEAL,
            arrowprops={"arrowstyle": "->", "color": TEAL, "lw": 0.9},
        )
        ax.annotate(
            f"Late echo (+100 ns)\n{cir_db[mp2_idx]:.1f} dB",
            xy=(delay_ns[mp2_idx], cir_clip[mp2_idx]),
            xytext=(124.0, cir_clip[mp2_idx] + 5.0),
            fontsize=7.6,
            fontweight="bold",
            color=TEAL,
            arrowprops={"arrowstyle": "->", "color": TEAL, "lw": 0.9},
        )
        ax.set_xlim(-32.0, 270.0)
        rad_badge = (
            f"Live PSR = {radar['psr_db']:.1f} dB  |  Med PRF = {radar['prf_hz']:,} Hz\n"
            f"Steady std = {radar['tof_std_ns']:.1f} ns (10/12w) | 80 MS/s ZC-256"
        )
    else:
        mp1_idx = int(np.argmin(np.abs(delay_ns - 50.0)))
        mp2_idx = int(np.argmin(np.abs(delay_ns - 137.5)))
        ax.scatter(
            [delay_ns[mp1_idx], delay_ns[mp2_idx]],
            [cir_clip[mp1_idx], cir_clip[mp2_idx]],
            s=38,
            color=TEAL,
            zorder=6,
        )
        ax.annotate(
            f"Echo 1 (+50 ns / 15 m)\n{cir_db[mp1_idx]:.1f} dB",
            xy=(delay_ns[mp1_idx], cir_clip[mp1_idx]),
            xytext=(66.0, cir_clip[mp1_idx] + 3.5),
            fontsize=7.6,
            fontweight="bold",
            color=TEAL,
            arrowprops={"arrowstyle": "->", "color": TEAL, "lw": 0.9},
        )
        ax.annotate(
            f"Echo 2 (+137.5 ns / 41 m)\n{cir_db[mp2_idx]:.1f} dB",
            xy=(delay_ns[mp2_idx], cir_clip[mp2_idx]),
            xytext=(146.0, cir_clip[mp2_idx] + 4.5),
            fontsize=7.6,
            fontweight="bold",
            color=TEAL,
            arrowprops={"arrowstyle": "->", "color": TEAL, "lw": 0.9},
        )
        ax.set_xlim(-28.0, 255.0)
        rad_badge = f"PSR = {radar['psr_db']:.1f} dB  |  N = 256 (u = 29)\n80 MS/s wideband CAZAC"

    ax.set_ylim(floor_cir, 5.5)
    ax.set_xlabel("Relative Propagation Delay (ns, 12.5 ns / 3.75 m per 80 MS/s tap)")
    ax.set_ylabel("Matched-Filter CIR Magnitude (dB)")
    add_panel_title(ax, "d", "Zadoff-Chu ZC-256 Radar Channel Impulse Response")
    add_badge(ax, rad_badge, x=0.97, y=0.97, ha="right")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.935), h_pad=2.1, w_pad=2.2)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_dsp_speedup(out_path: Path) -> None:
    """Render Figure 2: ESP32-S3 240 MHz Scalar vs. 128-bit PIE SIMD microbenchmarks."""
    kernels = [
        "64-pt Complex FFT\n(fft64, err <= 6 LSB)",
        "256-pt Complex FFT\n(fft256, err <= 32 LSB)",
        "512-pt Complex FFT\n(fft512, err <= 72 LSB)",
        "Fused CSS Dechirp512\n+ FFT + Peak Search",
        "K=7, R=1/2 Soft Viterbi\n(32 B, PIE i8 bit-exact)",
    ]
    scalar_us = np.array([63.7, 332.1, 792.1, 1059.0, 1687.0])
    pie_us = np.array([17.6, 68.3, 169.7, 183.0, 180.0])
    speedups = scalar_us / pie_us

    fig, ax = plt.subplots(figsize=(9.6, 4.9))
    style_axes(ax)
    y = np.arange(len(kernels))
    h = 0.34

    ax.barh(
        y + h / 2,
        scalar_us,
        height=h,
        color=LIGHT_SLATE,
        edgecolor="#64748B",
        linewidth=0.6,
        label="Pure-Rust Scalar (ScalarAccel)",
        zorder=3,
    )
    ax.barh(
        y - h / 2,
        pie_us,
        height=h,
        color=TEAL,
        edgecolor="#0B6B61",
        linewidth=0.6,
        label="ESP32-S3 128-bit PIE SIMD (PieAccel)",
        zorder=3,
    )

    ax.set_xscale("log")
    ax.set_xlim(8.0, 9800.0)
    ax.set_yticks(y)
    ax.set_yticklabels(kernels, fontsize=8.6, color=INK)
    ax.invert_yaxis()
    ax.set_xlabel(
        "Execution Time on ESP32-S3 @ 240 MHz (microseconds, log scale — lower is faster)"
    )

    for idx, (s_val, p_val, sp) in enumerate(zip(scalar_us, pie_us, speedups, strict=True)):
        ax.text(
            s_val * 1.09,
            idx + h / 2,
            f"{s_val:,.1f} us",
            va="center",
            ha="left",
            fontsize=8.0,
            color=MUTED,
            fontfamily="monospace",
        )
        ax.text(
            p_val * 1.09,
            idx - h / 2,
            f"{p_val:,.1f} us",
            va="center",
            ha="left",
            fontsize=8.2,
            fontweight="bold",
            color=TEAL,
            fontfamily="monospace",
        )
        ax.text(
            8200.0,
            idx,
            f"{sp:.1f}x faster",
            va="center",
            ha="right",
            fontsize=8.2,
            fontweight="bold",
            color=CORAL,
            bbox={
                "boxstyle": "round,pad=0.25,rounding_size=0.15",
                "facecolor": "#FEF2F2",
                "edgecolor": "#FECACA",
                "linewidth": 0.75,
            },
        )

    ax.legend(
        loc="lower left",
        bbox_to_anchor=(0.0, 1.015),
        ncol=2,
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=8.3,
    )
    fig.suptitle(
        "ESP32-S3 On-Silicon DSP Acceleration: Scalar Rust vs. 128-Bit PIE SIMD",
        x=0.04,
        y=0.975,
        ha="left",
        fontsize=12.2,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.922,
        "Measured via 240 MHz CCOUNT in post-refactor release LTO scan_rtsa on ESP32-S3-N8R2",
        ha="left",
        fontsize=8.4,
        color=MUTED,
    )
    fig.text(
        0.04,
        0.02,
        "HW AES-128: 2.42 us/block (0 SW AES syms)  |  "
        "PIE HARQ Chase Combine (2,048 LLRs): 3.1 us  |  80 MS/s RTSA: 14,493 sw/s",
        ha="left",
        fontsize=7.7,
        fontfamily="monospace",
        color=MUTED,
    )

    fig.tight_layout(rect=(0.01, 0.055, 0.99, 0.885))
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_rf_envelope(data: dict[str, Any], out_path: Path) -> None:
    """Render Figure 3: Real 13-tier MCS operating envelope & measured OTA RTT ladder."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 5.1))
    fig.suptitle(
        "sdr-link 13-Tier Operating Envelope & Interoperable Protocol Latency",
        x=0.04,
        y=0.975,
        ha="left",
        fontsize=12.4,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.922,
        "Panel a: real 85-90% PDR AWGN thresholds across all 13 #![no_std] sdr-link tiers  |  "
        "Panel b: measured 2x ESP32-S3-N8R2 live OTA RTTs",
        ha="left",
        fontsize=8.3,
        color=MUTED,
    )

    # --- Panel a: Real 9-Tier MCS Bitrate vs. Measured Operating SNR ---
    style_axes(ax1)
    ax1.axvspan(-20.0, 0.0, color="#EFF6FF", alpha=0.85, zorder=0)
    ax1.axvline(0.0, color=NAVY, linewidth=0.9, linestyle=":", alpha=0.65, zorder=1)
    ax1.text(
        -19.0,
        24_000.0,
        "Sub-noise-floor regime\n(SNR < 0 dB)",
        fontsize=7.6,
        color=NAVY,
        style="italic",
        va="top",
    )

    mcs_pts = data["mcs_envelope"]
    fam_style = {
        "css": (TEAL, "o", "CSS sub-noise (1 MHz + K=7)"),
        "msk": (AMBER, "s", "MSK non-coherent FM"),
        "ofdm": (NAVY, "D", "64-pt OFDM coherent (K=7)"),
    }

    # Connect the Pareto frontier (CSS SF10..SF8 -> MSK-1M FEC -> OFDM QPSK..64QAM).
    pareto = [p for p in mcs_pts if p["family"] in ("css", "ofdm") or p["name"] == "MSK-1M FEC"]
    pareto.sort(key=lambda p: float(p["snr_db"]))
    ax1.plot(
        [float(p["snr_db"]) for p in pareto],
        [float(p["bitrate_kbps"]) for p in pareto],
        color=NAVY,
        linewidth=1.35,
        linestyle="-",
        alpha=0.38,
        zorder=2,
        label="Pareto frontier",
    )

    # Plot each waveform family cleanly for legend grouping.
    for fam, (col, mk, leg) in fam_style.items():
        grp = [p for p in mcs_pts if p["family"] == fam]
        ax1.scatter(
            [float(p["snr_db"]) for p in grp],
            [float(p["bitrate_kbps"]) for p in grp],
            s=62,
            color=col,
            marker=mk,
            edgecolors="#FFFFFF",
            linewidths=0.9,
            zorder=5,
            label=leg,
        )

    # Non-overlapping curated label offsets (in points) for all 13 measured tiers.
    offsets: dict[str, tuple[int, int, str]] = {
        "CSS SF10": (-4, 22, "center"),
        "CSS SF9": (18, -14, "left"),
        "CSS SF8": (-10, 18, "right"),
        "CSS SF7": (20, -10, "left"),
        "CSS SF6": (-12, 18, "right"),
        "CSS SF5": (18, -14, "left"),
        "MSK-1M FEC": (16, -15, "left"),
        "MSK-2M": (16, -18, "left"),
        "MSK-4M": (18, -12, "left"),
        "OFDM-BPSK": (-8, 22, "right"),
        "OFDM-QPSK": (-10, 18, "right"),
        "OFDM-16QAM": (-10, 14, "right"),
        "OFDM-64QAM": (-10, 14, "right"),
    }
    for p in mcs_pts:
        name = str(p["name"])
        snr = float(p["snr_db"])
        br = float(p["bitrate_kbps"])
        col = fam_style[str(p["family"])][0]
        dx, dy, ha = offsets.get(name, (8, 8, "left"))
        br_str = f"{br / 1000.0:.1f} Mbps" if br >= 1000.0 else f"{br:.0f} kbps"
        if br < 50.0:
            br_str = f"{br:.1f} kbps"
        ax1.annotate(
            f"{name}\n{br_str}",
            xy=(snr, br),
            xytext=(dx, dy),
            textcoords="offset points",
            ha=ha,
            va="center",
            fontsize=6.7,
            fontweight="bold",
            color=col,
            arrowprops={"arrowstyle": "->", "color": col, "lw": 0.72, "shrinkB": 5},
            zorder=6,
        )

    ax1.set_yscale("log")
    ax1.set_xlim(-21.5, 24.5)
    ax1.set_ylim(2.2, 42_000.0)
    ax1.set_xlabel("Measured Operating SNR Threshold (dB, post-filter AWGN)")
    ax1.set_ylabel("Net Coded PHY Bitrate (kbps, log scale)")
    ax1.legend(
        loc="upper left",
        bbox_to_anchor=(0.01, 0.85),
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=6.3,
        handletextpad=0.35,
        labelspacing=0.32,
        borderpad=0.35,
    )
    add_panel_title(ax1, "a", "Closed 13-Tier MCS Pareto Frontier (37 dB Span)")
    add_badge(
        ax1,
        "Live 2x ESP32-S3 OTA (post-ref med):\n"
        "MSK-4M 366k (pk 463k) | 64Q 314k (22.3dB)\n"
        "16Q 300k (pk 319k) | CSS SF10 -10.8 dB",
        x=0.98,
        y=0.035,
        ha="right",
        va="bottom",
        fontsize=6.2,
    )

    # --- Panel b: Bidirectional Round-Trip Time (RTT) Ladder ---
    style_axes(ax2)
    protos = [
        "CC2510 TURBO-10M\n(10 Mbps, 1024w*)",
        "CC2510 TURBO-10M\n(10 Mbps, post-ref)",
        "CC2510 TURBO-4M\n(4 Mbps, 98.6% PDR*)",
        "CC2510 TURBO-2M\n(2 Mbps, 98.8% PDR*)",
        "Nordic ESB 1M\n(1,038/s, post-ref)",
        "IEEE 802.15.4 Zigbee\n(250 kbps Imm-ACK*)",
    ]
    min_rtt_us = np.array([315.0, 341.0, 570.0, 816.0, 849.0, 4010.0])
    avg_rtt_us = np.array([315.0, 423.0, 718.0, 943.0, 931.0, 5070.0])
    y = np.arange(len(protos))

    ax2.hlines(y, min_rtt_us, avg_rtt_us, color=NAVY, linewidth=2.6, alpha=0.75, zorder=3)
    ax2.scatter(
        min_rtt_us,
        y,
        s=58,
        color=TEAL,
        edgecolors="#FFFFFF",
        linewidths=0.8,
        zorder=5,
        label="Min RTT (us)",
    )
    ax2.scatter(
        avg_rtt_us,
        y,
        s=50,
        color=CORAL,
        marker="s",
        edgecolors="#FFFFFF",
        linewidths=0.8,
        zorder=5,
        label="Avg / 51B RTT (us)",
    )

    for idx, (mn, av) in enumerate(zip(min_rtt_us, avg_rtt_us, strict=True)):
        label = f"{mn:.0f} us" if mn == av else f"{mn:.0f}-{av:.0f} us"
        ax2.text(
            av * 1.11,
            idx,
            label,
            va="center",
            ha="left",
            fontsize=7.9,
            fontfamily="monospace",
            color=INK,
        )

    ax2.set_xscale("log")
    ax2.set_xlim(220.0, 18000.0)
    ax2.set_yticks(y)
    ax2.set_yticklabels(protos, fontsize=8.0, color=INK)
    ax2.invert_yaxis()
    ax2.set_xlabel("Bidirectional Round-Trip Latency (microseconds, log scale)")
    ax2.legend(
        loc="upper right", frameon=True, facecolor="#FFFFFF", edgecolor=BADGE_EDGE, fontsize=7.8
    )
    add_panel_title(ax2, "b", "Interoperable Protocol RTT Latency Ladder")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.895), w_pad=2.4)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_fec_css_waterfalls(data: dict[str, Any], out_path: Path) -> None:
    """Render Figure 4: Real Monte-Carlo K=7 Viterbi BER and CSS SF8/SF9/SF10 PDR waterfalls."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.9))
    fig.suptitle(
        "Fixed-Point Coding & Spreading Gain: Real Pure-Rust Crate Waterfalls",
        x=0.04,
        y=0.975,
        ha="left",
        fontsize=12.4,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.922,
        "Monte-Carlo AWGN sweeps executed directly on #![no_std] sdr-core K=7 Viterbi "
        "(256,000 bits/pt) and sdr-link CssDeepModem (25 pkts/pt)",
        ha="left",
        fontsize=8.5,
        color=MUTED,
    )

    # --- Panel a: K=7 Viterbi BER vs Eb/N0 ---
    style_axes(ax1)
    fec = data["fec_sweep"]
    ebn0 = np.asarray(fec["ebn0_db"], dtype=float)
    floor_ber = 1.0e-5

    def plot_ber(key: str, label: str, color: str, ls: str, marker: str, lw: float = 1.65) -> None:
        vals = np.asarray(fec[key], dtype=float)
        zero_idx = np.flatnonzero(vals == 0.0)
        end = int(zero_idx[0]) if len(zero_idx) > 0 else len(vals)
        ax1.semilogy(
            ebn0[:end],
            np.maximum(vals[:end], floor_ber),
            label=label,
            color=color,
            linestyle=ls,
            marker=marker,
            markersize=4.0,
            linewidth=lw,
            zorder=4,
        )

    plot_ber("uncoded", "Uncoded BPSK", SLATE, "--", "o", lw=1.4)
    plot_ber("hard_r12", "Hard Viterbi K=7, R=1/2", AMBER, ":", "s", lw=1.5)
    plot_ber("soft_r34", "Soft Viterbi K=7, R=3/4", CORAL, "-.", "^", lw=1.55)
    plot_ber("soft_r23", "Soft Viterbi K=7, R=2/3", NAVY, "-", "D", lw=1.6)
    plot_ber("soft_r12", "Soft Viterbi K=7, R=1/2", TEAL, "-", "o", lw=1.9)

    ax1.axhline(1e-3, color=LIGHT_SLATE, linewidth=0.85, linestyle=":", zorder=1)
    ax1.annotate(
        "",
        xy=(2.5, 1e-3),
        xytext=(4.7, 1e-3),
        arrowprops={"arrowstyle": "<->", "color": TEAL, "lw": 1.25},
        zorder=6,
    )
    ax1.annotate(
        "~2.2 dB soft vs. hard\ncoding gain @ BER $10^{-3}$",
        xy=(4.65, 9.5e-4),
        xytext=(5.15, 3.8e-5),
        ha="left",
        va="center",
        fontsize=7.5,
        fontweight="bold",
        color=TEAL,
        bbox={
            "boxstyle": "round,pad=0.28",
            "facecolor": "#FFFFFF",
            "edgecolor": "#99F6E4",
            "linewidth": 0.8,
        },
        arrowprops={
            "arrowstyle": "->",
            "color": TEAL,
            "lw": 0.95,
            "connectionstyle": "arc3,rad=0.25",
            "shrinkB": 4,
        },
        zorder=7,
    )

    ax1.set_xlim(-1.2, 8.2)
    ax1.set_ylim(1e-5, 0.65)
    ax1.set_xlabel("Bit Energy to Noise Ratio, $E_b/N_0$ (dB)")
    ax1.set_ylabel("Bit Error Rate (BER, log scale)")
    ax1.legend(
        loc="lower left",
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=7.6,
    )
    add_panel_title(ax1, "a", "sdr-core K=7 Viterbi FEC Waterfall (32 B blocks)")

    # --- Panel b: CSS SF8 / SF9 / SF10 Sub-Noise PDR vs SNR ---
    style_axes(ax2)
    css = data["css_sweep"]
    snr = np.asarray(css["snr_db"], dtype=float)
    sf8 = np.asarray(css["sf8_pdr"], dtype=float) * 100.0
    sf9 = np.asarray(css["sf9_pdr"], dtype=float) * 100.0
    sf10 = np.asarray(css["sf10_pdr"], dtype=float) * 100.0

    ax2.axhline(90.0, color=LIGHT_SLATE, linewidth=0.85, linestyle=":", zorder=1)
    ax2.axhline(50.0, color=LIGHT_SLATE, linewidth=0.85, linestyle=":", zorder=1)
    ax2.text(-19.7, 92.0, "90% PDR", fontsize=7.3, color=MUTED)
    ax2.text(-19.7, 52.0, "50% PDR", fontsize=7.3, color=MUTED)

    ax2.plot(
        snr,
        sf10,
        color=TEAL,
        linewidth=2.0,
        marker="o",
        markersize=5.0,
        label="SF10 (M=1,024, 30.1 dB gain)",
        zorder=5,
    )
    ax2.plot(
        snr,
        sf9,
        color=NAVY,
        linewidth=1.8,
        marker="s",
        markersize=4.6,
        label="SF9  (M=512,   27.1 dB gain)",
        zorder=4,
    )
    ax2.plot(
        snr,
        sf8,
        color=CORAL,
        linewidth=1.8,
        marker="^",
        markersize=5.0,
        label="SF8  (M=256,   24.1 dB gain)",
        zorder=4,
    )

    ax2.annotate(
        "",
        xy=(-16.7, 62.0),
        xytext=(-15.2, 62.0),
        arrowprops={"arrowstyle": "<->", "color": INK, "lw": 1.0},
        zorder=6,
    )
    ax2.text(
        -15.95,
        65.5,
        "~3 dB/SF",
        ha="center",
        va="bottom",
        fontsize=7.5,
        fontweight="bold",
        bbox={
            "boxstyle": "round,pad=0.15",
            "facecolor": "#FFFFFF",
            "edgecolor": "none",
            "alpha": 0.85,
        },
        zorder=7,
    )
    ax2.annotate(
        "",
        xy=(-15.5, 35.0),
        xytext=(-12.85, 35.0),
        arrowprops={"arrowstyle": "<->", "color": INK, "lw": 1.0},
        zorder=6,
    )
    ax2.text(
        -14.15,
        38.5,
        "~3 dB/SF",
        ha="center",
        va="bottom",
        fontsize=7.5,
        fontweight="bold",
        bbox={
            "boxstyle": "round,pad=0.15",
            "facecolor": "#FFFFFF",
            "edgecolor": "none",
            "alpha": 0.85,
        },
        zorder=7,
    )

    ax2.set_xlim(-20.3, -8.7)
    ax2.set_ylim(-5.0, 108.0)
    ax2.set_xlabel("Channel AWGN SNR (dB, 1 MHz CSS bandwidth)")
    ax2.set_ylabel("CRC-Valid Packet Delivery Ratio (%)")
    ax2.legend(
        loc="lower right",
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=7.6,
    )
    add_panel_title(ax2, "b", "sdr-link Sub-Noise CSS Sensitivity (16 MS/s -> 1 MS/s)")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.895), w_pad=2.3)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_rf_tuning_map(out_path: Path) -> None:
    """Render Figure 5: ESP32/ESP32-S3 LO divider tuning ranges & verified protocol bands."""
    fig, (ax1, ax2) = plt.subplots(
        2,
        1,
        figsize=(11.2, 5.2),
        gridspec_kw={"height_ratios": [1.35, 1.0]},
    )
    fig.suptitle(
        "RF Synthesizer Coverage, Wideband Filter Span, and Verified Band Map",
        x=0.04,
        y=0.975,
        ha="left",
        fontsize=12.4,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.925,
        "Direct regi2c SDM + 5/6 LO divider (I2C_CKGEN 0x65:0[4]) and wide-open "
        "I2C_BB_FILTER (0x67) passband on ESP32-S3 & classic ESP32",
        ha="left",
        fontsize=8.5,
        color=MUTED,
    )

    # --- Top panel: Full 1,800 - 2,840 MHz tuning coverage ---
    style_axes(ax1)
    ax1.axvspan(2210.0, 2325.0, color="#EFF6FF", alpha=0.85, zorder=0)
    ax1.text(
        2267.5,
        3.58,
        "115 MHz overlap\n(both LO modes)",
        ha="center",
        va="bottom",
        fontsize=7.4,
        color=NAVY,
        style="italic",
    )

    bars = [
        (3.0, 1842.0, 2325.0, TEAL, "ESP32-S3 5/6 LO Divider (381.5 Hz step)"),
        (2.0, 2210.0, 2790.0, NAVY, "ESP32-S3 Normal LO (457.8 Hz step)"),
        (1.0, 1842.0, 2520.0, SLATE, "Classic ESP32-D0WD RX-Only (alt + normal LO)"),
        (0.0, 2406.0, 2476.0, CORAL, "80 MS/s Wide-Open Filter (+/-35 MHz @ 2,441)"),
    ]
    for y_pos, f_lo, f_hi, col, _lbl in bars:
        ax1.barh(
            y_pos,
            f_hi - f_lo,
            left=f_lo,
            height=0.52,
            color=col,
            alpha=0.88,
            edgecolor="#FFFFFF",
            linewidth=0.8,
            zorder=3,
        )
        span_txt = f"{f_lo:.0f}-{f_hi:.0f} MHz"
        if f_hi - f_lo > 260.0:
            ax1.text(
                (f_lo + f_hi) / 2.0,
                y_pos,
                span_txt,
                ha="center",
                va="center",
                fontsize=8.0,
                fontweight="bold",
                color="#FFFFFF",
                zorder=5,
            )
        else:
            ax1.text(
                f_hi + 12.0,
                y_pos,
                "70 MHz single-shot RTSA (14,493 sweeps/s)",
                ha="left",
                va="center",
                fontsize=7.9,
                fontweight="bold",
                color=CORAL,
                zorder=5,
            )

    # Highlight EU DECT and 2.4 GHz ISM bands across the full tuning range.
    ax1.axvspan(1880.0, 1900.0, color="#FEF3C7", alpha=0.85, zorder=1)
    ax1.text(
        1890.0,
        3.58,
        "EU DECT\n1880-1900",
        ha="center",
        va="bottom",
        fontsize=7.4,
        fontweight="bold",
        color=AMBER,
    )
    ax1.axvspan(2400.0, 2483.5, color="#ECFDF5", alpha=0.9, zorder=1)
    ax1.text(
        2441.75,
        3.58,
        "2.4 GHz ISM\n2400-2483.5",
        ha="center",
        va="bottom",
        fontsize=7.4,
        fontweight="bold",
        color=TEAL,
    )

    ax1.set_xlim(1800.0, 2850.0)
    ax1.set_ylim(-0.55, 4.15)
    ax1.set_yticks([b[0] for b in bars])
    ax1.set_yticklabels([b[4] for b in bars], fontsize=8.2, color=INK)
    ax1.set_xlabel("RF Frequency (MHz)")
    add_panel_title(ax1, "a", "Synthesizer & Front-End Hardware Coverage (1,800-2,850 MHz)")

    # --- Bottom panel: Zoom into 2.4 GHz ISM verified protocols ---
    style_axes(ax2)
    ax2.axvspan(2406.0, 2476.0, color="#FEF2F2", alpha=0.55, zorder=0)
    ax2.text(
        2441.0,
        2.82,
        "Single-shot 80 MS/s RTSA window (LO = 2,441 MHz, 0 PLL hops)",
        ha="center",
        va="center",
        fontsize=7.6,
        color=CORAL,
        style="italic",
    )

    ism_bands = [
        (1.65, 2402.0, 2480.0, NAVY, "sdr-link MCS 0-7 + CSA / CC2510 (250k-10M) / ESB 1M"),
        (0.85, 2405.0, 2480.0, TEAL, "IEEE 802.15.4 Zigbee / Thread (ch 11-26, 250 kbps DSSS)"),
        (0.05, 2470.0, 2480.0, AMBER, "Zero-hop 4-Proto FDM @ 2,475 MHz"),
    ]
    for y_pos, f0, f1, col, txt in ism_bands:
        ax2.barh(
            y_pos,
            f1 - f0,
            left=f0,
            height=0.48,
            color=col,
            alpha=0.86,
            edgecolor="#FFFFFF",
            linewidth=0.7,
            zorder=3,
        )
        if f1 - f0 > 20.0:
            ax2.text(
                (f0 + f1) / 2.0,
                y_pos,
                txt,
                ha="center",
                va="center",
                fontsize=7.9,
                fontweight="bold",
                color="#FFFFFF",
                zorder=5,
            )
        else:
            ax2.text(
                f0 - 1.5,
                y_pos,
                txt,
                ha="right",
                va="center",
                fontsize=7.9,
                fontweight="bold",
                color=AMBER,
                zorder=5,
            )

    # Pin BLE Advertising channels 37, 38, 39 as crisp vertical markers.
    for ch_f, ch_lbl in [(2402.0, "BLE ch37"), (2426.0, "BLE ch38"), (2480.0, "BLE ch39")]:
        ax2.axvline(ch_f, color=CORAL, linewidth=1.1, linestyle="--", alpha=0.8, zorder=4)
        ax2.text(
            ch_f,
            2.15,
            ch_lbl,
            ha="center",
            va="bottom",
            fontsize=7.4,
            fontweight="bold",
            color=CORAL,
            bbox={
                "boxstyle": "round,pad=0.18",
                "facecolor": "#FFFFFF",
                "edgecolor": "#FECACA",
                "linewidth": 0.6,
            },
        )

    ax2.set_xlim(2396.0, 2488.0)
    ax2.set_ylim(-0.4, 3.12)
    ax2.set_yticks([])
    ax2.set_xlabel("2.4 GHz ISM Band Detail (MHz)")
    add_panel_title(ax2, "b", "Verified 2.4 GHz ISM Protocol Footprint (All Live OTA on ESP32-S3)")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.90), h_pad=1.6)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_sram_dma_map(out_path: Path) -> None:
    """Render Figure 6: ESP32-S3 DRAM/DMA bank map & post-refactor ELF .bss headroom."""
    fig, (ax_mem, ax_bss) = plt.subplots(
        1,
        2,
        figsize=(11.4, 6.2),
        gridspec_kw={"width_ratios": [1.0, 2.15]},
    )
    fig.suptitle(
        "ESP32-S3 Internal SRAM Architecture & Post-Refactor ELF .bss Headroom",
        x=0.04,
        y=0.975,
        ha="left",
        fontsize=12.4,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.932,
        "Verified via xtensa-esp32s3-elf-nm on all 20 release LTO ELFs "
        "(cargo xtask build all --tx) — 0 software AES symbols linked",
        ha="left",
        fontsize=8.5,
        color=MUTED,
    )

    # --- Panel a: Architectural DRAM & IQ DMA Bank Map ---
    ax_mem.set_facecolor("#FFFFFF")
    for sp in ax_mem.spines.values():
        sp.set_visible(False)
    ax_mem.set_xticks([])
    ax_mem.set_yticks([])
    ax_mem.set_xlim(0.0, 10.0)
    ax_mem.set_ylim(0.0, 10.4)

    regions = [
        (0.4, 3.6, "#DBEAFE", NAVY, "Static .data + .bss\n(Boot-checked <= BANK0)", "0x3FC8_8000"),
        (
            4.1,
            2.0,
            "#CCFBF1",
            TEAL,
            "IQ DMA BANK 0 (64 KiB)\n16,384 packed iq10 words",
            "0x3FCB_0000",
        ),
        (
            6.2,
            2.0,
            "#E0E7FF",
            "#3730A3",
            "IQ DMA BANK 1 (64 KiB)\nPing-pong RX / DAC TX",
            "0x3FCC_0000",
        ),
        (
            8.3,
            1.8,
            "#FEE2E2",
            CORAL,
            "CPU0 Stack (esp-hal)\nGrows downward — NO DMA",
            "0x3FCD_0000+",
        ),
    ]
    for y0, height, bg, edge, title, addr in regions:
        rect = patches.FancyBboxPatch(
            (3.45, y0),
            6.25,
            height,
            boxstyle="round,pad=0.06,rounding_size=0.18",
            facecolor=bg,
            edgecolor=edge,
            linewidth=1.3,
        )
        ax_mem.add_patch(rect)
        ax_mem.text(
            6.575,
            y0 + height / 2.0,
            title,
            ha="center",
            va="center",
            fontsize=8.0,
            fontweight="bold",
            color=INK,
        )
        ax_mem.text(
            3.25,
            y0 + 0.12,
            addr,
            ha="right",
            va="bottom",
            fontsize=7.5,
            fontfamily="monospace",
            color=MUTED,
        )

    ax_mem.axhline(4.05, xmin=0.34, xmax=0.97, color=CORAL, linewidth=1.6, linestyle="--", zorder=5)
    ax_mem.text(
        6.575,
        4.05,
        " _bss_end <= 0x3FCB_0000 ",
        ha="center",
        va="center",
        fontsize=7.0,
        fontfamily="monospace",
        fontweight="bold",
        color=CORAL,
        bbox={
            "boxstyle": "round,pad=0.15",
            "facecolor": "#FFFFFF",
            "edgecolor": "#FECACA",
            "linewidth": 0.7,
        },
        zorder=6,
    )
    add_panel_title(ax_mem, "a", "ESP32-S3 DRAM & IQ DMA Map")

    # --- Panel b: Post-Refactor ELF .bss Usage vs BANK0 (all 20 S3 ELFs) ---
    style_axes(ax_bss)
    # Exact post-refactor values from docs/BENCHMARKS.md Section 7 (BANK0 = 0x3FCB_0000,
    # DRAM static base = 0x3FC8_8000 -> total budget below BANK0 = 160 KiB = 163,840 B).
    bank0_budget_kib = 160.0
    elf_headroom_b = [
        ("ofdm_turbo_tx", 462),
        ("ofdm_turbo_rx", 898),
        ("link_node", 1_982),
        ("link_peer", 2_062),
        ("css_deep_rx", 2_574),
        ("multich_rx", 3_330),
        ("multich_tx", 7_778),
        ("bridge", 13_678),
        ("cc2510_rx", 19_714),
        ("ble_sniffer", 77_122),
        ("esb_ptx", 109_958),
        ("esb_prx", 110_058),
        ("cc2510_ping / pong", 117_086),
        ("scan_rtsa", 119_774),
        ("radar_resp", 125_706),
        ("radar_init", 134_162),
        ("cc2510_tx", 138_202),
        ("zigbee_peer", 139_970),
        ("css_deep_tx", 141_574),
    ]
    names = [e[0] for e in elf_headroom_b]
    free_kib = np.array([e[1] / 1024.0 for e in elf_headroom_b])
    used_kib = bank0_budget_kib - free_kib
    colors = [CORAL if f < 5.0 else (AMBER if f < 25.0 else TEAL) for f in free_kib]
    y = np.arange(len(names))

    ax_bss.barh(y, used_kib, height=0.68, color=colors, alpha=0.86, edgecolor="#FFFFFF", zorder=3)
    ax_bss.axvline(bank0_budget_kib, color=CORAL, linewidth=1.6, linestyle="--", zorder=5)
    ax_bss.text(
        bank0_budget_kib + 1.8,
        len(names) - 1.2,
        "BANK0 wall\n0x3FCB_0000\n(160 KiB)",
        ha="left",
        va="bottom",
        fontsize=7.6,
        fontweight="bold",
        color=CORAL,
    )

    for idx, (u, f) in enumerate(zip(used_kib, free_kib, strict=True)):
        label = f"+{f:.1f} KiB free"
        if u > 135.0:
            ax_bss.text(
                u - 2.0,
                idx,
                label,
                va="center",
                ha="right",
                fontsize=7.3,
                fontfamily="monospace",
                fontweight="bold",
                color="#FFFFFF",
                zorder=6,
            )
        else:
            ax_bss.text(
                u + 2.0,
                idx,
                label,
                va="center",
                ha="left",
                fontsize=7.3,
                fontfamily="monospace",
                color=INK,
                zorder=6,
            )

    ax_bss.set_xlim(0.0, 186.0)
    ax_bss.set_yticks(y)
    ax_bss.set_yticklabels(names, fontsize=7.9, fontfamily="monospace", color=INK)
    ax_bss.invert_yaxis()
    ax_bss.set_xlabel("Static SRAM Used Below BANK0 (KiB from 0x3FC8_8000)")
    add_panel_title(ax_bss, "b", "Post-Refactor Static .bss Usage Across ESP32-S3 ELFs")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.91), w_pad=1.8)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def main() -> int:
    """Parse CLI args and render all six scientific figures."""
    parser = argparse.ArgumentParser(description="Render esp32-sdr-rs scientific RF figures.")
    parser.add_argument("--data", type=Path, required=True, help="Path to demo_data.json")
    parser.add_argument(
        "--ota-data",
        type=Path,
        default=None,
        help="Optional live 2x ESP32-S3 OTA JSON for Figure 1 (waveforms_4panel.png)",
    )
    parser.add_argument("--out-dir", type=Path, required=True, help="Output directory for PNGs")
    args = parser.parse_args()

    data: dict[str, Any] = json.loads(args.data.read_text(encoding="utf-8"))
    ota_data: dict[str, Any] | None = (
        json.loads(args.ota_data.read_text(encoding="utf-8"))
        if args.ota_data is not None
        else None
    )
    args.out_dir.mkdir(parents=True, exist_ok=True)
    configure_style()

    p1 = args.out_dir / "waveforms_4panel.png"
    p2 = args.out_dir / "dsp_speedup.png"
    p3 = args.out_dir / "rf_envelope.png"
    p4 = args.out_dir / "fec_css_waterfalls.png"
    p5 = args.out_dir / "rf_tuning_map.png"
    p6 = args.out_dir / "sram_dma_map.png"
    plot_waveforms_4panel(data, p1, ota_data=ota_data)
    plot_dsp_speedup(p2)
    plot_rf_envelope(data, p3)
    plot_fec_css_waterfalls(data, p4)
    plot_rf_tuning_map(p5)
    plot_sram_dma_map(p6)
    rendered = ", ".join(p.name for p in (p1, p2, p3, p4, p5, p6))
    print(f"Rendered: {rendered} -> {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
