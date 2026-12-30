#!/usr/bin/env python3
"""Generate clean scientific-paper RF & DSP figures for esp32-sdr-rs.

Reads real waveform/constellation/spectrum/CIR arrays exported by `cargo xtask demo`
(`target/demo_data.json`) alongside verified silicon benchmark tables and renders
ten publication-grade 300 DPI PNG figures in `docs/plots/`:

  1. `waveforms_4panel.png`  — 2x2 real-crate signal gallery (OFDM 64-QAM, CSS SF10,
                               4-protocol FDM, Zadoff-Chu ZC-256 Radar CIR)
  2. `dsp_speedup.png`       — ESP32-S3 240 MHz Scalar vs. 128-bit PIE SIMD timings
  3. `rf_envelope.png`       — Link goodput vs. SNR envelope & before/after RTT ladder
  4. `fec_css_waterfalls.png`— K=7 Viterbi BER & CSS SF8/9/10 AWGN waterfalls
  5. `rf_tuning_map.png`     — RF synthesizer LO coverage & 2.4 GHz ISM band map
  6. `sram_dma_map.png`      — ESP32-S3 DRAM/DMA bank map & all 25 S3 ELF .bss headroom
  7. `ota_before_after.png`  — Head-to-head live silicon before vs. after comparison
  8. `sdr_link_adaptive.png` — sdr-link negotiated MCS/CSA trajectory & SACK goodput
  9. `nic_benchmarks.png`    — Bare-metal MAC/LL driverless NIC goodput & RTT (wifi_ncm & ble_ncm)
 10. `stack_architecture.png`— Stock ESP-IDF/vendor SDK vs. esp32-sdr-rs bare-metal stack diagram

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
            "#![no_std] firmware with PIE SIMD & HW AES-128-CCM",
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
        "Measured via 240 MHz CCOUNT in release LTO scan_rtsa on ESP32-S3-N8R2",
        ha="left",
        fontsize=8.4,
        color=MUTED,
    )
    fig.text(
        0.04,
        0.02,
        "HW AES-128: 2.42 us/block (0 SW AES syms)  |  "
        "PIE HARQ Chase Combine (2,048 LLRs): 3.0 us  |  80 MS/s RTSA: 15,006 sw/s",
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
        "Live 2x ESP32-S3 OTA (current):\n"
        "MSK-4M up to 636k | 64Q up to 444k\n"
        "SAR NIC 359-389k | SF10 -17.2 dB",
        x=0.98,
        y=0.035,
        ha="right",
        va="bottom",
        fontsize=6.2,
    )

    # --- Panel b: Bidirectional RTT Latency Ladder (Before vs. After in same graph) ---
    style_axes(ax2)
    # Rows: (label, before_range_or_None, after_range, after_note)
    rtt_rows: list[tuple[str, tuple[float, float] | None, tuple[float, float], str]] = [
        (
            "CC2510 TURBO-10M\n(10 Mbps, native 40M)",
            (342.0, 417.0),
            (291.0, 328.0),
            "291-328 us (2,514/s)",
        ),
        (
            "CC2510 TURBO-4M\n(4 Mbps, 98.6% PDR*)",
            None,
            (570.0, 718.0),
            "570-718 us*",
        ),
        (
            "CC2510 TURBO-2M\n(2 Mbps, 98.8% PDR*)",
            None,
            (816.0, 943.0),
            "816-943 us*",
        ),
        (
            "Nordic ESB 1M\n(1,039-1,105/s, 99.3-99.9%)",
            (849.0, 925.0),
            (836.0, 933.0),
            "836-933 us (HEAD: 1,044/s)",
        ),
        (
            "IEEE 802.15.4 Zigbee\n(22-127 B, 100% ACK)",
            (3220.0, 4580.0),
            (2560.0, 5950.0),
            "2.56-5.95 ms (full MTU)",
        ),
    ]
    y = np.arange(len(rtt_rows), dtype=float)
    before_labeled = False
    after_labeled = False

    for idx, (_lbl, before_rng, after_rng, after_note) in enumerate(rtt_rows):
        if before_rng is not None:
            y_bef = float(idx) - 0.16
            y_aft = float(idx) + 0.16
            b_mn, b_av = before_rng
            ax2.hlines(
                y_bef,
                b_mn,
                b_av,
                color=SLATE,
                linewidth=1.8,
                linestyle="--",
                alpha=0.75,
                zorder=2,
            )
            ax2.scatter(
                [b_mn, b_av],
                [y_bef, y_bef],
                s=34,
                facecolors="#FFFFFF",
                edgecolors=SLATE,
                linewidths=1.2,
                zorder=4,
                label="Before (ea9a2e0)" if not before_labeled else None,
            )
            before_labeled = True
            bef_txt = (
                f"{b_mn / 1000.0:.2f}-{b_av / 1000.0:.2f} ms (22-51 B)"
                if b_av >= 2000.0
                else f"{b_mn:.0f}-{b_av:.0f} us"
            )
            ax2.text(
                b_av * 1.11,
                y_bef,
                bef_txt,
                va="center",
                ha="left",
                fontsize=7.1,
                fontfamily="monospace",
                color=SLATE,
            )
        else:
            y_aft = float(idx)

        a_mn, a_av = after_rng
        ax2.hlines(y_aft, a_mn, a_av, color=NAVY, linewidth=2.6, alpha=0.82, zorder=3)
        ax2.scatter(
            [a_mn],
            [y_aft],
            s=54,
            color=TEAL,
            edgecolors="#FFFFFF",
            linewidths=0.8,
            zorder=5,
            label="After: Min RTT" if not after_labeled else None,
        )
        ax2.scatter(
            [a_av],
            [y_aft],
            s=46,
            color=CORAL,
            marker="s",
            edgecolors="#FFFFFF",
            linewidths=0.8,
            zorder=5,
            label="After: Avg / Max-MTU" if not after_labeled else None,
        )
        after_labeled = True
        ax2.text(
            a_av * 1.11,
            y_aft,
            after_note,
            va="center",
            ha="left",
            fontsize=7.5,
            fontweight="bold",
            fontfamily="monospace",
            color=INK,
        )

    ax2.set_xscale("log")
    ax2.set_xlim(210.0, 46000.0)
    ax2.set_yticks(y)
    ax2.set_yticklabels([r[0] for r in rtt_rows], fontsize=7.8, color=INK)
    ax2.invert_yaxis()
    ax2.set_xlabel("Bidirectional Round-Trip Latency (microseconds, log scale)")
    ax2.legend(
        loc="upper right",
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=7.2,
    )
    add_panel_title(ax2, "b", "Protocol RTT Latency Ladder (Before vs. After)")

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
        figsize=(11.2, 5.8),
        gridspec_kw={"height_ratios": [1.15, 1.3]},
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
                "70 MHz single-shot RTSA (15,006 sweeps/s)",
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
        4.75,
        "Single-shot 80 MS/s RTSA window (LO = 2,441 MHz, 0 PLL hops)",
        ha="center",
        va="center",
        fontsize=7.4,
        color=CORAL,
        style="italic",
    )

    ism_bands = [
        (
            3.05,
            2412.0,
            2472.0,
            "#1D4ED8",
            "Bare-metal 802.11g/n MAC (wifi_ncm / wifi_monitor, ch 1-13)",
        ),
        (
            2.30,
            2404.0,
            2478.0,
            "#7C3AED",
            "Bare-metal RW-BLE 37-ch CSA #2 (ble_ncm: 1M / 2M / Coded S2 / S8)",
        ),
        (1.55, 2402.0, 2480.0, NAVY, "sdr-link MCS 0-7 + CSA / CC2510 (250k-10M) / ESB 1M"),
        (0.80, 2405.0, 2480.0, TEAL, "IEEE 802.15.4 Zigbee / Thread (ch 11-26, 250 kbps DSSS)"),
        (0.05, 2470.0, 2480.0, AMBER, "Zero-hop 4-Proto FDM @ 2,475 MHz"),
    ]
    for y_pos, f0, f1, col, txt in ism_bands:
        ax2.barh(
            y_pos,
            f1 - f0,
            left=f0,
            height=0.52,
            color=col,
            alpha=0.88,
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
                fontsize=7.3,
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
                fontsize=7.4,
                fontweight="bold",
                color=AMBER,
                zorder=5,
            )

    # Pin BLE Advertising channels 37, 38, 39 as crisp vertical markers.
    for ch_f, ch_lbl in [(2402.0, "BLE ch37"), (2426.0, "BLE ch38"), (2480.0, "BLE ch39")]:
        ax2.axvline(ch_f, color=CORAL, linewidth=1.0, linestyle="--", alpha=0.75, zorder=4)
        ax2.text(
            ch_f,
            3.56,
            ch_lbl,
            ha="center",
            va="bottom",
            fontsize=7.2,
            fontweight="bold",
            color=CORAL,
            bbox={
                "boxstyle": "round,pad=0.16",
                "facecolor": "#FFFFFF",
                "edgecolor": "#FECACA",
                "linewidth": 0.6,
            },
        )

    ax2.set_xlim(2396.0, 2488.0)
    ax2.set_ylim(-0.4, 5.15)
    ax2.set_yticks([])
    ax2.set_xlabel("2.4 GHz ISM Band Detail (MHz)")
    add_panel_title(ax2, "b", "Verified 2.4 GHz ISM Protocol Footprint (All Live OTA on ESP32-S3)")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.90), h_pad=1.6)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_sram_dma_map(out_path: Path) -> None:
    """Render Figure 6: ESP32-S3 DRAM/DMA bank map & all 25 release LTO ELF .bss headroom."""
    fig, (ax_mem, ax_bss) = plt.subplots(
        1,
        2,
        figsize=(11.6, 7.2),
        gridspec_kw={"width_ratios": [1.0, 2.2]},
    )
    fig.suptitle(
        "ESP32-S3 Internal SRAM Architecture & Release ELF .bss Headroom",
        x=0.04,
        y=0.978,
        ha="left",
        fontsize=12.4,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.942,
        "Verified via xtensa-esp32s3-elf-nm on all 25 ESP32-S3 release LTO ELFs "
        "(incl. wifi_ncm, ble_ncm, link_modem, wifi_monitor, otg_sdr) — 0 software AES symbols",
        ha="left",
        fontsize=8.3,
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

    # --- Panel b: Static .bss Usage Across All 25 ESP32-S3 Release LTO ELFs ---
    style_axes(ax_bss)
    # Exact values from docs/BENCHMARKS.md Section 7 (BANK0 = 0x3FCB_0000,
    # DRAM static base = 0x3FC8_8000 -> total budget below BANK0 = 160 KiB = 163,840 B).
    # Tuple: (binary, current_free_bytes, baseline_ea9a2e0_free_bytes_or_None_for_new)
    bank0_budget_kib = 160.0
    elf_headroom_b: list[tuple[str, int, int | None]] = [
        ("multich_rx", 582, 3_330),
        ("link_modem (+ncm)", 3_102, None),
        ("ofdm_turbo_tx", 8_738, 462),
        ("ofdm_turbo_rx", 13_498, 898),
        ("link_node", 16_558, 1_982),
        ("link_peer", 16_638, 2_062),
        ("cc2510_rx", 16_838, 19_714),
        ("bridge", 20_326, 13_678),
        ("wifi_ncm (+ncm)", 36_498, None),
        ("multich_tx", 42_702, 7_778),
        ("ble_ncm (+ncm)", 46_058, None),
        ("css_deep_rx", 46_966, 2_574),
        ("wifi_monitor (+otg)", 55_678, None),
        ("ble_sniffer", 75_170, 77_122),
        ("otg_sdr (+otg)", 102_686, None),
        ("esb_ptx", 108_146, 109_958),
        ("esb_prx", 108_246, 110_058),
        ("scan_rtsa", 114_182, 119_774),
        ("cc2510_ping / pong", 122_594, 117_086),
        ("radar_resp", 123_890, 125_706),
        ("radar_init", 132_394, 134_162),
        ("cc2510_tx", 136_410, 138_202),
        ("zigbee_peer", 138_034, 139_970),
        ("css_deep_tx", 139_646, 141_574),
    ]
    names = [e[0] for e in elf_headroom_b]
    is_new = [e[2] is None for e in elf_headroom_b]
    free_kib = np.array([e[1] / 1024.0 for e in elf_headroom_b])
    base_free_kib = np.array([(e[1] if e[2] is None else e[2]) / 1024.0 for e in elf_headroom_b])
    used_kib = bank0_budget_kib - free_kib
    base_used_kib = bank0_budget_kib - base_free_kib
    delta_free_kib = free_kib - base_free_kib
    reclaimed_kib = np.maximum(delta_free_kib, 0.0)
    added_kib = np.maximum(-delta_free_kib, 0.0)
    shared_used_kib = np.minimum(used_kib, base_used_kib)
    colors = [
        NAVY if nw else (CORAL if f < 5.0 else (AMBER if f < 25.0 else TEAL))
        for f, nw in zip(free_kib, is_new, strict=True)
    ]
    y = np.arange(len(names))

    ax_bss.barh(
        y,
        shared_used_kib,
        height=0.68,
        color=colors,
        alpha=0.88,
        edgecolor="#FFFFFF",
        zorder=3,
    )
    ax_bss.barh(
        y,
        added_kib,
        left=shared_used_kib,
        height=0.68,
        color="#FCA5A5",
        alpha=0.95,
        edgecolor=CORAL,
        linewidth=0.75,
        hatch="\\\\\\",
        zorder=4,
    )
    ax_bss.barh(
        y,
        reclaimed_kib,
        left=used_kib,
        height=0.68,
        color="#CBD5E1",
        alpha=0.65,
        edgecolor=SLATE,
        linewidth=0.7,
        hatch="///",
        zorder=2,
    )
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

    for idx, (u, f, d_free, rec, nw) in enumerate(
        zip(used_kib, free_kib, delta_free_kib, reclaimed_kib, is_new, strict=True)
    ):
        delta_str = " (new)" if nw else (f" ({d_free:+.1f})" if abs(d_free) >= 1.0 else "")
        label = f"+{f:.1f} KiB{delta_str}"
        if u > 105.0:
            ax_bss.text(
                min(u, base_used_kib[idx]) - 2.0,
                idx,
                label,
                va="center",
                ha="right",
                fontsize=6.7,
                fontfamily="monospace",
                fontweight="bold",
                color="#FFFFFF",
                zorder=6,
            )
        else:
            x_lbl = (u + rec + 2.0) if rec >= 1.0 else (u + 2.0)
            ax_bss.text(
                x_lbl,
                idx,
                label,
                va="center",
                ha="left",
                fontsize=6.7,
                fontfamily="monospace",
                fontweight="bold" if (nw or abs(d_free) >= 1.0) else "normal",
                color=NAVY if nw else (CORAL if d_free <= -1.0 else INK),
                zorder=6,
            )

    ax_bss.set_xlim(0.0, 192.0)
    ax_bss.set_yticks(y)
    ax_bss.set_yticklabels(names, fontsize=7.4, fontfamily="monospace", color=INK)
    ax_bss.invert_yaxis()
    ax_bss.set_xlabel("Static SRAM Used Below BANK0 (KiB from 0x3FC8_8000)")
    legend_handles = [
        patches.Patch(facecolor=TEAL, edgecolor="#FFFFFF", label="Existing S3 ELF .bss"),
        patches.Patch(facecolor=NAVY, edgecolor="#FFFFFF", label="New NIC / OTG S3 ELF"),
        patches.Patch(
            facecolor="#CBD5E1",
            edgecolor=SLATE,
            hatch="///",
            alpha=0.75,
            label="Reclaimed vs. ea9a2e0 (+KiB)",
        ),
        patches.Patch(
            facecolor="#FCA5A5",
            edgecolor=CORAL,
            hatch="\\\\\\",
            alpha=0.95,
            label="Added vs. ea9a2e0 (-KiB)",
        ),
    ]
    ax_bss.legend(
        handles=legend_handles,
        loc="lower right",
        bbox_to_anchor=(0.99, 0.23),
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=7.1,
    )
    add_panel_title(ax_bss, "b", "Static .bss Usage vs. BANK0 (Before ea9a2e0 vs. After)")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.91), w_pad=1.8)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_ota_before_after(out_path: Path) -> None:
    """Render Figure 7: Head-to-head live silicon Before (ea9a2e0) vs. After comparison."""
    fig, axes = plt.subplots(2, 2, figsize=(12.4, 8.2))
    fig.suptitle(
        "Live Silicon Verification: Baseline (ea9a2e0) vs. Current Build",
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
        "Head-to-head measurements on ESP32-S3-N8R2 and classic ESP32-D0WD silicon "
        "(native 40 MS/s RX, whole-lap CCOUNT overruns, non-inverted 0..82 gain)",
        ha="left",
        fontsize=8.6,
        color=MUTED,
    )

    # --- Panel a: Live Throughput & Frame-Rate Speedups (Before vs. After) ---
    ax = axes[0, 0]
    style_axes(ax)
    tp_rows = [
        ("CSS SF10\n(fps)", 2.5, 11.4),
        ("link SACK 64Q\n(kbps)", 35.0, 86.4),
        ("link SACK 16Q\n(kbps)", 44.0, 88.8),
        ("TURBO-10M\n(RTT/s)", 1293.0, 2514.0),
        ("OFDM-64Q Turbo\n(kbps)", 314.0, 369.0),
        ("Nordic ESB\n(ack/s, HEAD)", 1051.0, 1044.0),
        ("RTSA 80M\n(sw/s)", 14493.0, 15006.0),
    ]
    y = np.arange(len(tp_rows))
    h = 0.36
    ratios = np.array([aft / bef for _, bef, aft in tp_rows])
    ax.barh(
        y + h / 2,
        np.ones(len(tp_rows)),
        height=h,
        color=LIGHT_SLATE,
        edgecolor=SLATE,
        linewidth=0.6,
        label="Before (ea9a2e0 = 1.0x)",
        zorder=3,
    )
    tp_cols = [SLATE if r < 1.0 else TEAL for r in ratios]
    ax.barh(
        y - h / 2,
        ratios,
        height=h,
        color=tp_cols,
        edgecolor="#0F172A",
        linewidth=0.55,
        label="After (current build)",
        zorder=3,
    )
    ax.axvline(1.0, color=SLATE, linewidth=0.9, linestyle=":", zorder=2)
    for idx, ((_lbl, bef, aft), r, col) in enumerate(zip(tp_rows, ratios, tp_cols, strict=True)):
        b_s = f"{bef:.1f}" if bef < 10 else f"{bef:,.0f}"
        a_s = f"{aft:.1f}" if aft < 20 else f"{aft:,.0f}"
        suffix = " [flat]" if r < 1.0 else ""
        ax.text(
            r + 0.08,
            idx - h / 2,
            f"{r:.2f}x ({b_s} -> {a_s}){suffix}",
            va="center",
            ha="left",
            fontsize=7.5,
            fontweight="bold",
            fontfamily="monospace",
            color=col,
        )
    ax.set_xlim(0.0, 6.7)
    ax.set_yticks(y)
    ax.set_yticklabels([r[0] for r in tp_rows], fontsize=7.8, color=INK)
    ax.invert_yaxis()
    ax.set_xlabel("Relative Throughput / Rate vs. ea9a2e0 (higher is better)")
    ax.legend(
        loc="lower right", frameon=True, facecolor="#FFFFFF", edgecolor=BADGE_EDGE, fontsize=7.4
    )
    add_panel_title(ax, "a", "Live Throughput & Frame-Rate Speedups")

    # --- Panel b: Packet Delivery / ACK Rate (Before vs. After, incl. paired A/B dips) ---
    ax = axes[0, 1]
    style_axes(ax)
    # Pooled ea9a2e0 baselines (510 frames/tier) vs. post-fix HEAD (390-420 frames/tier).
    pdr_rows = [
        ("Zigbee 111-127 B", 0.0, 100.0, False),
        ("FDM BLE ch39", 19.3, 99.3, False),
        ("FDM Zigbee ch25", 32.1, 98.5, False),
        ("FDM CC2510", 88.9, 99.5, False),
        ("link CSS-SF7 (A/B)", 32.0, 80.0, False),
        ("TURBO-10M PDR", 77.7, 95.1, False),
        ("Nordic ESB ACK", 99.8, 99.9, False),
        ("link OFDM-QPSK", 84.1, 87.2, False),
        ("link OFDM-16Q", 82.2, 83.8, False),
        ("link OFDM-64Q", 75.7, 74.3, True),
        ("link CSS-SF8", 32.5, 26.9, True),
    ]
    y = np.arange(len(pdr_rows))
    h = 0.37
    ax.barh(
        y + h / 2,
        [r[1] for r in pdr_rows],
        height=h,
        color=LIGHT_SLATE,
        edgecolor=SLATE,
        linewidth=0.55,
        label="Before (ea9a2e0)",
        zorder=3,
    )
    aft_cols = [AMBER if r[3] else TEAL for r in pdr_rows]
    ax.barh(
        y - h / 2,
        [r[2] for r in pdr_rows],
        height=h,
        color=aft_cols,
        edgecolor="#0F172A",
        linewidth=0.4,
        label="After (amber = variance)",
        zorder=3,
    )
    for idx, (_lbl, bef, aft, is_dip) in enumerate(pdr_rows):
        txt = f"{aft:.1f}% ({aft - bef:+.1f}pp)"
        col = AMBER if is_dip else TEAL
        ax.text(
            aft + 1.8,
            idx - h / 2,
            txt,
            va="center",
            ha="left",
            fontsize=6.9,
            fontweight="bold",
            fontfamily="monospace",
            color=col,
        )
        if bef == 0.0:
            ax.text(
                1.8,
                idx + h / 2,
                "0.0% (cliff)",
                va="center",
                ha="left",
                fontsize=6.7,
                fontfamily="monospace",
                color=CORAL,
            )
    ax.set_xlim(0.0, 152.0)
    ax.set_yticks(y)
    ax.set_yticklabels([r[0] for r in pdr_rows], fontsize=7.2, color=INK)
    ax.invert_yaxis()
    ax.set_xlabel("Packet Delivery / ACK Rate (%)")
    ax.legend(
        loc="lower right", frameon=True, facecolor="#FFFFFF", edgecolor=BADGE_EDGE, fontsize=6.9
    )
    add_panel_title(ax, "b", "Packet Delivery Rate (Before vs. After)")

    # --- Panel c: Stall, Drop & Latency Reductions (Before = 100% vs. After Residual) ---
    ax = axes[1, 0]
    style_axes(ax)
    red_rows = [
        ("CSS SF10 qdrop\n(Core 1 stalls)", 0.0, "29,286 -> 0 (-100%)", TEAL),
        ("ESP32 DECT\nSPSC drops/10s", 0.0, "19 -> 0 (-100%)", TEAL),
        ("TURBO-10M\navg RTT (us)", 78.7, "417 -> 328 us (-21%)", NAVY),
        ("TURBO-10M\nmin RTT (us)", 85.1, "342 -> 291 us (-15%)", NAVY),
    ]
    y = np.arange(len(red_rows))
    h = 0.36
    ax.barh(
        y + h / 2,
        np.full(len(red_rows), 100.0),
        height=h,
        color=LIGHT_SLATE,
        edgecolor=SLATE,
        linewidth=0.6,
        label="Before (ea9a2e0 = 100%)",
        zorder=3,
    )
    ax.barh(
        y - h / 2,
        [r[1] for r in red_rows],
        height=h,
        color=[r[3] for r in red_rows],
        edgecolor="#0F172A",
        linewidth=0.45,
        label="After (lower = better)",
        zorder=3,
    )
    ax.axvline(100.0, color=SLATE, linewidth=0.9, linestyle=":", zorder=2)
    for idx, (_lbl, aft_pct, note, col) in enumerate(red_rows):
        ax.text(
            max(aft_pct, 2.0) + 2.2,
            idx - h / 2,
            note,
            va="center",
            ha="left",
            fontsize=7.3,
            fontweight="bold",
            fontfamily="monospace",
            color=col,
        )
    ax.set_xlim(0.0, 178.0)
    ax.set_yticks(y)
    ax.set_yticklabels([r[0] for r in red_rows], fontsize=7.6, color=INK)
    ax.invert_yaxis()
    ax.set_xlabel("Residual vs. Baseline (%, lower is better)")
    ax.legend(
        loc="upper right", frameon=True, facecolor="#FFFFFF", edgecolor=BADGE_EDGE, fontsize=7.2
    )
    add_badge(
        ax,
        "CSS SF10 prod. floor:\n-16.8 -> -17.2 dB (-0.4 dB)\namp=1: 2/4 -> 32-44 OK",
        x=0.98,
        y=0.76,
        ha="right",
        va="top",
        fontsize=6.7,
    )
    add_panel_title(ax, "c", "Stall, Drop & Latency Reductions")

    # --- Panel d: 3-Stage Breakthrough — Native 40 MS/s CC2510 TURBO-10M ---
    ax = axes[1, 1]
    style_axes(ax)
    stages = [
        "Baseline\n(ea9a2e0)\n80 MS/s",
        "Phase 1\n(7f790c5)\n80M IRAM",
        "Current\n(Native 40M)\nRATE_40M",
    ]
    rtts = [1293.0, 1829.0, 2514.0]
    notes = [
        "1,293 RTT/s\n77.7% PDR\n342 us min",
        "1,829 RTT/s\n91.0% PDR\n833 lap ovr/5s",
        "2,514 RTT/s\n95.1% PDR\n0-3 lap ovr/5s",
    ]
    x = np.arange(len(stages))
    bar_cols = [LIGHT_SLATE, NAVY, TEAL]
    ax.bar(x, rtts, width=0.52, color=bar_cols, edgecolor="#0F172A", linewidth=0.6, zorder=3)
    ax.axhline(
        1629.0,
        color=AMBER,
        linewidth=1.5,
        linestyle="--",
        zorder=4,
        label="Pre-refactor 80 MS/s peak (1,629 RTT/s)",
    )
    for idx, (val, note, col) in enumerate(zip(rtts, notes, bar_cols, strict=True)):
        txt_col = INK if idx == 0 else col
        ax.text(
            idx,
            val + 80.0,
            note,
            ha="center",
            va="bottom",
            fontsize=7.5,
            fontweight="bold",
            fontfamily="monospace",
            color=txt_col,
            bbox={
                "boxstyle": "round,pad=0.2",
                "facecolor": PANEL_BG,
                "edgecolor": "none",
                "alpha": 0.92,
            },
            zorder=6,
        )
    ax.set_ylim(0.0, 3250.0)
    ax.set_xticks(x)
    ax.set_xticklabels(stages, fontsize=8.0, color=INK)
    ax.set_ylabel("Completed RTT Exchanges / sec")
    ax.legend(
        loc="upper left", frameon=True, facecolor="#FFFFFF", edgecolor=BADGE_EDGE, fontsize=7.4
    )
    add_panel_title(ax, "d", "CC2510 TURBO-10M Progression (+94% vs. Baseline)")

    fig.tight_layout(rect=(0.01, 0.01, 0.99, 0.935), h_pad=2.1, w_pad=2.3)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_sdr_link_adaptive(data: dict[str, Any], out_path: Path) -> None:
    """Render Figure 8: Real sdr-link LinkController MCS+CSA trajectory & live SACK goodput."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.8, 5.1))
    fig.suptitle(
        "sdr-link Adaptive Mode: Negotiated MCS Ladder, Encrypted CSA & SACK Goodput",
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
        "Panel a: host sim (lossless) of #![no_std] LinkController (AES-CCM)  |  "
        "Panel b: live ESP32-S3 SACK goodput",
        ha="left",
        fontsize=8.2,
        color=MUTED,
    )

    # --- Panel a: Real LinkController Negotiated MCS + CSA Hop ---
    style_axes(ax1)
    ad = data["adaptive_link"]
    steps = np.array(ad["step"], dtype=float)
    snr = np.array(ad["snr_db"], dtype=float)
    mcs = np.array(ad["mcs"], dtype=float)
    csa_start = float(ad["csa_start"])
    csa_commit = float(ad["csa_commit"])

    mcs_labels = [
        "0: CSS-SF8",
        "1: CSS-SF7",
        "2: MSK-1M+FEC",
        "3: MSK-2M",
        "4: MSK-4M",
        "5: OFDM-QPSK",
        "6: OFDM-16Q",
        "7: OFDM-64Q",
    ]

    ax1.axvspan(
        csa_start,
        csa_commit,
        color=AMBER,
        alpha=0.20,
        zorder=1,
        label="Encrypted CSA countdown (ch 75 -> 18)",
    )
    ax1.axvline(csa_commit, color=AMBER, linewidth=1.2, linestyle="--", zorder=2)

    l1 = ax1.step(
        steps,
        mcs,
        where="post",
        color=TEAL,
        linewidth=2.2,
        zorder=4,
        label="Negotiated MCS (LinkController)",
    )
    ax1.set_xlim(0.0, float(steps[-1]))
    ax1.set_ylim(-0.5, 7.8)
    ax1.set_yticks(range(8))
    ax1.set_yticklabels(mcs_labels, fontsize=7.6, color=INK)
    ax1.set_xlabel("Encrypted Frame Exchange (#)")
    ax1.set_ylabel("Active MCS Tier", color=TEAL, fontweight="bold")
    ax1.tick_params(axis="y", colors=TEAL)

    ax1_r = ax1.twinx()
    ax1_r.spines["top"].set_visible(False)
    ax1_r.spines["right"].set_color(NAVY)
    ax1_r.axhline(0.0, color=LIGHT_SLATE, linewidth=0.8, linestyle=":", zorder=1)
    l2 = ax1_r.plot(
        steps,
        snr,
        color=NAVY,
        linewidth=1.45,
        linestyle="--",
        alpha=0.82,
        zorder=3,
        label="Channel SNR (dB)",
    )
    ax1_r.set_ylim(-14.0, 34.0)
    ax1_r.set_ylabel("Scripted SNR Input (dB)", color=NAVY, fontweight="bold")
    ax1_r.tick_params(axis="y", colors=NAVY, labelsize=8.0)

    ax1.annotate(
        "Fast step-down\n(SNR < floor + 2 dB)",
        xy=(25.0, 4.0),
        xytext=(2.5, 2.75),
        fontsize=7.0,
        fontweight="bold",
        color=CORAL,
        arrowprops={"arrowstyle": "->", "color": CORAL, "lw": 0.9},
        zorder=6,
    )
    ax1.annotate(
        "CSA hop\nch 75->18",
        xy=(csa_commit, 0.05),
        xytext=(csa_commit + 6.0, 0.12),
        fontsize=7.0,
        fontweight="bold",
        color=AMBER,
        arrowprops={"arrowstyle": "->", "color": AMBER, "lw": 0.9},
        zorder=6,
    )
    ax1.annotate(
        "Conservative step-up\n(5 ACKs + >=5 dB margin)",
        xy=(85.0, 4.0),
        xytext=(73.0, 1.35),
        fontsize=7.0,
        fontweight="bold",
        color=TEAL,
        arrowprops={"arrowstyle": "->", "color": TEAL, "lw": 0.9},
        zorder=6,
    )

    csa_patch = patches.Patch(
        facecolor=AMBER, alpha=0.25, edgecolor=AMBER, label="CSA hop (ch 75 -> 18)"
    )
    handles = [l1[0], l2[0], csa_patch]
    ax1.legend(
        handles=handles,
        loc="upper center",
        bbox_to_anchor=(0.48, 0.99),
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=6.7,
    )
    add_panel_title(ax1, "a", "Negotiated MCS Staircase & Encrypted CSA Hop")

    # --- Panel b: Live ESP32-S3 SACK Pipelining & Dual-Core Goodput ---
    style_axes(ax2)
    rows: list[tuple[str, float, float | None, str, str]] = [
        ("MSK-4M\n(dual-core ASM LPF3)", 636.0, 385.0, "up to 636k (SAR 389k)", AMBER),
        ("OFDM-64QAM\n(dual-core PIE+HARQ)", 444.0, 314.0, "up to 444k (SAR 359k)", TEAL),
        ("OFDM-16QAM\n(dual-core SACK)", 316.0, None, "296-337k (99.5-100%)", TEAL),
        ("OFDM-16QAM\n(single-core SACK)", 88.8, 44.0, "58-125k (2.02x)", NAVY),
        ("OFDM-64QAM\n(single-core SACK)", 86.4, 35.0, "64-116k (2.47x)", NAVY),
    ]
    y = np.arange(len(rows))
    h = 0.34
    for i, (_lbl, after, before, note, col) in enumerate(rows):
        if before is not None:
            ax2.barh(
                i + h / 2,
                before,
                height=h,
                color=LIGHT_SLATE,
                edgecolor="#475569",
                linewidth=0.55,
                zorder=3,
                label="Baseline (ea9a2e0)" if i == 1 else None,
            )
            ax2.barh(
                i - h / 2,
                after,
                height=h,
                color=col,
                edgecolor="#0F172A",
                linewidth=0.55,
                zorder=3,
            )
            y_txt = i - h / 2
        else:
            ax2.barh(
                i,
                after,
                height=0.46,
                color=col,
                edgecolor="#0F172A",
                linewidth=0.55,
                zorder=3,
            )
            y_txt = float(i)
        ax2.text(
            after + 8.0,
            y_txt,
            note,
            va="center",
            ha="left",
            fontsize=7.4,
            fontweight="bold",
            fontfamily="monospace",
            color=col,
        )

    ax2.set_xlim(0.0, 920.0)
    ax2.set_yticks(y)
    ax2.set_yticklabels([r[0] for r in rows], fontsize=7.8, color=INK)
    ax2.invert_yaxis()
    ax2.set_xlabel("Authenticated AES-128-CCM Goodput (kbps, live ESP32-S3)")
    ax2.legend(
        handles=[
            patches.Patch(facecolor=TEAL, edgecolor="#0F172A", label="Dual-core SACK (OFDM)"),
            patches.Patch(facecolor=AMBER, edgecolor="#0F172A", label="Dual-core SACK (MSK-4M)"),
            patches.Patch(facecolor=NAVY, edgecolor="#0F172A", label="Single-core SACK (current)"),
            patches.Patch(facecolor=LIGHT_SLATE, edgecolor="#475569", label="Baseline (ea9a2e0)"),
        ],
        loc="lower right",
        bbox_to_anchor=(0.99, 0.03),
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=6.8,
    )
    add_panel_title(ax2, "b", "Live ESP32-S3 Authenticated SACK Goodput")

    fig.text(
        0.04,
        0.018,
        "Live ESP32-S3 adaptive telemetry: 83-bin ISM scan 11 ms  |  "
        "Encrypted CSA hops 8-10/10  |  CSS-SF7 80% ACK  |  CSS-SF10 -17.2 dB floor  |  "
        "HW AES-128-CCM 2.42 us/blk",
        ha="left",
        fontsize=7.5,
        fontfamily="monospace",
        color=MUTED,
    )

    fig.tight_layout(rect=(0.01, 0.055, 0.99, 0.895), w_pad=2.4)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_nic_benchmarks(out_path: Path) -> None:
    """Render Figure 9: Live 2x ESP32-S3 bare-metal MAC/LL CDC-NCM NIC goodput & RTT."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.8, 4.7))
    fig.suptitle(
        "Bare-Metal MAC/LL Driverless CDC-NCM NICs (HW AES-128-CCM + 4-Msg CMAC SessionAuth)",
        x=0.04,
        y=0.975,
        ha="left",
        fontsize=11.8,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.04,
        0.920,
        "Measured live on 2x ESP32-S3-N8R2 (wifi_ncm & ble_ncm, zero libnet80211/libpp/esp-wifi, "
        "MTU 1280, receiver goodput, shared 12 Mbps USB hub TT)",
        ha="left",
        fontsize=8.0,
        color=MUTED,
    )

    # --- Panel a: Receiver Goodput (kbps, log scale) ---
    style_axes(ax1)
    tp_rows: list[tuple[str, float, float, str, str]] = [
        ("wifi_ncm\n802.11n MCS7 (65M)", 3100.0, 2200.0, "2.14-3.10M TCP / 2.20M UDP", TEAL),
        ("ble_ncm\nLE 2M (251 B DLE)", 526.0, 478.0, "526k TCP / 478k UDP", NAVY),
        ("ble_ncm\nCoded S=2 (500k)", 14.1, 24.2, "14.1k TCP / 24.2k UDP", SLATE),
        ("ble_ncm\nCoded S=8 (125k)", 6.6, 14.2, "6.6k TCP / 14.2k UDP", CORAL),
    ]
    y = np.arange(len(tp_rows), dtype=float)
    h = 0.34
    for i, (_lbl, tcp_v, udp_v, note, col) in enumerate(tp_rows):
        ax1.barh(
            i - h / 2,
            tcp_v,
            height=h,
            color=col,
            edgecolor="#0F172A",
            linewidth=0.5,
            zorder=3,
            label="TCP rx goodput (iperf3)" if i == 0 else None,
        )
        ax1.barh(
            i + h / 2,
            udp_v,
            height=h,
            color=col,
            alpha=0.48,
            edgecolor=col,
            linewidth=0.7,
            hatch="///",
            zorder=3,
            label="UDP 0%-loss rx goodput (-l 1200)" if i == 0 else None,
        )
        anchor = max(tcp_v, udp_v)
        ax1.text(
            anchor * 1.13,
            i,
            note,
            va="center",
            ha="left",
            fontsize=7.3,
            fontweight="bold",
            fontfamily="monospace",
            color=col,
        )

    ax1.set_xscale("log")
    ax1.set_xlim(3.0, 280_000.0)
    ax1.set_yticks(y)
    ax1.set_yticklabels([r[0] for r in tp_rows], fontsize=7.8, color=INK)
    ax1.invert_yaxis()
    ax1.set_xlabel("Authenticated Receiver Goodput (kbps, log scale)")
    ax1.legend(
        loc="lower right",
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=BADGE_EDGE,
        fontsize=7.0,
    )
    add_panel_title(ax1, "a", "Live Receiver Goodput (HW AES-128-CCM)")

    # --- Panel b: Ping RTT (ms, log scale, 0% loss) ---
    style_axes(ax2)
    rtt_rows: list[tuple[str, float, str, str]] = [
        ("wifi_ncm\n802.11n MCS7 (56 B)", 4.09, "4.09 ms min / 5.17 avg (10/10)", TEAL),
        ("ble_ncm\nLE 2M (56 B)", 47.8, "47.8 ms min (8/8, 0% loss)", NAVY),
        ("ble_ncm\nLE 2M (1,200 B)", 88.8, "88.8 ms min (6/6, 0% loss)", NAVY),
        ("ble_ncm\nCoded S=2 (1,200 B)", 592.8, "592.8 ms min (6/6, 0% loss)", SLATE),
        ("ble_ncm\nCoded S=8 (1,200 B)", 1004.9, "1,004.9 ms min (6/6, 0% loss)", CORAL),
    ]
    y2 = np.arange(len(rtt_rows), dtype=float)
    for i, (_lbl, rtt_ms, note, col) in enumerate(rtt_rows):
        ax2.barh(
            i,
            rtt_ms,
            height=0.50,
            color=col,
            alpha=0.88,
            edgecolor="#0F172A",
            linewidth=0.5,
            zorder=3,
        )
        ax2.text(
            rtt_ms * 1.13,
            i,
            note,
            va="center",
            ha="left",
            fontsize=7.2,
            fontweight="bold",
            fontfamily="monospace",
            color=col,
        )

    ax2.set_xscale("log")
    ax2.set_xlim(2.0, 55_000.0)
    ax2.set_yticks(y2)
    ax2.set_yticklabels([r[0] for r in rtt_rows], fontsize=7.8, color=INK)
    ax2.invert_yaxis()
    ax2.set_xlabel("Minimum Ping RTT (ms, log scale — lower is faster)")
    add_panel_title(ax2, "b", "End-to-End Encrypted Ping RTT (0% Loss)")

    fig.text(
        0.04,
        0.018,
        "Both NICs verified with mic_fail = 0, sw_aes = 0, _bss_end < 0x3FCB_0000, "
        "4-msg TRNG CMAC SessionAuth, pure 1-way UDP & peer-reboot safe",
        ha="left",
        fontsize=7.4,
        fontfamily="monospace",
        color=MUTED,
    )

    fig.tight_layout(rect=(0.01, 0.055, 0.99, 0.895), w_pad=2.4)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def plot_stack_architecture(out_path: Path) -> None:
    """Render Figure 10: Stack diagram contrasting Stock Vendor SDK vs. esp32-sdr-rs."""
    fig, ax = plt.subplots(figsize=(12.4, 7.6))
    fig.suptitle(
        "How esp32-sdr-rs Works: Stock Vendor SDK vs. Bare-Metal Stack",
        x=0.032,
        y=0.972,
        ha="left",
        fontsize=13.0,
        fontweight="bold",
        color=INK,
    )
    fig.text(
        0.032,
        0.935,
        "Same $3 ESP32-S3 silicon — bypassing closed Wi-Fi/BLE protocol blobs "
        "to unlock raw I/Q SDR and direct hardware MAC/LL control",
        ha="left",
        fontsize=8.6,
        color=MUTED,
    )

    ax.set_facecolor("#FFFFFF")
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_xlim(0.0, 16.0)
    ax.set_ylim(0.0, 9.55)

    def draw_card(
        x: float,
        y: float,
        w: float,
        h: float,
        bg: str,
        edge: str,
        title: str,
        lines: list[str],
        *,
        linestyle: str = "-",
        linewidth: float = 1.3,
        badge: tuple[str, str, str] | None = None,
        title_size: float = 8.7,
        body_size: float = 7.45,
        title_color: str = INK,
    ) -> None:
        rect = patches.FancyBboxPatch(
            (x, y),
            w,
            h,
            boxstyle="round,pad=0.04,rounding_size=0.16",
            facecolor=bg,
            edgecolor=edge,
            linewidth=linewidth,
            linestyle=linestyle,
            zorder=3,
        )
        ax.add_patch(rect)

        if badge is not None:
            b_text, b_bg, b_fg = badge
            ax.text(
                x + w - 0.14,
                y + h - 0.14,
                b_text,
                ha="right",
                va="top",
                fontsize=6.4,
                fontweight="bold",
                fontfamily="monospace",
                color=b_fg,
                bbox={
                    "boxstyle": "round,pad=0.22,rounding_size=0.10",
                    "facecolor": b_bg,
                    "edgecolor": "none",
                },
                zorder=5,
            )

        if not lines:
            ax.text(
                x + w / 2.0,
                y + h / 2.0,
                title,
                ha="center",
                va="center",
                fontsize=title_size,
                fontweight="bold",
                color=title_color,
                zorder=4,
            )
            return

        title_y = y + h - (0.20 if h >= 1.1 else 0.13)
        ax.text(
            x + 0.18 if badge is not None else x + w / 2.0,
            title_y,
            title,
            ha="left" if badge is not None else "center",
            va="top",
            fontsize=title_size,
            fontweight="bold",
            color=title_color,
            zorder=4,
        )
        body_top = title_y - (0.34 if h >= 1.1 else 0.26)
        body_bot = y + (0.14 if h >= 1.1 else 0.08)
        body_mid = (body_top + body_bot) / 2.0
        if len(lines) == 1:
            ys = [body_mid]
        else:
            max_pitch = 0.36 if len(lines) == 2 else 0.35
            pitch = min(max_pitch, (body_top - body_bot) / (len(lines) - 1))
            total_span = pitch * (len(lines) - 1)
            top_line = body_mid + total_span / 2.0
            ys = [top_line - i * pitch for i in range(len(lines))]
        for ly, text in zip(ys, lines, strict=True):
            ax.text(
                x + w / 2.0,
                ly,
                text,
                ha="center",
                va="center",
                fontsize=body_size,
                color=MUTED,
                zorder=4,
            )

    def draw_arrow(
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        color: str = SLATE,
        *,
        linestyle: str = "-",
        bidirectional: bool = True,
    ) -> None:
        style = "<|-|>" if bidirectional else "-|>"
        ax.annotate(
            "",
            xy=(x1, y1),
            xytext=(x0, y0),
            arrowprops={
                "arrowstyle": f"{style},head_width=0.22,head_length=0.28",
                "color": color,
                "linewidth": 1.35,
                "linestyle": linestyle,
                "shrinkA": 0,
                "shrinkB": 0,
            },
            zorder=4,
        )

    # --- Column section headers ---
    ax.text(
        0.25,
        9.18,
        "a   Stock Vendor SDK (ESP-IDF / Arduino)",
        ha="left",
        va="center",
        fontsize=10.3,
        fontweight="bold",
        color=INK,
    )
    ax.text(
        5.55,
        9.18,
        "b   esp32-sdr-rs (Bare-Metal #![no_std] Rust — Zero ESP-IDF / Zero FreeRTOS)",
        ha="left",
        va="center",
        fontsize=10.3,
        fontweight="bold",
        color=INK,
    )

    # Subtle vertical divider with VS pill
    ax.plot([5.20, 5.20], [1.92, 9.30], color="#CBD5E1", linewidth=1.1, linestyle="--", zorder=1)
    ax.text(
        5.20,
        5.72,
        "VS",
        ha="center",
        va="center",
        fontsize=8.2,
        fontweight="bold",
        color=MUTED,
        bbox={
            "boxstyle": "circle,pad=0.35",
            "facecolor": "#FFFFFF",
            "edgecolor": "#CBD5E1",
            "linewidth": 1.1,
        },
        zorder=6,
    )

    # Subtle lane labels under column b
    ax.text(
        8.00,
        8.84,
        "Path 1: Raw Baseband Software-Defined Radio",
        ha="center",
        va="center",
        fontsize=7.9,
        fontweight="bold",
        color=TEAL,
    )
    ax.text(
        13.30,
        8.84,
        "Path 2: Bare-Metal Hardware MAC / LL",
        ha="center",
        va="center",
        fontsize=7.9,
        fontweight="bold",
        color=NAVY,
    )
    ax.text(
        2.55,
        8.84,
        "Standard Fixed-Protocol Firmware",
        ha="center",
        va="center",
        fontsize=7.9,
        fontweight="bold",
        color=CORAL,
    )

    # =========================================================================
    # Column a: Stock Vendor SDK (x = 0.25 .. 4.85, w = 4.60, center = 2.55)
    # =========================================================================
    draw_card(
        0.25,
        7.34,
        4.60,
        1.26,
        "#F8FAFC",
        SLATE,
        "User App + FreeRTOS + lwIP / NimBLE",
        [
            "High-level Wi-Fi sockets, GATT & event APIs",
            "Managed tasks, heap allocator & OS scheduler",
        ],
    )
    draw_arrow(2.55, 7.30, 2.55, 6.86, SLATE)

    draw_card(
        0.25,
        4.96,
        4.60,
        1.86,
        "#FEE2E2",
        CORAL,
        "Closed Protocol Blobs",
        [
            "libnet80211.a  ·  libpp.a  ·  libbtdm_app.a",
            "Fixed 802.11 / BLE state machines & queues",
            "Vendor APIs only (promiscuous / 80211_tx / CSI)",
        ],
        badge=("CLOSED", CORAL, "#FFFFFF"),
    )
    draw_arrow(2.55, 4.92, 2.55, 4.54, CORAL)

    draw_card(
        0.25,
        3.12,
        4.60,
        1.38,
        "#FEF3C7",
        AMBER,
        "RF & PHY Blob (libphy.a)",
        [
            "Analog PLL, ADC/DAC, DCOC & TX calibration",
            "Coupled to closed Wi-Fi / BLE protocol blobs",
        ],
    )
    draw_arrow(2.55, 3.08, 2.55, 2.72, AMBER)

    draw_card(
        0.25,
        2.02,
        4.60,
        0.66,
        "#FFF1F2",
        CORAL,
        "Vendor PHYs Only",
        ["No raw I/Q · No custom PHYs · Vendor MAC/LL APIs only"],
        linestyle="--",
        linewidth=1.1,
        title_size=7.7,
        body_size=6.75,
        title_color="#991B1B",
    )
    draw_arrow(2.55, 1.98, 2.55, 1.66, CORAL)

    # =========================================================================
    # Column b, Path 1: Raw Baseband SDR (x = 5.55 .. 10.45, w = 4.90, cx = 8.00)
    # =========================================================================
    draw_card(
        5.55,
        7.34,
        4.90,
        1.26,
        "#F0FDFA",
        TEAL,
        "Layer 3 — SDR Apps & Host Tools",
        [
            "scan_rtsa · multich · link_modem · otg_sdr · radar",
            "sdr-tun (L3 TUN) · sdr-otg (rtl_tcp / RTSA / SigMF)",
        ],
    )
    draw_arrow(8.00, 7.30, 8.00, 6.86, TEAL)

    draw_card(
        5.55,
        4.96,
        4.90,
        1.86,
        "#CCFBF1",
        TEAL,
        "Layer 1 — Pure-Rust DSP Crates",
        [
            "#![no_std] · #![forbid(unsafe_code)] · zero heap",
            "sdr-link (13 PHY tiers) · Zigbee · BLE · ESB · CC2510",
            "DECT · Radar · Same crate runs on host & silicon",
        ],
        badge=("SAFE RUST", TEAL, "#FFFFFF"),
    )
    draw_arrow(8.00, 4.92, 8.00, 4.54, TEAL)

    draw_card(
        5.55,
        3.12,
        4.90,
        1.38,
        "#E0F2FE",
        "#0369A1",
        "Layer 2 — Raw Baseband IQ & SIMD HAL",
        [
            "16/40/80 MS/s IQ DMA (0x3FCB_0000) & DAC TX",
            "Direct PLL (1.84-2.79 GHz) · 128-bit PIE (3.6-9.4x)",
        ],
    )
    draw_arrow(8.00, 3.08, 8.00, 2.72, "#0369A1")

    # =========================================================================
    # Column b, Path 2: Bare-Metal MAC/LL (x = 10.85 .. 15.75, w = 4.90, cx = 13.30)
    # =========================================================================
    draw_card(
        10.85,
        7.34,
        4.90,
        1.26,
        "#EFF6FF",
        NAVY,
        "Layer 3 — Driverless NICs & Monitor",
        [
            "wifi_ncm (3.10 Mbps TCP, 4.1 ms) · ble_ncm (2M/S2/S8)",
            "wifi_monitor + sdr-otg wifi-pcap (Wireshark)",
        ],
    )
    draw_arrow(13.30, 7.30, 13.30, 6.86, NAVY)

    draw_card(
        10.85,
        4.96,
        4.90,
        1.86,
        "#DBEAFE",
        NAVY,
        "Framing, Crypto & USB-OTG",
        [
            "HW AES-128-CCM + 4-msg CMAC SessionAuth",
            "Core 0 Radio <-> Lock-free SPSC <-> Core 1 USB",
            "Native DWC2 CDC-NCM / CDC-ACM (driverless)",
        ],
        badge=("ZERO BLOBS", NAVY, "#FFFFFF"),
    )
    draw_arrow(13.30, 4.92, 13.30, 4.54, NAVY)

    draw_card(
        10.85,
        3.12,
        4.90,
        1.38,
        "#E0E7FF",
        "#3730A3",
        "Layer 2 — Direct MAC & LL MMIO HAL",
        [
            "wifi_mac.rs (0x6003_3000): 802.11n MCS7 + HW ACK",
            "rw_ble.rs (0x6003_1000): RW-BLE 1M/2M/S2/S8 + CSA2",
        ],
    )
    draw_arrow(11.45, 3.08, 11.45, 2.72, "#3730A3")

    # =========================================================================
    # Right-side Silicon Boundary Strip (Direct MMIO/DMA + libphy.a/ROM RF shim)
    # =========================================================================
    draw_card(
        5.55,
        2.02,
        6.60,
        0.66,
        "#ECFDF5",
        TEAL,
        "Direct I/Q DMA & MAC/LL MMIO (Zero Protocol Blobs)",
        ["No libnet80211 · No libpp · No libbtdm_app — Rust drives baseband & MAC/LL"],
        linewidth=1.25,
        title_size=7.6,
        body_size=6.8,
        title_color="#065F46",
    )
    draw_card(
        12.35,
        2.02,
        3.40,
        0.66,
        "#FEF3C7",
        AMBER,
        "libphy.a / ROM (Analog RF)",
        ["Boot cal + channel tune / TX hold"],
        linewidth=1.15,
        title_size=7.5,
        body_size=6.75,
        title_color="#92400E",
    )
    draw_arrow(8.00, 1.98, 8.00, 1.66, TEAL)
    draw_arrow(11.45, 1.98, 11.45, 1.66, "#3730A3")
    draw_arrow(14.05, 1.98, 14.05, 1.66, AMBER, bidirectional=False)

    # =========================================================================
    # Shared Bottom Foundation: ESP32-S3 Silicon Hardware
    # =========================================================================
    silicon_outer = patches.FancyBboxPatch(
        (0.25, 0.14),
        15.50,
        1.48,
        boxstyle="round,pad=0.04,rounding_size=0.18",
        facecolor="#F1F5F9",
        edgecolor="#1E293B",
        linewidth=1.5,
        zorder=2,
    )
    ax.add_patch(silicon_outer)
    ax.text(
        8.00,
        1.44,
        "ESP32-S3 Silicon Hardware  (Same $3 Chip — Zero External RF Hardware)",
        ha="center",
        va="center",
        fontsize=8.6,
        fontweight="bold",
        color=INK,
        zorder=4,
    )

    hw_blocks = [
        (
            0.42,
            4.55,
            "2.4 GHz RF Front-End & PLL",
            "1.84-2.79 GHz synth · LNA / PA · Analog cal",
            "#FFFFFF",
            "#475569",
        ),
        (
            5.55,
            4.90,
            "10-bit ADC/DAC, IQ DMA & PIE",
            "16/40/80 MS/s baseband · 128-bit SIMD · HW AES",
            "#FFFFFF",
            TEAL,
        ),
        (
            10.85,
            4.73,
            "802.11 MAC, RW-BLE & USB-OTG",
            "0x6003_3000 · 0x6003_1000 · DWC2 Full-Speed USB",
            "#FFFFFF",
            NAVY,
        ),
    ]
    for hx, hw, htitle, hsub, hbg, hedge in hw_blocks:
        draw_card(
            hx,
            0.26,
            hw,
            0.96,
            hbg,
            hedge,
            htitle,
            [hsub],
            linewidth=1.15,
            title_size=8.0,
            body_size=7.0,
        )

    # Subtle internal silicon interconnect between hardware blocks
    ax.plot([4.99, 5.53], [0.74, 0.74], color="#64748B", linewidth=1.6, zorder=3)
    ax.plot([10.47, 10.83], [0.74, 0.74], color="#64748B", linewidth=1.6, zorder=3)

    fig.text(
        0.032,
        0.014,
        "Key difference: Stock SDK runs closed Wi-Fi/BLE protocol blobs; esp32-sdr-rs uses "
        "libphy.a/ROM only for analog RF cal/tune and drives I/Q DMA & MAC/LL in Rust.",
        ha="left",
        fontsize=7.45,
        fontfamily="monospace",
        color=MUTED,
    )

    fig.subplots_adjust(left=0.015, right=0.985, top=0.91, bottom=0.045)
    fig.savefig(out_path, dpi=300)
    plt.close(fig)


def main() -> int:
    """Parse CLI args and render all ten scientific figures."""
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
        json.loads(args.ota_data.read_text(encoding="utf-8")) if args.ota_data is not None else None
    )
    args.out_dir.mkdir(parents=True, exist_ok=True)
    configure_style()

    p1 = args.out_dir / "waveforms_4panel.png"
    p2 = args.out_dir / "dsp_speedup.png"
    p3 = args.out_dir / "rf_envelope.png"
    p4 = args.out_dir / "fec_css_waterfalls.png"
    p5 = args.out_dir / "rf_tuning_map.png"
    p6 = args.out_dir / "sram_dma_map.png"
    p7 = args.out_dir / "ota_before_after.png"
    p8 = args.out_dir / "sdr_link_adaptive.png"
    p9 = args.out_dir / "nic_benchmarks.png"
    p10 = args.out_dir / "stack_architecture.png"
    plot_waveforms_4panel(data, p1, ota_data=ota_data)
    plot_dsp_speedup(p2)
    plot_rf_envelope(data, p3)
    plot_fec_css_waterfalls(data, p4)
    plot_rf_tuning_map(p5)
    plot_sram_dma_map(p6)
    plot_ota_before_after(p7)
    plot_sdr_link_adaptive(data, p8)
    plot_nic_benchmarks(p9)
    plot_stack_architecture(p10)
    rendered = ", ".join(p.name for p in (p1, p2, p3, p4, p5, p6, p7, p8, p9, p10))
    print(f"Rendered: {rendered} -> {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
