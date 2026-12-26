# Benchmarks & Verification Report

This document records factual measurements collected on physical ESP32-S3 and classic ESP32 hardware alongside current post-refactor build and memory verification.

> **Measurement Provenance Note**
> Every protocol across Sections 2–7 was re-verified directly on **current post-refactor** production binaries on two physical `ESP32-S3-N8R2` boards (`CC2510 TURBO-1M/10M`, `Nordic ESB 1M`, `IEEE 802.15.4 Zigbee`, `BLE LE 1M`, `Host Bridge`, `link_node`/`link_peer` 8-tier adaptive `sdr-link`, `ofdm_turbo`, `css_deep`, `4-Protocol FDM`, `80 MS/s ZC-256 Radar`, and `80 MS/s RTSA`) and one local `ESP32-D0WD` board (`esp32_dect_rx`, `esp32_esb_rx`). Only the optional `CC2510 TURBO-4M/2M` profile rows remain tagged *(pre-refactor)*.

---

## 1. Test Hardware & Methodology

- **ESP32-S3 bench:** Two generic `ESP32-S3-N8R2` development boards (`240 MHz` Xtensa LX7 dual-core, `80 MHz` QIO flash, built-in PCB/ceramic antennas, ~0.3–1.5 m benchtop spacing in an indoor lab environment).
- **Classic ESP32 bench:** One `ESP32-D0WD` board (`240 MHz` Xtensa LX6 dual-core, no PSRAM, RX-only).
- **Timing instrumentation:**
  - DSP microbenchmarks use the Xtensa `240.000 MHz` `CCOUNT` cycle counter (`4.167 ns`/cycle) averaged over repeated iterations in release LTO builds (`opt-level = 3`, `lto = "fat"`).
  - OTA round-trip time (RTT) and turnaround time use `SYSTIMER_UNIT0` (`16.000 MHz`, crystal-locked 1:1 with `16 MS/s` RX) or `CCOUNT` latched directly at the hardware DMA `WRITE_INDEX` edge.
- **RF & link metrics:**
  - **PDR / PER:** Packet Delivery Ratio / Packet Error Rate counted strictly over CRC-valid (and AES-128-CCM MIC-valid where encrypted) frames.
  - **Goodput:** Useful authenticated application payload bytes per second (excluding preambles, sync words, headers, FEC parity, CRCs, and MAC ACKs).
  - **MER:** Modulation Error Ratio on equalized OFDM data subcarriers (higher dB = cleaner constellation).
  - **ToF std:** Standard deviation of single-shot two-way time-of-flight estimates (`1 ns ≈ 30 cm` one-way at the speed of light).

---

## 2. ESP32-S3 DSP & Crypto Microbenchmarks (240 MHz)

![ESP32-S3 Scalar vs. 128-bit PIE SIMD microbenchmarks](plots/dsp_speedup.png)

Measured via `scan_rtsa` boot self-test comparing pure-Rust scalar fallbacks (`ScalarAccel`) against the ESP32-S3 128-bit PIE SIMD assembly kernels (`PieAccel`) and hardware AES-128 peripheral:

| Kernel / Operation | Scalar (`ScalarAccel`) | ESP32-S3 PIE / HW (`PieAccel`) | Speedup | Accuracy vs Scalar |
| :--- | ---: | ---: | ---: | :--- |
| 64-pt complex FFT (`fft64`) *(post-refactor)* | `63.7 us` | `17.6 us` | `3.6x` | `err <= 6 LSB` (`-68.7 dB` RMS) |
| 256-pt complex FFT (`fft256`) *(post-refactor)* | `332.1 us` | `68.3 us` | `4.9x` | `err <= 32 LSB` (`-66.2 dB` RMS) |
| 512-pt complex FFT (`fft512`) *(post-refactor)* | `792.1 us` | `169.7 us` | `4.7x` | `err <= 72 LSB` (`-65.2 dB` RMS) |
| `K=7, R=1/2` soft Viterbi (32 B decoded) *(post-refactor)* | `1,687 us` | `180 us` (`i8` PIE; `247 us` `s16`) | `9.4x` | Bit-exact |
| Fused CSS `dechirp512 + FFT + peak` *(post-refactor)* | `1,059 us` | `183 us` | `5.8x` | Exact bin match |
| Chase-Combining HARQ (2,048 16B-aligned LLRs) *(post-refactor)* | — | `3.0 us` | — | Bit-exact saturating add |
| AES-128 single block (`HW AES` peripheral) *(post-refactor)* | — | `2.42 us` | — | FIPS-197 exact |
| AES-128-CCM (192 B payload encrypt/decrypt) | — | `~68 us` | — | RFC 3610 exact |

*Host crypto comparison (`sdr-link` benchmark, release mode):* Replacing the original hand-rolled CCM routine with audited RustCrypto `ccm 0.5` + `BlockEncrypt` adapter reduced per-frame overhead on host by ~2x (`39.7 ns` vs `77.3 ns` per 32-byte block) while keeping zero software AES symbols linked in ESP32-S3 firmware (`sw_aes_syms = 0`, see Section 7).

---

## 3. Wideband Spectrum Analysis & PLL Tuning (`scan_rtsa`)

- **Real-time `80 MS/s` RTSA *(post-refactor)*:** Fixed LO at `2,441 MHz` with `I2C_BB_FILTER` (`0x67`) opened to `40 MHz` wideband mode (`±35 MHz` usable span, zero PLL hops) and dual-core parallel `2 x 256-pt` PIE FFTs with DRAM-resident twiddle/bit-reversal tables:
  - Sustained sweep rate: **`15,004–15,008 sweeps/s`** (`64–65 us`/sweep = `7–8 us` DMA capture + `55–56 us` parallel FFTs on quiet bench at `37%` RX gain / `idx = 30`).
- **Direct `regi2c` PLL + `5/6` LO divider (`tune_hz_direct`) *(post-refactor)*:**
  - Verified lock across `1,842–2,790 MHz` (`381.47 Hz` / `457.76 Hz` SDM step).
  - Verified on live EU DECT carrier 0 (`1,897.344 MHz`): locked at `1,897,343,826 Hz` (`174 Hz` residual offset) and `2,441,000,061 Hz` direct-SDM (`61 Hz` residual).

---

## 4. Interoperable 2.4 GHz Protocols (ESP32-S3 Live OTA)

![Live silicon before vs. after comparison across ESP32-S3 and classic ESP32](plots/ota_before_after.png)
*Head-to-head live silicon comparison (`ea9a2e0` baseline vs. current build across paired `ESP32-S3-N8R2` and local `ESP32-D0WD` boards): throughput/frame-rate speedups, packet delivery (gains and open single-core A/B dips), stall & latency reductions, and native `40 MS/s` `CC2510 TURBO-10M` progression.*

![ESP32-S3 over-the-air performance envelope](plots/rf_envelope.png)

| Protocol & Apps | Modulation / Rate | Key Measured Results | Overruns |
| :--- | :--- | :--- | ---: |
| **TI CC2510** (`cc2510_rx` / `cc2510_tx`) *(post-refactor)* | `TURBO-1M` GFSK (`16 MS/s` gapless) | **`2,422–2,425 CRC-OK pkt/s`** (`12,113–12,120/12,129 = 99.8%–99.9%` PDR, `0` drops, including cold-boot recovery mid-TX via asymmetric `BurstExtractor` EMA) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(post-refactor)* | `TURBO-10M` (`40 MS/s` native RX & TX via `RATE_40M`, `10 Mbps` MSK) | **`2,457–2,571 RTT/s`** (`2,428–2,561 replies/s`, **`94.4–95.8%` PDR**), **`290–291 us` min / `328–329 us` avg RTT**, **`128 us` min / `152–153 us` avg turnaround** (exceeds pre-refactor `1,629 RTT/s` by `+51–58%` and `main` `1,272–1,314 RTT/s` by `+92–96%`) | `2` (ping); `0–3` steady / `9–12` boot (pong) *(exact whole-lap `CCOUNT`)* |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(pre-refactor)* | `TURBO-4M` (`4 Mbps`) | `570 us` min / `718 us` avg RTT, `1,228 RTT/s` (`98.6%` PDR) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(pre-refactor)* | `TURBO-2M` (`2 Mbps`) | `816 us` min / `943 us` avg RTT (`98.8%` PDR) | `0` |
| **Nordic ESB** (`esb_prx` / `esb_ptx`) *(post-refactor)* | `1 Mbps` 2-GFSK + Auto-ACK | **`1,100–1,105 ack/s`** (**`99.9%` ACK**, `5,522/5,523`), **`852 us` min / `884–886 us` avg RTT**, `342 us` min / `357 us` avg turnaround (exceeds pre-refactor `1,051 ack/s` by `+5%`) | `0` steady (`2` boot) |
| **IEEE 802.15.4** (`zigbee_peer` + `bridge`) *(post-refactor)* | `250 kbps` O-QPSK DSSS + Imm-ACK | **`36/36` (`100.0%`)** Imm-ACK across full `22–127 B` PSDU sweep (`22 B`: `2.56 ms` min, `51 B`: `3.46 ms`, `71 B`: `4.09 ms`, `91 B`: `4.78 ms`, `111 B`: `5.39 ms`, **`127 B` max MTU: `5.90 ms` min / `5.95 ms` avg**, `25 dB` SNR) | `0` (peer) |
| **BLE** (`ble_sniffer`) *(post-refactor)* | `LE 1M` / `LE 2M` GFSK (ch 37/38/39) | Live paired `ble_sniffer` TX/RX CRC-24 valid `ADV_NONCONN` beacons (`8/8` in 5 s, `name="ESP32-SDR-RS"`, `9–24 dB` SNR, `0 kHz` CFO) | `0` |
| **Host Bridge** (`bridge` + `tools/sdr_bridge.py`) *(post-refactor)* | `921.6k` UART0 COBS+CRC16 RPC (`bridge-usb-jtag` compile-checked only) | **`17.6–18.2 ms`** end-to-end 83-bin ISM scan; `ping`/`caps`/Port 0–2 configs; **`100%` (`36/36`)** Port 2 Zigbee Imm-ACK (`22–127 B` PSDU); native `bridge-usb-jtag` not wired on remote bench | `0` |

---

## 5. Custom Adaptive Link (`sdr-link`), FDM & Radar (ESP32-S3 Live OTA)

### Adaptive Link (`link_node` / `link_peer`, `ofdm_turbo_*`, `css_deep_*`)
All encrypted frames use RFC 3610 AES-128-CCM (8-byte MIC + sliding-window anti-replay). `sdr-link` now spans a **closed 13-tier Pareto frontier** (`CSS SF10..=SF5` from `-16.2 dB` to `-2.0 dB`, `MSK-1M FEC / 2M / 4M` from `+2.5 dB` to `+10.5 dB`, and `OFDM BPSK / QPSK / 16-QAM / 64-QAM` from `+4.5 dB` to `+20.5 dB`).

![Live over-the-air 2x ESP32-S3 signal gallery](plots/waveforms_4panel.png)
*Live over-the-air captures at `2,475 MHz` on paired `ESP32-S3-N8R2` boards (`ofdm_turbo_rx`, `css_deep_rx`, `multich_rx`, and `radar_init` built with `--features ota-dump`).*

![Fixed-point K=7 Viterbi FEC and sub-noise CSS SF8/SF9/SF10 waterfalls](plots/fec_css_waterfalls.png)
*Controlled AWGN Monte-Carlo waterfalls generated directly from the `#![no_std]` `sdr-core` `K=7` Viterbi decoder and `sdr-link` `CssDeepModem` via `cargo xtask demo --plot`.*

| Mode & Apps | PHY Profile | Payload | Key Measured Results *(post-refactor 2x ESP32-S3 live OTA)* |
| :--- | :--- | ---: | :--- |
| **`link_node` / `link_peer`** *(post-refactor)* | `MCS 0..=7` (CSS / MSK / OFDM) + SACK + CSA | Variable | All 8 tiers verified continuously live OTA with PIE-accelerated MSK/OFDM/CSS (`2 MS/s` half-chip sub-chip timing + Jacobsen complex CFO), non-inverted `0..=82` RX gain, and exact whole-lap `CCOUNT` overrun detection. Same-bench 6-round A/B vs `ea9a2e0`: **`40/40` SACK** on `OFDM-64Q` (**`62–115 kbps`**, mean `83` vs `35 kbps` on `ea9a2e0`) and `OFDM-16Q` (**`86–105 kbps`**, mean `94` vs `44 kbps`; `39–40/40` across earlier sweeps), **`CSS-SF7` `80.0%`** (`8/10` × 6 rounds vs `32.0%` / `10–50%` on `ea9a2e0`), `MSK-2M` `90.0–100.0%` (mean `93.3%` vs `91.7%`), `MSK-1M-FEC` `95.0–100.0%` (mean `99.2%`), `MSK-4M` `70.0–90.0%` (mean `80.5%` vs `80.9%`), **`11 ms`** 83-bin scan, and encrypted CSA hops (`8–10/10` & `4–5/5`). **Open single-core stage dips vs `ea9a2e0` A/B:** `OFDM-64Q` `56.6–80.0%` (mean `68.3%` vs `76.6%`, `+180–200 us` min RTT), `OFDM-16Q` `76.6–86.6%` (`60–86.6%` full range, mean `81.6%` vs `87.1%`), `OFDM-QPSK` `70.0–90.0%` (`66.6–90%` full range, mean `77.8%` vs `80.9%`), and `CSS-SF8` `12.5–50.0%` (`0–62.5%` full range, mean `27.1%` vs `32.5%`, single-core `ovr=2–9`). |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `MSK-4M` (`4 Mbps`, dual-core SACK) | `160 B` | **`360–410 kbps`** (`572–598/640` ACK, `ovr = 2–3` with whole-lap `CCOUNT` detection; peak **`463 kbps`** / `619/640` ACK with default `min_peak = 48,000`) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `OFDM-64QAM` (`64-pt FFT`, `K=7` Viterbi, SACK + HARQ) | `226 B` | **`361–381 kbps`** (**`214–216/216 = 99.1–100.0%` ACK**, `16–22 dB` MER, live HARQ recovery, **`ovr = 0`** across all rounds) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `OFDM-16QAM` (`64-pt FFT`, `K=7` Viterbi, SACK) | `160 B` | **`296–337 kbps`** (**`191–192/192 = 99.5–100.0%` ACK**, **`ovr = 0`** across all rounds) |
| **`css_deep_rx` / `css_deep_tx`** *(post-refactor)* | `CSS SF10` (`M = 1,024`, `K=7 R=1/2` Viterbi, incremental 1-step `DecodePayload`) | Encrypted | Production build decoded **`230–263` frames** (`~8–12 frames/s`) with **`qdrop = 0`, `ovr = 0`** (exact whole-lap `CCOUNT` detection) across non-inverted gain steps `66% -> 73% -> 85% -> 100%` (`idx = 54 -> 60 -> 70 -> 82`), unlocking **`-17.2 dB`** live OTA AES-CCM decode at `amp = 1` / `gain = 100%` (`idx = 82`, `+22 dB` above the legacy `idx = 60` cap). Host AWGN 85%-PDR frontier `-16.2 dB` (`SF10`) .. `-2.0 dB` (`SF5`) |

### Zero-Hop 4-Protocol Simultaneous FDM (`multich_rx` / `multich_tx`) *(post-refactor)*
- Fixed LO at `2,475 MHz` (`0` PLL hops, `16 MS/s` RX): simultaneously decodes `CC2510 @ -5 MHz` (`2,470 MHz`), `sdr-link AES-CCM @ +1 MHz` (`2,476 MHz`), `Zigbee ch 25 @ 0 MHz` (`2,475 MHz`), and `BLE ch 39 @ +5 MHz` (`2,480 MHz`).
- Live 2x `ESP32-S3` verification (`600` steady-state TX rounds across 10 s, `MAX_FDM_WORDS = 11,600` covering full BLE CRC-24 + slice-length-invariant `is_baseband_zigbee` + `BurstExtractor` recovery gate): simultaneous CRC/CCM-valid reception across all 4 protocols (**`CC2510 = 597/600` / `99.5%`**, **`BLE ch 39 = 596/600` / `99.3%`**, **`sdr-link AES-CCM = 591/600` / `98.5%`**, **`Zigbee ch 25 = 591/600` / `98.5%`**; **`ovr = 0`** across 5/5 consecutive 2 s windows with exact whole-lap `CCOUNT` detection; `qdrop = 156–199` Core-1 bursts/2 s) with live 256-pt composite spectrum capture.

### Active Radar & Two-Way Ranging (`radar_init` / `radar_resp`) *(post-refactor)*
- `80 MS/s` Zadoff-Chu `ZC-256` waveform, `355 us` fixed transponder turnaround, single-cycle `nop.n` sled + `CCOUNT`-edge timestamping + picosecond (`10 ps` display) ToF math:
  - Production build (`--features esp32s3,tx`): **`1,139–1,143 Hz` PRF** (`1,152/1,152` valid/s, `late = 0`, `ovr = 0`), **`0.04–0.12 ns` (`1.2–3.7 cm`)** single-shot std across 1 s windows, **`32.5–36.3 dB` PSR**, `0` DMA overruns (unambiguous micro-Doppler span **`±34.4 m/s`**).
  - `ota-dump` CIR capture run (with UART dump enabled): `996 Hz` median (`927–1,091 Hz`), `12,544/15,711` (`79.8%`) valid, `0.1 ns` std in `10/12` windows (`2` wrap outliers at `198 ns`), `18.7–24.9 ns` 1 s mean wander, 24-tap indoor CIR resolved down to `-46 dB` (`12.5 ns` / `3.75 m` tap spacing).

---

## 6. Classic ESP32 (`ESP32-D0WD`, RX-Only)

Measured with a single 64 KiB MAC dump aperture (`0x3FFE_8000`, `16,320` words = `1.020 ms` per snapshot at `16 MS/s`) and Core 0 capture / Core 1 DSP pipelining:

| App | Protocol | Capture Rate | Effective RX Duty | Live OTA / Silicon Result |
| :--- | :--- | ---: | ---: | :--- |
| `esp32_dect_rx` *(post-refactor)* | ETSI EU DECT (`1880–1900 MHz`, `4 MS/s` decimated) | **`691.0 snaps/s`** (`3,455` / 5 s) | `~70.0%` | **`938` CRC-OK A-field frames in 15 s** (`310` + `318` + `310`, **`0` SPSC drops across `1,469` bursts**, `rfpi=<redacted>`) against a live EU DECT base |
| `esp32_esb_rx` *(post-refactor)* | Nordic ESB (`1 Mbps` 2-GFSK, `2.4 GHz`) | `586–605 snaps/s` (`2,920–3,073` / 5 s) | `~60–62%` | Live capture loop verified (`ok_pkts=0` with no active local ESB TX; pre-refactor baseline was `605.7 snaps/s`, `62.0%` duty against a commercial 2.4 GHz HID peripheral) |

---

## 7. Post-Refactor Release ELF Memory & Crypto Verification

![ESP32-S3 DRAM/DMA bank map and post-refactor ELF .bss headroom](plots/sram_dma_map.png)

Every one of the 22 post-refactor release LTO firmware binaries (`cargo xtask build all --tx`) was inspected with `xtensa-esp32-elf-nm` / `xtensa-esp32s3-elf-nm` to verify:
1. `_bss_end` sits strictly below the hardware IQ DMA bank (`DUMP_BASE = 0x3FFE_8000` on ESP32; `BANK0 = 0x3FCB_0000` on ESP32-S3).
2. Zero software `aes::Aes128` symbols are linked into any ESP32-S3 binary (`sw_aes_syms = 0`), confirming the compiler fully eliminates software AES lookup tables when `DspAccel::HAS_HW_AES = true`.

| Binary | Target | `_bss_end` | DMA Base | Free SRAM Below DMA | SW AES Symbols |
| :--- | :--- | :--- | :--- | ---: | ---: |
| `esp32_esb_rx` | `esp32` | `0x3FFB_36BB` | `0x3FFE_8000` | `215,365 B` | N/A |
| `esp32_dect_rx` | `esp32` | `0x3FFD_534B` | `0x3FFE_8000` | `76,981 B` | N/A |
| `css_deep_tx` | `esp32s3` | `0x3FC8_D782` | `0x3FCB_0000` | `141,438 B` | `0` |
| `zigbee_peer` | `esp32s3` | `0x3FC8_DDC6` | `0x3FCB_0000` | `139,834 B` | `0` |
| `cc2510_tx` | `esp32s3` | `0x3FC8_E426` | `0x3FCB_0000` | `138,202 B` | `0` |
| `radar_init` | `esp32s3` | `0x3FC8_F3DE` | `0x3FCB_0000` | `134,178 B` | `0` |
| `radar_resp` | `esp32s3` | `0x3FC9_1516` | `0x3FCB_0000` | `125,674 B` | `0` |
| `cc2510_ping` / `cc2510_pong` | `esp32s3` | `0x3FC9_1A1E` | `0x3FCB_0000` | `124,386 B` | `0` |
| `scan_rtsa` | `esp32s3` | `0x3FC9_3F72` | `0x3FCB_0000` | `114,830 B` | `0` |
| `esb_prx` | `esp32s3` | `0x3FC9_521A` | `0x3FCB_0000` | `110,054 B` | `0` |
| `esb_ptx` | `esp32s3` | `0x3FC9_527E` | `0x3FCB_0000` | `109,954 B` | `0` |
| `ble_sniffer` | `esp32s3` | `0x3FC9_D34E` | `0x3FCB_0000` | `76,978 B` | `0` |
| `css_deep_rx` | `esp32s3` | `0x3FCA_3ED2` | `0x3FCB_0000` | `49,454 B` | `0` |
| `multich_tx` | `esp32s3` | `0x3FCA_5232` | `0x3FCB_0000` | `44,494 B` | `0` |
| `cc2510_rx` | `esp32s3` | `0x3FCA_B732` | `0x3FCB_0000` | `18,638 B` | `0` |
| `link_peer` | `esp32s3` | `0x3FCA_C6EA` | `0x3FCB_0000` | `14,614 B` | `0` |
| `link_node` | `esp32s3` | `0x3FCA_C74A` | `0x3FCB_0000` | `14,518 B` | `0` |
| `bridge` | `esp32s3` | `0x3FCA_CF12` | `0x3FCB_0000` | `12,526 B` | `0` |
| `ofdm_turbo_rx` | `esp32s3` | `0x3FCA_F0AE` | `0x3FCB_0000` | `3,922 B` | `0` |
| `ofdm_turbo_tx` | `esp32s3` | `0x3FCA_F246` | `0x3FCB_0000` | `3,514 B` | `0` |
| `multich_rx` | `esp32s3` | `0x3FCA_F722` | `0x3FCB_0000` | `2,270 B` | `0` |
