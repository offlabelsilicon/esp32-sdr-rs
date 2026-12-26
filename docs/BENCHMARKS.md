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
  - Sustained sweep rate: **`14,981 sweeps/s`** (`14,975–14,982 sweeps/s`, `65 us`/sweep = `7–8 us` DMA capture + `55–56 us` parallel FFTs; `119,837` sweeps in 8 s).
- **Direct `regi2c` PLL + `5/6` LO divider (`tune_hz_direct`) *(post-refactor)*:**
  - Verified lock across `1,842–2,790 MHz` (`381.47 Hz` / `457.76 Hz` SDM step).
  - Verified on live EU DECT carrier 0 (`1,897.344 MHz`): locked at `1,897,343,826 Hz` (`174 Hz` residual offset) and `2,441,000,061 Hz` direct-SDM (`61 Hz` residual).

---

## 4. Interoperable 2.4 GHz Protocols (ESP32-S3 Live OTA)

![ESP32-S3 over-the-air performance envelope](plots/rf_envelope.png)

| Protocol & Apps | Modulation / Rate | Key Measured Results | Overruns |
| :--- | :--- | :--- | ---: |
| **TI CC2510** (`cc2510_rx` / `cc2510_tx`) *(post-refactor)* | `TURBO-1M` GFSK (`16 MS/s` gapless) | **`2,413–2,425 CRC-OK pkt/s`** (`12,063/12,132 = 99.4%`–`99.9%` PDR, `0` drops) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(post-refactor)* | `TURBO-10M` (`80 MS/s`, `10 Mbps` MSK) | **`1,871–2,053 RTT/s`** (`2,015–2,036 replies/s`, **`92.2–95.4%` PDR**), `353–354 us` min / `421–424 us` avg RTT, `157 us` min / `178 us` avg turnaround (exceeds pre-refactor `1,629 RTT/s` by `+15–26%`) | `0` (ping); `0` steady / `4` boot (pong) |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(pre-refactor)* | `TURBO-4M` (`4 Mbps`) | `570 us` min / `718 us` avg RTT, `1,228 RTT/s` (`98.6%` PDR) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(pre-refactor)* | `TURBO-2M` (`2 Mbps`) | `816 us` min / `943 us` avg RTT (`98.8%` PDR) | `0` |
| **Nordic ESB** (`esb_prx` / `esb_ptx`) *(post-refactor)* | `1 Mbps` 2-GFSK + Auto-ACK | **`943–955 ack/s`** (`98.2–98.6%` ACK), `839–840 us` min / `967 us` avg RTT, `342 us` min turnaround (earlier baseline on unmodified ESB code: `1,051 ack/s`, `99.8%` ACK) | `0` |
| **IEEE 802.15.4** (`zigbee_peer` + `bridge`) *(post-refactor)* | `250 kbps` O-QPSK DSSS + Imm-ACK | **`36/36` (`100.0%`)** Imm-ACK across full `22–127 B` PSDU sweep (`22 B`: `2.56 ms` min, `51 B`: `3.45 ms`, `71 B`: `4.07 ms`, `91 B`: `4.70 ms`, `111 B`: `5.38 ms`, **`127 B` max MTU: `5.92 ms` min / `5.94 ms` avg**, `25 dB` SNR) | `0` (peer) |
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
| **`link_node` / `link_peer`** *(post-refactor)* | `MCS 0..=7` (CSS / MSK / OFDM) + SACK + CSA | Variable | All 8 tiers verified continuously live OTA with PIE-accelerated MSK/OFDM/CSS (`2 MS/s` half-chip sub-chip timing + Jacobsen complex CFO) + HW AES-128-CCM (full observed range across final binary runs: `OFDM-64Q` `36.6–80.0%` [typical `57–80%`], `16Q` `76.6–90.0%`, `QPSK` `63.3–93.3%`, `MSK-4M` `76.6–86.6%` @ `1.12 ms` RTT, `MSK-2M` `76.6–100.0%` @ `2.41 ms` RTT, `MSK-1M-FEC` `95.0–100.0%` @ `8.58 ms` RTT, **`CSS-SF7` `80.0%`** [`8/10` across 5/5 rounds, `ovr=0–1`, `7–8 dB` SNR], **`CSS-SF8` `75–87.5%` median** [`37.5–87.5%` full range across 4 rounds: `7/8, 7/8, 3/8, 6/8`, `ovr=2–6` on single-core `FULL_RATE`, `6–7 dB` SNR]), **`40/40` (`100%`) SACK** on both `OFDM-64Q` (`57–127 kbps`, `22–24 dB` MER) and `OFDM-16Q` (`82–125 kbps`, `21–24 dB` MER), **`11 ms`** 83-bin scan, and coordinated encrypted CSA hops (`ch75 -> ch68/69/74 -> ch75`, `8–10/10` & `5/5`) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `MSK-4M` (`4 Mbps`, dual-core SACK) | `160 B` | **`385 kbps`** median (`288–411 kbps` across 3 rounds, `536–593/640` ACK, `0` DMA overruns; peak **`463 kbps`** / `619/640` ACK with default `min_peak = 48,000`) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `OFDM-64QAM` (`64-pt FFT`, `K=7` Viterbi, SACK + HARQ) | `226 B` | **`325 kbps`** median (`323–352 kbps` across 3 rounds, **`215/216 = 99.5%` ACK** every round, **`22.3 dB` live OTA MER** across `1,440` symbols / `-4 kHz` CFO, live HARQ recovery, `0` DMA overruns) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `OFDM-16QAM` (`64-pt FFT`, `K=7` Viterbi, SACK) | `160 B` | **`312 kbps`** median (`292–316 kbps` across 3 rounds, **`192/192 = 100.0%` ACK** every round, `0` DMA overruns) |
| **`css_deep_rx` / `css_deep_tx`** *(post-refactor)* | `CSS SF10` (`M = 1,024`, `K=7 R=1/2` Viterbi, incremental 1-step `DecodePayload`) | Encrypted | Production build decoded **`250–263` frames in 22 s** (`~11.4–12.0 frames/s`) with **`qdrop = 0`, `ovr = 0`** across all gain steps (`10% -> 1%`), decoding **`amp = 1` (`1 LSB`, `32–44` frames)** down to **`-12.2 dB`–`-16.8 dB`** live OTA SNR (`p4 = 424 us` avg `< 512 us` Core 1 budget, `8 * sf.chips()` physical TX guard). Host AWGN 85%-PDR frontier `-16.2 dB` (`SF10`) .. `-2.0 dB` (`SF5`) |

### Zero-Hop 4-Protocol Simultaneous FDM (`multich_rx` / `multich_tx`) *(post-refactor)*
- Fixed LO at `2,475 MHz` (`0` PLL hops, `16 MS/s` RX): simultaneously decodes `CC2510 @ -5 MHz` (`2,470 MHz`), `sdr-link AES-CCM @ +1 MHz` (`2,476 MHz`), `Zigbee ch 25 @ 0 MHz` (`2,475 MHz`), and `BLE ch 39 @ +5 MHz` (`2,480 MHz`).
- Live 2x `ESP32-S3` verification (`488` TX rounds, `MAX_FDM_WORDS = 11,600` covering full BLE CRC-24): simultaneous CRC/CCM-valid reception across all 4 protocols (`CC2510 = 430–463/488` / `88.1–94.9%`, `sdr-link AES-CCM = 424–460/488` / `86.9–94.3%`, **`BLE ch 39 = 429–463/488` / `87.9–94.9%`**, **`Zigbee ch 25 = 477–480/488` / `97.7–98.4%`**; `qdrop=9–18` and `ovr=20–63` per 2 s stat window under continuous composite traffic) with live 256-pt composite spectrum capture.

### Active Radar & Two-Way Ranging (`radar_init` / `radar_resp`) *(post-refactor)*
- `80 MS/s` Zadoff-Chu `ZC-256` waveform, `355 us` fixed transponder turnaround, single-cycle `nop.n` sled + `CCOUNT`-edge timestamping + picosecond (`10 ps` display) ToF math:
  - Production build (`--features esp32s3,tx`): **`1,130–1,143 Hz` PRF** (`12,736 / 12,801 = 99.5%` valid exchanges), **`0.04–0.07 ns` (`1.2–2.2 cm`)** single-shot std across `11/11` 1 s windows (`rng = [-48, 146] ps`), **`32.5–36.3 dB` PSR**, `0` DMA overruns (unambiguous micro-Doppler span **`±34.4 m/s`**).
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
| `cc2510_ping` / `cc2510_pong` | `esp32s3` | `0x3FC9_2B12` | `0x3FCB_0000` | `120,046 B` | `0` |
| `scan_rtsa` | `esp32s3` | `0x3FC9_3F72` | `0x3FCB_0000` | `114,830 B` | `0` |
| `esb_prx` | `esp32s3` | `0x3FC9_521A` | `0x3FCB_0000` | `110,054 B` | `0` |
| `esb_ptx` | `esp32s3` | `0x3FC9_527E` | `0x3FCB_0000` | `109,954 B` | `0` |
| `ble_sniffer` | `esp32s3` | `0x3FC9_D34E` | `0x3FCB_0000` | `76,978 B` | `0` |
| `css_deep_rx` | `esp32s3` | `0x3FCA_3ED2` | `0x3FCB_0000` | `49,454 B` | `0` |
| `multich_tx` | `esp32s3` | `0x3FCA_5232` | `0x3FCB_0000` | `44,494 B` | `0` |
| `cc2510_rx` | `esp32s3` | `0x3FCA_B732` | `0x3FCB_0000` | `18,638 B` | `0` |
| `link_peer` | `esp32s3` | `0x3FCA_C6EA` | `0x3FCB_0000` | `14,614 B` | `0` |
| `link_node` | `esp32s3` | `0x3FCA_C74A` | `0x3FCB_0000` | `14,518 B` | `0` |
| `bridge` | `esp32s3` | `0x3FCA_CF22` | `0x3FCB_0000` | `12,510 B` | `0` |
| `ofdm_turbo_rx` | `esp32s3` | `0x3FCA_F0AE` | `0x3FCB_0000` | `3,922 B` | `0` |
| `ofdm_turbo_tx` | `esp32s3` | `0x3FCA_F246` | `0x3FCB_0000` | `3,514 B` | `0` |
| `multich_rx` | `esp32s3` | `0x3FCA_F722` | `0x3FCB_0000` | `2,270 B` | `0` |
