# Benchmarks & Verification Report

This document records factual measurements collected on physical ESP32-S3 and classic ESP32 hardware alongside current post-refactor build and memory verification.

> **Measurement Provenance Note**
> The ESP32-S3 live over-the-air (OTA) and DSP microbenchmark tables in Sections 2–5 were measured on physical silicon during initial bring-up **before** the modular crate/HAL refactor (`v0.1` architecture split into `crates/*`, `firmware/src/hal/`, and `firmware/src/bin/`). Section 6 (classic ESP32 live silicon RX) and Section 7 (all 22 release ELFs `.bss` SRAM headroom and HW-AES symbol checks) were measured directly on the **current post-refactor** binaries. Any additional post-refactor re-measurements are explicitly tagged *(post-refactor)*.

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
| 64-pt complex FFT (`fft64`) | `61.4 us` | `16.7 us` | `3.7x` | `-68.7 dB` RMS error |
| 256-pt complex FFT (`fft256`) | `319.5 us` | `69.5 us` | `4.6x` | `-66.2 dB` RMS error |
| 512-pt complex FFT (`fft512`) | `764.7 us` | `157.7 us` | `4.9x` | `-65.2 dB` RMS error |
| `K=7, R=1/2` soft Viterbi (32 B decoded) | `1,692 us` | `188 us` (`i8` PIE) | `9.0x` | Bit-exact |
| Fused CSS `dechirp512 + FFT + peak` | `1,036 us` | `183 us` | `5.7x` | Exact bin match |
| Chase-Combining HARQ (2,048 LLRs) | — | `3.0 us` | — | Bit-exact saturating add |
| AES-128 single block (`HW AES` peripheral) | — | `2.45 us` | — | FIPS-197 exact |
| AES-128-CCM (192 B payload encrypt/decrypt) | — | `~68 us` | — | RFC 3610 exact |

*Host crypto comparison (`sdr-link` benchmark, release mode):* Replacing the original hand-rolled CCM routine with audited RustCrypto `ccm 0.5` + `BlockEncrypt` adapter reduced per-frame overhead on host by ~2x (`39.7 ns` vs `77.3 ns` per 32-byte block) while keeping zero software AES symbols linked in ESP32-S3 firmware (`sw_aes_syms = 0`, see Section 7).

---

## 3. Wideband Spectrum Analysis & PLL Tuning (`scan_rtsa`)

- **Real-time `80 MS/s` RTSA:** Fixed LO at `2,441 MHz` with `I2C_BB_FILTER` (`0x67`) opened to `40 MHz` wideband mode (`±35 MHz` usable span, zero PLL hops) and dual-core parallel `2 x 256-pt` PIE FFTs:
  - Sustained sweep rate: **`15,000 sweeps/s`** (`65 us`/sweep = `8 us` DMA capture + `55–56 us` parallel FFTs).
- **Direct `regi2c` PLL + `5/6` LO divider (`tune_hz_direct`):**
  - Verified lock across `1,842–2,790 MHz` (`381.47 Hz` / `457.76 Hz` SDM step).
  - Verified on live EU DECT carrier 0 (`1,897.344 MHz`): locked at `1,897,343,826 Hz` (`174 Hz` residual offset).

---

## 4. Interoperable 2.4 GHz Protocols (ESP32-S3 Live OTA)

![ESP32-S3 over-the-air performance envelope](plots/rf_envelope.png)

| Protocol & Apps | Modulation / Rate | Key Measured Results | Overruns |
| :--- | :--- | :--- | ---: |
| **TI CC2510** (`cc2510_rx` / `cc2510_tx`) | `TURBO-1M` GFSK (`16 MS/s` gapless) | `2,493 CRC-OK pkt/s`, `99.92%` PDR (`0.08%` PER) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) | `TURBO-10M` (`80 MS/s`, `10 Mbps` MSK) | `335–337 us` min RTT (`315 us` @ 1,024-word chunk), `396–400 us` avg RTT, `148–151 us` turnaround, `1,629 RTT/s` (`3,258 pkt/s` bidir) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) | `TURBO-4M` (`4 Mbps`) | `570 us` min / `718 us` avg RTT, `1,228 RTT/s` (`98.6%` PDR) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) | `TURBO-2M` (`2 Mbps`) | `816 us` min / `943 us` avg RTT (`98.8%` PDR) | `0` |
| **Nordic ESB** (`esb_prx` / `esb_ptx`) | `1 Mbps` 2-GFSK + Auto-ACK | `818 us` min / `937 us` avg RTT, `335 us` min turnaround, `996 ack/s` (`98.8%` PDR) | `0` |
| **IEEE 802.15.4** (`zigbee_peer` + `bridge`) | `250 kbps` O-QPSK DSSS + Imm-ACK | `10/10` (`100%`) Imm-ACKed, `4.01 ms` min RTT (`22 B`), `5.07 ms` (`51 B` PSDU), `25 dB` SNR; decoded live ambient 802.15.4/Thread traffic | `0` |
| **BLE** (`ble_sniffer`) | `LE 1M` / `LE 2M` GFSK (ch 37/38/39) | `18/18` (`100%`) CRC-24 valid software-modulated & demodulated beacons (`9–18 dB` SNR) | `0` |
| **Host Bridge** (`bridge` + `tools/sdr_bridge.py`) | `921.6k` UART0 COBS+CRC16 RPC | `26.5–28 ms` end-to-end 83-bin ISM scan; `100%` cross-channel `CC2510 -> sdr-link` relay; `100%` Zigbee Imm-ACK | `0` |

---

## 5. Custom Adaptive Link (`sdr-link`), FDM & Radar (ESP32-S3 Live OTA)

### Adaptive Link (`link_node` / `link_peer`, `ofdm_turbo_*`, `css_deep_*`)
All encrypted frames use AES-128-CCM (4-byte MIC + sliding-window anti-replay).

![Fixed-point K=7 Viterbi FEC and sub-noise CSS SF8/SF9/SF10 waterfalls](plots/fec_css_waterfalls.png)
*Host AWGN Monte-Carlo waterfalls generated directly from the `#![no_std]` `sdr-core` `K=7` Viterbi decoder and `sdr-link` `CssDeepModem` via `cargo xtask demo --plot`.*

| Mode & Apps | PHY Profile | Payload | Key Measured Results |
| :--- | :--- | ---: | :--- |
| **`link_node` / `link_peer`** | `MCS 0..=7` (CSS / MSK / OFDM) + CSA | Variable | All 8 tiers verified live OTA with negotiated MCS shifts, `20 ms` 83-bin spectrum scan, and coordinated encrypted CSA channel hops |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** | `MSK-4M` (`4 Mbps`, dual-core SACK) | `160 B` | **`454 kbps`** sustained authenticated goodput (`95.5%` ACK, `0` overruns) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** | `OFDM-64QAM` (`64-pt FFT`, `K=7` Viterbi, SACK) | `228 B`* | **`410–412 kbps`** sustained authenticated goodput (`100%` ACK at `410 kbps`, `20–21 dB` MER, `3.0–3.3 ms` decode time) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** | `OFDM-16QAM` (`64-pt FFT`, `K=7` Viterbi, SACK) | `160 B` | **`328 kbps`** sustained authenticated goodput (`100%` ACK) |
| **`css_deep_rx` / `css_deep_tx`** | `CSS SF10` (`M = 1,024`, `K=7 R=1/2` Viterbi) | Encrypted | `51/55` (`93%`) live OTA down to `amp = 1` (`1 LSB`) at **`-8.0 dB` SNR** (`-9.8 dB` on `SF9`), `0` overruns; host AWGN threshold `-17 dB` (`SF10`) / `-15 dB` (`SF9`) / `-12 dB` (`SF8`) |

*\*Post-refactor note:* The `ofdm_turbo_*` binaries now carry `226 B` per encrypted frame to leave 2 bytes of explicit framing headroom; live post-refactor throughput re-measurement is tracked separately.

### Zero-Hop 4-Protocol Simultaneous FDM (`multich_rx` / `multich_tx`)
- Fixed LO at `2,475 MHz` (`0` PLL hops): simultaneously modulates and sums `CC2510 @ -5 MHz`, `sdr-link AES-CCM @ +1 MHz`, and `BLE ch 39 @ +5 MHz` into one `40 MS/s` composite TX burst alongside `Zigbee ch 25 @ 0 MHz`.
- Measured rate: **`60` quad-rounds/s** with **`91–93%`** simultaneous multi-protocol decode rate.

### Active Radar & Two-Way Ranging (`radar_init` / `radar_resp`)
- `80 MS/s` Zadoff-Chu `ZC-256` waveform, `355 us` fixed transponder turnaround, `CCOUNT`-edge timestamping:
  - Sustained pulse repetition frequency (PRF): **`1,131 Hz`** (`12,736 / 12,763 = 99.79%` valid exchanges, `0` late replies, `0` DMA overruns).
  - Single-shot ToF precision: **`2.9–3.0 ns` std** (`~87–90 cm`), `0.0–0.4 ns` 1-second averaged drift stability.
  - Channel Impulse Response (CIR) tap spacing: **`12.5 ns`** (`3.75 m` range bin at `80 MS/s`).
  - Unambiguous micro-Doppler span: **`±34.2 m/s`** at `1,131 Hz` PRF (`2.4 GHz`).

---

## 6. Classic ESP32 (`ESP32-D0WD`, RX-Only)

Measured with a single 64 KiB MAC dump aperture (`0x3FFE_8000`, `16,320` words = `1.020 ms` per snapshot at `16 MS/s`) and Core 0 capture / Core 1 DSP pipelining:

| App | Protocol | Capture Rate | Effective RX Duty | Live OTA / Silicon Result |
| :--- | :--- | ---: | ---: | :--- |
| `esp32_dect_rx` *(post-refactor)* | ETSI EU DECT (`1880–1900 MHz`, `4 MS/s` decimated) | `676.8 snaps/s` (`3,384` / 5 s) | `~69.0%` | `638` CRC-OK A-field frames in 10 s (`314` + `324`, `0` steady-state drops) against a live EU DECT base (`134,304 B` app) |
| `esp32_esb_rx` *(post-refactor)* | Nordic ESB (`1 Mbps` 2-GFSK, `2.4 GHz`) | `623.8 snaps/s` (`3,119` / 5 s) | `~63.6%` | Live capture loop verified on `ESP32-D0WD` (`134,128 B` app; pre-refactor baseline was `605.7 snaps/s`, `62.0%` duty against a commercial 2.4 GHz HID peripheral) |

---

## 7. Post-Refactor Release ELF Memory & Crypto Verification

![ESP32-S3 DRAM/DMA bank map and post-refactor ELF .bss headroom](plots/sram_dma_map.png)

Every one of the 22 post-refactor release LTO firmware binaries (`cargo xtask build all --tx`) was inspected with `xtensa-esp32-elf-nm` / `xtensa-esp32s3-elf-nm` to verify:
1. `_bss_end` sits strictly below the hardware IQ DMA bank (`DUMP_BASE = 0x3FFE_8000` on ESP32; `BANK0 = 0x3FCB_0000` on ESP32-S3).
2. Zero software `aes::Aes128` symbols are linked into any ESP32-S3 binary (`sw_aes_syms = 0`), confirming the compiler fully eliminates software AES lookup tables when `DspAccel::HAS_HW_AES = true`.

| Binary | Target | `_bss_end` | DMA Base | Free SRAM Below DMA | SW AES Symbols |
| :--- | :--- | :--- | :--- | ---: | ---: |
| `esp32_esb_rx` | `esp32` | `0x3FFB_3573` | `0x3FFE_8000` | `215,725 B` | N/A |
| `esp32_dect_rx` | `esp32` | `0x3FFC_51CB` | `0x3FFE_8000` | `142,901 B` | N/A |
| `css_deep_tx` | `esp32s3` | `0x3FC8_D2C2` | `0x3FCB_0000` | `142,654 B` | `0` |
| `zigbee_peer` | `esp32s3` | `0x3FC8_D906` | `0x3FCB_0000` | `141,050 B` | `0` |
| `cc2510_tx` | `esp32s3` | `0x3FC8_DFEE` | `0x3FCB_0000` | `139,282 B` | `0` |
| `radar_init` | `esp32s3` | `0x3FC8_EFC2` | `0x3FCB_0000` | `135,234 B` | `0` |
| `radar_resp` | `esp32s3` | `0x3FC9_10B6` | `0x3FCB_0000` | `126,794 B` | `0` |
| `scan_rtsa` | `esp32s3` | `0x3FC9_27E2` | `0x3FCB_0000` | `120,862 B` | `0` |
| `cc2510_ping` / `cc2510_pong` | `esp32s3` | `0x3FC9_326A` | `0x3FCB_0000` | `118,166 B` | `0` |
| `esb_prx` | `esp32s3` | `0x3FC9_4DDE` | `0x3FCB_0000` | `111,138 B` | `0` |
| `esb_ptx` | `esp32s3` | `0x3FC9_4E42` | `0x3FCB_0000` | `111,038 B` | `0` |
| `ble_sniffer` | `esp32s3` | `0x3FC9_CE86` | `0x3FCB_0000` | `78,202 B` | `0` |
| `cc2510_rx` | `esp32s3` | `0x3FCA_AEBE` | `0x3FCB_0000` | `20,802 B` | `0` |
| `bridge` | `esp32s3` | `0x3FCA_C562` | `0x3FCB_0000` | `15,006 B` | `0` |
| `multich_tx` | `esp32s3` | `0x3FCA_DD66` | `0x3FCB_0000` | `8,858 B` | `0` |
| `link_peer` | `esp32s3` | `0x3FCA_E612` | `0x3FCB_0000` | `6,638 B` | `0` |
| `link_node` | `esp32s3` | `0x3FCA_E662` | `0x3FCB_0000` | `6,558 B` | `0` |
| `multich_rx` | `esp32s3` | `0x3FCA_E6BE` | `0x3FCB_0000` | `6,466 B` | `0` |
| `css_deep_rx` | `esp32s3` | `0x3FCA_F242` | `0x3FCB_0000` | `3,518 B` | `0` |
| `ofdm_turbo_rx` | `esp32s3` | `0x3FCA_F6CE` | `0x3FCB_0000` | `2,354 B` | `0` |
| `ofdm_turbo_tx` | `esp32s3` | `0x3FCA_FA52` | `0x3FCB_0000` | `1,454 B` | `0` |
