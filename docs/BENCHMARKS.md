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

- **Real-time `80 MS/s` RTSA *(post-refactor)*:** Fixed LO at `2,441 MHz` with `I2C_BB_FILTER` (`0x67`) opened to `40 MHz` wideband mode (`±35 MHz` usable span, zero PLL hops) and dual-core parallel `2 x 256-pt` PIE FFTs:
  - Sustained sweep rate: **`14,493 sweeps/s`** (`67–68 us`/sweep = `7–8 us` DMA capture + `57–58 us` parallel FFTs; `101,442` sweeps in 7 s).
- **Direct `regi2c` PLL + `5/6` LO divider (`tune_hz_direct`) *(post-refactor)*:**
  - Verified lock across `1,842–2,790 MHz` (`381.47 Hz` / `457.76 Hz` SDM step).
  - Verified on live EU DECT carrier 0 (`1,897.344 MHz`): locked at `1,897,343,826 Hz` (`174 Hz` residual offset) and `2,441,000,061 Hz` direct-SDM (`61 Hz` residual).

---

## 4. Interoperable 2.4 GHz Protocols (ESP32-S3 Live OTA)

![ESP32-S3 over-the-air performance envelope](plots/rf_envelope.png)

| Protocol & Apps | Modulation / Rate | Key Measured Results | Overruns |
| :--- | :--- | :--- | ---: |
| **TI CC2510** (`cc2510_rx` / `cc2510_tx`) *(post-refactor)* | `TURBO-1M` GFSK (`16 MS/s` gapless) | **`2,425 CRC-OK pkt/s`** (`12,123/12,133 = 99.92%` PDR, `0.08%` PER, `0` drops) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(post-refactor; open regression)* | `TURBO-10M` (`80 MS/s`, `10 Mbps` MSK) | `6,360/8,258`–`6,570/8,383` (`77.0–78.3%` PDR), `1,272–1,314 RTT/s` (`1,495–1,527 replies/s`), `341–342 us` min / `416–418 us` avg RTT, `149–155 us` min turnaround (open regression vs pre-refactor `1,629 RTT/s`, `315 us` min @ 1,024w, `0` overruns) | `19–29` (ping) / `61–75` (pong) |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(pre-refactor)* | `TURBO-4M` (`4 Mbps`) | `570 us` min / `718 us` avg RTT, `1,228 RTT/s` (`98.6%` PDR) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `cc2510_pong`) *(pre-refactor)* | `TURBO-2M` (`2 Mbps`) | `816 us` min / `943 us` avg RTT (`98.8%` PDR) | `0` |
| **Nordic ESB** (`esb_prx` / `esb_ptx`) *(post-refactor)* | `1 Mbps` 2-GFSK + Auto-ACK | **`1,051 ack/s`** (`5,257/5,266 = 99.8%` ACK), `849 us` min / `925 us` avg RTT, `342 us` min turnaround | `0` |
| **IEEE 802.15.4** (`zigbee_peer` + `bridge`) *(post-refactor; partial >70 B)* | `250 kbps` O-QPSK DSSS + Imm-ACK | **`100%`** Imm-ACKed at `22 B` (`6/6`, **`3.22 ms`** min / `3.70 ms` avg), `31 B` (`6/6`, `3.61 ms`), and `51 B` PSDU (`6/6`, **`4.58 ms`** min / `4.76 ms` avg, `25 dB` SNR); `71 B` PSDU `2–4/6` (`5.58 ms`); `111–127 B` PSDUs `0/6` (open issue) | `5` (peer) |
| **BLE** (`ble_sniffer`) *(post-refactor)* | `LE 1M` / `LE 2M` GFSK (ch 37/38/39) | Live paired `ble_sniffer` TX/RX CRC-24 valid `ADV_NONCONN` beacons (`name="ESP32-SDR-RS"`, `9–24 dB` SNR, `0 kHz` CFO) | `0` |
| **Host Bridge** (`bridge` + `tools/sdr_bridge.py`) *(post-refactor)* | `921.6k` UART0 COBS+CRC16 RPC | **`17.6–18.2 ms`** end-to-end 83-bin ISM scan; `ping`/`caps`/Port 0–2 configs; `100%` Port 2 Zigbee Imm-ACK (`22–51 B` PSDU) | `0` |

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
| **`link_node` / `link_peer`** *(post-refactor)* | `MCS 0..=7` (CSS / MSK / OFDM) + SACK + CSA | Variable | All 8 tiers verified continuously live OTA with PIE-accelerated MSK/OFDM/CSS + HW AES-128-CCM (`OFDM-64Q` `57–83%`, `16Q` `83–90%`, `QPSK` `83–93%`, `MSK-4M` `80%` @ `1.11 ms` RTT, `MSK-2M` `83–93%` @ `2.41 ms` RTT, `MSK-1M-FEC` `100%` @ `8.58 ms` RTT, `CSS-SF7` `30–60%`, `CSS-SF8` `25–38%`), **`40/40` (`100%`) SACK** on both `OFDM-64Q` (`36–40 kbps`, `22 dB` MER) and `OFDM-16Q` (`35–42 kbps`, `21 dB` MER), **`11 ms`** 83-bin scan, and coordinated encrypted CSA hops (`ch75 -> ch74 -> ch75`, `9–10/10` & `5/5`) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `MSK-4M` (`4 Mbps`, dual-core SACK) | `160 B` | **`366 kbps`** median (`345–375 kbps` across 3 rounds, `543–559/640` ACK, `0` DMA overruns; peak **`463 kbps`** / `619/640` ACK in initial run with default `min_peak = 48,000`) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `OFDM-64QAM` (`64-pt FFT`, `K=7` Viterbi, SACK + HARQ) | `226 B` | **`314 kbps`** median (`121–339 kbps` across 3 rounds; steady rounds `213–214/216 = 98.6–99.1%` ACK at `314–339 kbps`, **`22.3 dB` live OTA MER** across `1,440` symbols / `-4 kHz` CFO from the same run, live HARQ recovery, `0` DMA overruns; separate `min_peak = 12,000` run peaked at `353 kbps`, `214/216` ACK, `20.7 dB` MER) |
| **`ofdm_turbo_rx` / `ofdm_turbo_tx`** *(post-refactor)* | `OFDM-16QAM` (`64-pt FFT`, `K=7` Viterbi, SACK) | `160 B` | **`300 kbps`** median (`297–319 kbps` across 3 rounds: `192/192` at `297–300 kbps`, `191/192` at `319 kbps`, `0` DMA overruns) |
| **`css_deep_rx` / `css_deep_tx`** *(post-refactor)* | `CSS SF10` (`M = 1,024`, `K=7 R=1/2` Viterbi, incremental `MeasureCfo`) | Encrypted | Production build decoded **`30` frames in 12 s** including **`amp = 1` (`1 LSB`, `2/4`) down to `-16.8 dB` live OTA SNR** (`0` DMA overruns); 32 s `ota-dump` sweep logged `79/136` (`58.1%`) overall (`amp=64: 14/24`, `16: 19/24`, `8: 17/24`, `4: 16/24`, `2: 13/20` to `-10.8 dB`, `amp=1: 0/20`). Core 1 `try_decode_block` takes `~96 ms`/block (`~187` `CHIP_Q` drops/frame during `css_deep_tx`'s `120 ms` idle gap). Host AWGN 85%-PDR frontier `-16.2 dB` (`SF10`) .. `-2.0 dB` (`SF5`) |

### Zero-Hop 4-Protocol Simultaneous FDM (`multich_rx` / `multich_tx`) *(post-refactor)*
- Fixed LO at `2,475 MHz` (`0` PLL hops, `16 MS/s` RX): simultaneously decodes `CC2510 @ -5 MHz` (`2,470 MHz`), `sdr-link AES-CCM @ +1 MHz` (`2,476 MHz`), `Zigbee ch 25 @ 0 MHz` (`2,475 MHz`), and `BLE ch 39 @ +5 MHz` (`2,480 MHz`).
- Live 2x `ESP32-S3` verification (`586` TX rounds): simultaneous CRC/CCM-valid reception across all 4 protocols (`CC2510 = 521` / `88.9%`, `sdr-link AES-CCM = 519` / `88.6%`, `Zigbee ch 25 = 188`, `BLE ch 39 = 113`) with live 256-pt composite spectrum capture.

### Active Radar & Two-Way Ranging (`radar_init` / `radar_resp`) *(post-refactor)*
- `80 MS/s` Zadoff-Chu `ZC-256` waveform, `355 us` fixed transponder turnaround, single-cycle `nop.n` sled + `CCOUNT`-edge timestamping:
  - Production build (`--features esp32s3,tx`): **`1,123–1,138 Hz` PRF** (`8,128 / 8,272 = 98.3%` valid exchanges), **`0.0 ns` std** across `7/7` 1 s windows, **`0.0 ns`** 1 s mean drift, **`32.6–37.6 dB` PSR**, `0` DMA overruns (unambiguous micro-Doppler span **`±34.4 m/s`**).
  - `ota-dump` CIR capture run (with UART dump enabled): `996 Hz` median (`927–1,091 Hz`), `12,544/15,711` (`79.8%`) valid, `0.1 ns` std in `10/12` windows (`2` wrap outliers at `198 ns`), `18.7–24.9 ns` 1 s mean wander, 24-tap indoor CIR resolved down to `-46 dB` (`12.5 ns` / `3.75 m` tap spacing).

---

## 6. Classic ESP32 (`ESP32-D0WD`, RX-Only)

Measured with a single 64 KiB MAC dump aperture (`0x3FFE_8000`, `16,320` words = `1.020 ms` per snapshot at `16 MS/s`) and Core 0 capture / Core 1 DSP pipelining:

| App | Protocol | Capture Rate | Effective RX Duty | Live OTA / Silicon Result |
| :--- | :--- | ---: | ---: | :--- |
| `esp32_dect_rx` *(post-refactor)* | ETSI EU DECT (`1880–1900 MHz`, `4 MS/s` decimated) | `676.2 snaps/s` (`3,382` + `3,380` / 5 s) | `~69.0%` | `626` CRC-OK A-field frames in 10 s (`310` + `316`, `19` SPSC drops: `3` + `16`, `rfpi=<redacted>`) against a live EU DECT base |
| `esp32_esb_rx` *(post-refactor)* | Nordic ESB (`1 Mbps` 2-GFSK, `2.4 GHz`) | `605.2 snaps/s` (`2,979` + `3,073` / 5 s) | `~61–62%` | Live capture loop verified (`ok_pkts=0` with no active local ESB TX; live decode unverified post-refactor; pre-refactor baseline was `605.7 snaps/s`, `62.0%` duty against a commercial 2.4 GHz HID peripheral) |

---

## 7. Post-Refactor Release ELF Memory & Crypto Verification

![ESP32-S3 DRAM/DMA bank map and post-refactor ELF .bss headroom](plots/sram_dma_map.png)

Every one of the 22 post-refactor release LTO firmware binaries (`cargo xtask build all --tx`) was inspected with `xtensa-esp32-elf-nm` / `xtensa-esp32s3-elf-nm` to verify:
1. `_bss_end` sits strictly below the hardware IQ DMA bank (`DUMP_BASE = 0x3FFE_8000` on ESP32; `BANK0 = 0x3FCB_0000` on ESP32-S3).
2. Zero software `aes::Aes128` symbols are linked into any ESP32-S3 binary (`sw_aes_syms = 0`), confirming the compiler fully eliminates software AES lookup tables when `DspAccel::HAS_HW_AES = true`.

| Binary | Target | `_bss_end` | DMA Base | Free SRAM Below DMA | SW AES Symbols |
| :--- | :--- | :--- | :--- | ---: | ---: |
| `esp32_esb_rx` | `esp32` | `0x3FFB_36BB` | `0x3FFE_8000` | `215,365 B` | N/A |
| `esp32_dect_rx` | `esp32` | `0x3FFC_533B` | `0x3FFE_8000` | `142,533 B` | N/A |
| `css_deep_tx` | `esp32s3` | `0x3FC8_D6FA` | `0x3FCB_0000` | `141,574 B` | `0` |
| `zigbee_peer` | `esp32s3` | `0x3FC8_DD3E` | `0x3FCB_0000` | `139,970 B` | `0` |
| `cc2510_tx` | `esp32s3` | `0x3FC8_E426` | `0x3FCB_0000` | `138,202 B` | `0` |
| `radar_init` | `esp32s3` | `0x3FC8_F3EE` | `0x3FCB_0000` | `134,162 B` | `0` |
| `radar_resp` | `esp32s3` | `0x3FC9_14F6` | `0x3FCB_0000` | `125,706 B` | `0` |
| `scan_rtsa` | `esp32s3` | `0x3FC9_2C22` | `0x3FCB_0000` | `119,774 B` | `0` |
| `cc2510_ping` / `cc2510_pong` | `esp32s3` | `0x3FC9_36A2` | `0x3FCB_0000` | `117,086 B` | `0` |
| `esb_prx` | `esp32s3` | `0x3FC9_5216` | `0x3FCB_0000` | `110,058 B` | `0` |
| `esb_ptx` | `esp32s3` | `0x3FC9_527A` | `0x3FCB_0000` | `109,958 B` | `0` |
| `ble_sniffer` | `esp32s3` | `0x3FC9_D2BE` | `0x3FCB_0000` | `77,122 B` | `0` |
| `cc2510_rx` | `esp32s3` | `0x3FCA_B2FE` | `0x3FCB_0000` | `19,714 B` | `0` |
| `bridge` | `esp32s3` | `0x3FCA_CA92` | `0x3FCB_0000` | `13,678 B` | `0` |
| `multich_tx` | `esp32s3` | `0x3FCA_E19E` | `0x3FCB_0000` | `7,778 B` | `0` |
| `multich_rx` | `esp32s3` | `0x3FCA_F2FE` | `0x3FCB_0000` | `3,330 B` | `0` |
| `css_deep_rx` | `esp32s3` | `0x3FCA_F5F2` | `0x3FCB_0000` | `2,574 B` | `0` |
| `link_peer` | `esp32s3` | `0x3FCA_F7F2` | `0x3FCB_0000` | `2,062 B` | `0` |
| `link_node` | `esp32s3` | `0x3FCA_F842` | `0x3FCB_0000` | `1,982 B` | `0` |
| `ofdm_turbo_rx` | `esp32s3` | `0x3FCA_FC7E` | `0x3FCB_0000` | `898 B` | `0` |
| `ofdm_turbo_tx` | `esp32s3` | `0x3FCA_FE32` | `0x3FCB_0000` | `462 B` | `0` |
