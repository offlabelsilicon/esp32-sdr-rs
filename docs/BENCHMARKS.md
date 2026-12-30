# Benchmarks & Verification Report

All numbers below were measured on physical `ESP32-S3-N8R2` (`240 MHz` LX7, release LTO) and classic `ESP32-D0WD` (`240 MHz` LX6, RX-only) hardware using current production binaries, except the two optional `CC2510 TURBO-4M/2M` rows marked `*(baseline)*`.

## 1. Measurement Setup

- **Timing:** DSP kernels use the `240.000 MHz` `CCOUNT` cycle counter (`4.167 ns`/cycle). OTA RTT and turnaround use `SYSTIMER_UNIT0` (`16.000 MHz`) or `CCOUNT` latched on the hardware DMA `WRITE_INDEX` edge.
- **Overrun accounting:** Circular RX streams use exact elapsed-`CCOUNT` whole-lap detection (catches stalls `>= 1` full DMA ring lap instead of wrapping modulo `16,384`).
- **Metrics:** **PDR** counts strictly CRC-valid (and AES-128-CCM MIC-valid) frames; **goodput** counts application payload bytes/s only; **MER** is equalized OFDM subcarrier quality; **ToF std** is single-shot two-way timing jitter (`1 ns ≈ 30 cm` one-way).

---

## 2. ESP32-S3 DSP & Crypto Microbenchmarks

![ESP32-S3 Scalar vs. 128-bit PIE SIMD microbenchmarks](plots/dsp_speedup.png)

Measured via `scan_rtsa` boot self-test (`ScalarAccel` vs. `PieAccel` 128-bit PIE SIMD & hardware AES-128):

| Operation | Scalar | PIE SIMD / HW | Speedup | Accuracy vs. Scalar |
| :--- | ---: | ---: | ---: | :--- |
| `fft64` (64-pt complex FFT) | `63.7 us` | `17.6 us` | `3.6x` | `err <= 6 LSB` (`-68.7 dB` RMS) |
| `fft256` (256-pt complex FFT) | `332.1 us` | `68.3 us` | `4.9x` | `err <= 32 LSB` (`-66.2 dB` RMS) |
| `fft512` (512-pt complex FFT) | `792.1 us` | `169.7 us` | `4.7x` | `err <= 72 LSB` (`-65.2 dB` RMS) |
| `K=7, R=1/2` soft Viterbi (32 B) | `1,687 us` | `180 us` (`i8`; `247 us` `s16`) | `9.4x` | Bit-exact |
| Fused CSS `dechirp512 + FFT + peak` | `1,059 us` | `183 us` | `5.8x` | Exact bin match |
| Chase-Combining HARQ (2,048 LLRs) | — | `3.0 us` | — | Bit-exact saturating add |
| AES-128 single block (`HW AES`) | — | `2.42 us` | — | FIPS-197 exact (`0` SW AES syms) |
| AES-128-CCM (192 B payload) | — | `~68 us` | — | RFC 3610 exact |

*Host crypto (`sdr-link`, release):* RustCrypto `ccm 0.5` + `BlockEncrypt` runs at `39.7 ns` per 32 B block (`~2x` faster than the prior hand-rolled implementation) with `0` software AES symbols linked on ESP32-S3.

---

## 3. Wideband RTSA & PLL Tuning (`scan_rtsa`)

| Capability | Measured Result | Notes |
| :--- | :--- | :--- |
| **`80 MS/s` RTSA** | **`15,004–15,008 sweeps/s`** (`64–65 us`/sweep) | Fixed LO `2,441 MHz`, `±35 MHz` span, `0` hops, dual-core `2 x 256-pt` PIE FFT (`7–8 us` DMA + `55–56 us` FFTs) at `DEFAULT_RX_GAIN_PCT = 37%` (`idx 30`) |
| **Direct `regi2c` PLL + `5/6` LO** | **`1,842–2,790 MHz`** locked | `381.47 Hz` (`5/6`) / `457.76 Hz` (direct) step; EU DECT Ch 0 `1,897,343,826 Hz` (`174 Hz` offset), `2,441,000,061 Hz` (`61 Hz` offset) |
| **ROM fast-hop (`fast_tune_khz`)** | **`~603–618 us`/hop** | Fractional kHz + automatic `5/6` divider switching (`< 2,210 MHz` ↔ `2.4 GHz`) |
| **Native USB-OTG SDR (`otg_sdr` + `sdr-otg`)** | **`400 kS/s`** `rtl_tcp`, **`80 MHz`** RTSA, **`80 MS/s`** SigMF burst | Core 0 IRAM CIC-1 decimator (`16 MS/s / 40`, `ovr = 0`) + Core 1 DWC2 Bulk IN; `16,383`-sample (`204.8 us`, `±35 MHz`) one-shot burst capture |

---

## 4. Interoperable 2.4 GHz Protocols (ESP32-S3 Live OTA)

![Live silicon before vs. after comparison across ESP32-S3 and classic ESP32](plots/ota_before_after.png)
*Head-to-head live silicon comparison (`ea9a2e0` baseline vs. current build): throughput speedups, delivery rates (including open single-core A/B dips), stall/latency reductions, and native `40 MS/s` `CC2510 TURBO-10M` progression.*

![ESP32-S3 over-the-air performance envelope](plots/rf_envelope.png)

| Protocol & Apps | Mode / Rate | Live OTA Result | Overruns |
| :--- | :--- | :--- | ---: |
| **TI CC2510** (`cc2510_rx` / `tx`) | `TURBO-1M` GFSK (`16 MS/s`) | **`2,422–2,425 pkt/s`** (`99.8–99.9%` PDR, `0` drops, recovers cleanly on mid-TX cold boot) | `0` |
| **TI CC2510 RTT** (`cc2510_ping` / `pong`) | `TURBO-10M` (`40 MS/s` native RX & TX) | **`2,457–2,571 RTT/s`** (`94.4–95.8%` PDR), **`290–291 us` min / `328–329 us` avg RTT**, `128 us` min turnaround (`+94%` vs `ea9a2e0`, `+54%` vs pre-refactor `80M`) | `2` (ping); `0–3` steady (pong) |
| **TI CC2510 RTT** *(baseline)* | `TURBO-4M` (`4 Mbps`) | `1,228 RTT/s` (`98.6%` PDR), `570 us` min / `718 us` avg RTT | `0` |
| **TI CC2510 RTT** *(baseline)* | `TURBO-2M` (`2 Mbps`) | `816 us` min / `943 us` avg RTT (`98.8%` PDR) | `0` |
| **Nordic ESB** (`esb_prx` / `ptx`) | `1 Mbps` 2-GFSK + Auto-ACK | **`1,039–1,105 ack/s`** (**`99.3–99.9%`** ACK), `836–852 us` min / `884–936 us` avg RTT, `342 us` min turnaround | `0` steady (`2` boot) |
| **IEEE 802.15.4** (`zigbee_peer` + `bridge`) | `250 kbps` O-QPSK DSSS + Imm-ACK | **`36/36` (`100.0%`)** across full `22–127 B` MTU (`2.56 ms` @ `22 B` .. **`5.90 ms` min / `5.95 ms` avg @ `127 B`**, `25 dB` SNR) | `0` |
| **BLE** (`ble_sniffer`) | `LE 1M` / `LE 2M` (ch 37/38/39) | Paired TX/RX CRC-24 valid `ADV_NONCONN` beacons (`8/8` in 5 s, `9–24 dB` SNR, `0 kHz` CFO) | `0` |
| **Host Bridge** (`bridge` + `sdr_bridge.py`) | `921.6k` UART0 COBS+CRC16 (`bridge-usb-jtag` compile-only) | **`17.6–18.2 ms`** 83-bin ISM scan; Ports 0–2 config/RPC; **`36/36`** Port 2 Zigbee Imm-ACK | `0` |

---

## 5. Custom Adaptive Link (`sdr-link`), FDM & Radar (ESP32-S3 Live OTA)

![sdr-link adaptive MCS staircase, encrypted CSA hop, and live SACK goodput](plots/sdr_link_adaptive.png)
*Left: host simulation (lossless frames) driving the real `LinkController` (`AES-128-CCM`) across a scripted fade and encrypted 3-frame CSA hop (`ch 75 -> 18`). Right: live ESP32-S3 authenticated SACK goodput.*

![Live over-the-air ESP32-S3 signal gallery](plots/waveforms_4panel.png)
*Live `2,475 MHz` captures (`--features ota-dump`): 64-QAM OFDM (`22.3 dB` MER), sub-noise CSS SF10 dechirp peak, 4-protocol fixed-LO FDM spectrum, and `80 MS/s` ZC-256 indoor CIR.*

![Fixed-point K=7 Viterbi FEC and sub-noise CSS SF8/SF9/SF10 waterfalls](plots/fec_css_waterfalls.png)
*Controlled AWGN Monte-Carlo waterfalls generated from `#![no_std]` `sdr-core` Viterbi and `sdr-link` `CssDeepModem` (`cargo xtask demo --plot`).*

### Dedicated Throughput, Adaptive Packet-Radio NIC & Sub-Noise Sensitivity (`ofdm_turbo_*`, `link_modem`, `css_deep_*`)

| Apps | PHY Profile | Payload | Live ESP32-S3 OTA Result | Overruns |
| :--- | :--- | ---: | :--- | ---: |
| `ofdm_turbo_rx` / `tx` | `MSK-4M` (dual-core SACK + ASM LPF3) | `160 B` / var | Up to **`636 kbps`** post-ASM LPF3 (`360–410 kbps` pre-branch baseline, `572–598/640` ACK) | `0–3` |
| `ofdm_turbo_rx` / `tx` | `OFDM-64QAM` (SACK + HARQ + PIE demap) | `226–654 B` | Up to **`444 kbps`** (`345–394 kbps` @ `226 B`, **`98.6–100.0%` ACK**, `16–22 dB` MER, live HARQ) | `0` |
| `ofdm_turbo_rx` / `tx` | `OFDM-16QAM` (dual-core SACK) | `160 B` | **`296–337 kbps`** (**`99.5–100.0%` ACK**) | `0` |
| `link_modem` (`sdr-tun` / `--usb-ncm`) | Encrypted `1,280 B` IPv4/IPv6 SAR (`OFDM-64Q` / `MSK-4M`) | `1,280 B` IP | **`359 kbps`** `OFDM-64QAM` SAR (`100%` delivery) / **`389 kbps`** `MSK-4M` SAR (`~1.9 ms` RTT) | `0` |
| `css_deep_rx` / `tx` | `CSS SF10` (`M=1,024`, `K=7`, incremental decode) | Encrypted | **`230–263` OK** (`~8–12 fps`), **`qdrop = 0`**, live decode to **`-17.2 dB`** at `amp=1`, `gain=100%` (`idx 82`); host 85%-PDR frontier `-16.2 dB` (`SF10`) .. `-2.0 dB` (`SF5`) | `0` |

### Single-Core 8-Tier Adaptive Transceiver (`link_node` / `link_peer`, 13–14 Rounds vs. `ea9a2e0`)

| Stage / Metric | Baseline (`ea9a2e0`) | Current Build | Notes |
| :--- | :--- | :--- | :--- |
| **SACK `OFDM-64Q`** | `35 kbps` mean | **`86.4 kbps`** mean (`64–116 kbps`, `552/560`) | `2.47x` goodput |
| **SACK `OFDM-16Q`** | `44 kbps` mean | **`88.8 kbps`** mean (`58–125 kbps`, `517/520`) | `2.02x` goodput |
| **CSA & ISM scan** | `11 ms` scan | **`11 ms`** 83-bin scan; CSA `8–10/10` & `4–5/5` | Encrypted 3-frame CSA hops |
| **`CSS-SF7`** | `32.0%` (`10–50%`) | **`80.0%`** (`104/130`, `8/10` × 13 rounds) | `+48 pp` (`2 MS/s` half-chip timing + Jacobsen CFO) |
| **`MSK-1M-FEC` / `2M` / `4M`** | `99%` / `88–92%` / `81%` | **`100.0%`** / **`97.7%`** / **`82.1%`** | `MSK-2M` `2,401 us` min RTT (`ovr = 1`) |
| **`OFDM-64Q` / `16Q` / `QPSK`** | `74.2–76.6%` / `77.6–87.1%` / `80.8–88.6%` | **`74.3%`** (`312/420`) / **`83.8%`** (`327/390`) / **`87.2%`** (`340/390`) | Restored after removing `BurstExtractor` `last_stride` reset and raising recovery gate to `8x` (`+9 dB`); `5.08 / 5.84 / 6.80 ms` min RTT |
| **`CSS-SF8`** *(open variance)* | `32.5%` | `26.9%` (`28/104`, range `0–62.5%`) | Single-core `ovr = 2–9` under whole-lap `CCOUNT` |

### Bare-Metal Hardware MAC/LL Driverless CDC-NCM NICs & Monitor (`wifi_ncm`, `ble_ncm`, `wifi_monitor`)

![Bare-metal encrypted driverless NIC benchmarks on ESP32-S3](plots/nic_benchmarks.png)

Measured on two `ESP32-S3-N8R2` boards connected to the same Linux host in isolated `ip netns` namespaces (`MTU 1280`, hardware `AES-128-CCM` + post-PHY TRNG `AES-128-CMAC` 4-message `SessionAuth`, zero `libnet80211`/`libpp`/`esp-wifi`, `mic_fail = 0`). Both boards share one `12 Mbps` Full-Speed USB hub Transaction Translator (every packet crosses that TT twice: host→TX `OUT` + RX→host `IN`). All throughputs below are **receiver goodput** (application bytes delivered to the `iperf3` server).

| Firmware & PHY Mode | Ping RTT (`0%` loss) | TCP `iperf3` Receiver Goodput | UDP `iperf3` Receiver Goodput (`-l 1200`, 5 s) | Notes / Test Conditions |
| :--- | :--- | :--- | :--- | :--- |
| **`wifi_ncm`** (`HtMcs7 65M`, HW SIFS+ACK, dynamic `6M..MCS7`) | **`4.09 ms` min / `5.17 ms` avg** (`10/10`, `56 B`) | **`2.14–3.10 Mbps`** (`-l 16K`, 10 s; `2.08 Mbps` agg `--bidir` 5 s) | **`2.20 Mbps`, `0/1,147` (`0.00%` loss, `0.79 ms` jitter)** | Shared 12 Mbps USB TT caps host RX above ~2.5 Mbps; off-channel peer reboot recovery (`>20` missed frames) verified `10/10` (`4.06 ms` min); pure 1-way UDP `300/300` (`0%` loss, `hs=1`) |
| **`ble_ncm` LE 2M** (`2 Mbps`, 37-ch CSA #2 AFH, `251 B` DLE) | **`47.8–55.0 ms` min** (`56 B`); **`88.8 ms` min** (`1,200 B`, `6/6`) | **`526 kbps`** (`-l 16K`, 10 s; `629 kbps` sender, `13` retr) | **`478 kbps`, `0/261` (`0.00%` loss @ `500k` offer)** | `100.0%` Peripheral event lock, `0` bad MIC; pure 1-way UDP `80/80` (`0%` loss) |
| **`ble_ncm` Coded `S=2`** (`500 kbps` FEC, `116 B` PDU, `0x110B` + ECO `0x6003_132C`) | **`592.8 ms` min / `597.9 ms` avg** (`6/6`, **`1,200 B`**) | **`14.1 kbps`** (`-l 4K`, 8 s; `20 KB` rx, `5` retr) | **`24.2 kbps`, `0/21` (`0.00%` loss @ `40k` offer)** | `2,806/2,806` (`100.0%`) Peripheral event lock across full run (`14`-frag SAR @ `1` PDU/event) |
| **`ble_ncm` Coded `S=8`** (`125 kbps` FEC, `76 B` PDU, `0x110A` + ECO `0x6003_132C`) | **`1,004.9 ms` min / `1,006.1 ms` avg** (`6/6`, **`1,200 B`**) | **`6.60 kbps`** (`-l 4K`, 10 s; `12 KB` rx, `4` retr) | **`14.2 kbps`, `0/11` (`0.00%` loss @ `20k` offer)** | `2,680/2,680` (`100.0%`) Peripheral event lock (`23`-frag SAR); live `S=8 -> 2M` PHY switch verified under saturated `iperf3 --bidir` TX |
| **`wifi_monitor`** (`0x6003_3000` raw RX + TX injector over USB-OTG) | — | — | — | Live `1.5 s` USB-OTG `"WMON"` capture: `28` CRC-16-valid 802.11 frames incl. `3/3` raw injected MPDUs (`Ofdm6M`, `Ofdm54M`, `HtMcs7`, `-23..-26 dBm`); Radiotap + PCAPNG bridge via `sdr-otg wifi-pcap` |

### Zero-Hop 4-Protocol Simultaneous FDM (`multich_rx` / `multich_tx`)
Fixed LO `2,475 MHz` (`0` hops, `16 MS/s` RX): `CC2510 @ -5 MHz`, `Zigbee ch 25 @ 0 MHz`, `sdr-link CCM @ +1 MHz`, `BLE ch 39 @ +5 MHz`.
- **Live (`480–600` rounds across sweeps):** **`96.9–100%`** across all 4 protocols (final `480`-round sweep: `CC2510 477/480 = 99.4%`, `BLE 476/480 = 99.2%`, `Link-CCM 471/480 = 98.1%`, `Zigbee 466/480 = 97.1%`, steady `qdrop = 1`, **`ovr = 0`**; earlier sweeps up to `100%` CC2510/BLE).

### Active Radar & Two-Way Ranging (`radar_init` / `radar_resp`)
`80 MS/s` Zadoff-Chu `ZC-256`, `355 us` fixed turnaround, single-cycle `nop.n` sled + picosecond (`10 ps` display) ToF math:
- **Production (`--features esp32s3,tx`):** **`1,139–1,143 Hz` PRF** (`1,152/1,152` valid/s, `late = 0`, `ovr = 0`), **`0.04–0.18 ns` (`1.2–5.6 cm`)** single-shot std, **`32.5–36.3 dB` PSR**, `±34.4 m/s` unambiguous Doppler.
- **`ota-dump` CIR capture:** `996 Hz` median (`927–1,091 Hz`), `12,544/15,711` (`79.8%`) valid, `0.1 ns` std in `10/12` windows (`2` wrap outliers at `198 ns`), 24-tap indoor CIR to `-46 dB` (`12.5 ns` / `3.75 m` spacing).

---

## 6. Classic ESP32 (`ESP32-D0WD`, RX-Only)

Single 64 KiB MAC dump aperture (`0x3FFE_8000`, `16,320` words = `1.020 ms` @ `16 MS/s`), Core 0 capture / Core 1 DSP:

| App | Protocol | Capture Rate | RX Duty | Live Silicon Result |
| :--- | :--- | ---: | ---: | :--- |
| `esp32_dect_rx` | ETSI EU DECT (`1880–1900 MHz`, `4 MS/s` decimated) | **`691.0 snaps/s`** | `~70.0%` | **`938` CRC-OK A-field frames / 15 s** (`310+318+310`), **`0` SPSC drops** across `1,469` bursts (`rfpi=<redacted>`) |
| `esp32_esb_rx` | Nordic ESB (`1 Mbps` 2-GFSK, `2.4 GHz`) | `586–605 snaps/s` | `~60–62%` | Capture loop verified (`ok_pkts=0` with no active ESB transmitter; OTA decode not re-tested on current build; baseline was `605.7 snaps/s`, `62.0%` duty against a 2.4 GHz HID peripheral) |

---

## 7. Release ELF Memory & Crypto Audit

![ESP32-S3 DRAM/DMA bank map and ELF .bss headroom](plots/sram_dma_map.png)

All release LTO ELFs (`cargo xtask build all --tx` plus USB-OTG / CDC-NCM targets) verified via `xtensa-*-elf-nm` for `_bss_end < DMA_BASE` (`0x3FFE_8000` ESP32; `0x3FCB_0000` ESP32-S3) and `0` linked software AES symbols on ESP32-S3:

| Binary | Target | `_bss_end` | DMA Base | Free Below DMA | SW AES Syms |
| :--- | :--- | :--- | :--- | ---: | ---: |
| `esp32_esb_rx` | `esp32` | `0x3FFB_36BB` | `0x3FFE_8000` | `215,365 B` | N/A |
| `esp32_dect_rx` | `esp32` | `0x3FFD_534B` | `0x3FFE_8000` | `76,981 B` | N/A |
| `css_deep_tx` | `esp32s3` | `0x3FC8_DE82` | `0x3FCB_0000` | `139,646 B` | `0` |
| `zigbee_peer` | `esp32s3` | `0x3FC8_E4CE` | `0x3FCB_0000` | `138,034 B` | `0` |
| `cc2510_tx` | `esp32s3` | `0x3FC8_EB26` | `0x3FCB_0000` | `136,410 B` | `0` |
| `radar_init` | `esp32s3` | `0x3FC8_FAD6` | `0x3FCB_0000` | `132,394 B` | `0` |
| `radar_resp` | `esp32s3` | `0x3FC9_1C0E` | `0x3FCB_0000` | `123,890 B` | `0` |
| `cc2510_ping` / `cc2510_pong` | `esp32s3` | `0x3FC9_211E` | `0x3FCB_0000` | `122,594 B` | `0` |
| `scan_rtsa` | `esp32s3` | `0x3FC9_41FA` | `0x3FCB_0000` | `114,182 B` | `0` |
| `esb_prx` | `esp32s3` | `0x3FC9_592A` | `0x3FCB_0000` | `108,246 B` | `0` |
| `esb_ptx` | `esp32s3` | `0x3FC9_598E` | `0x3FCB_0000` | `108,146 B` | `0` |
| `otg_sdr` (`+bridge-usb-otg`) | `esp32s3` | `0x3FC9_6EE2` | `0x3FCB_0000` | `102,686 B` | `0` |
| `ble_sniffer` | `esp32s3` | `0x3FC9_DA5E` | `0x3FCB_0000` | `75,170 B` | `0` |
| `wifi_monitor` (`+bridge-usb-otg`) | `esp32s3` | `0x3FCA_2682` | `0x3FCB_0000` | `55,678 B` | `0` |
| `css_deep_rx` | `esp32s3` | `0x3FCA_488A` | `0x3FCB_0000` | `46,966 B` | `0` |
| `ble_ncm` (`+bridge-usb-ncm`) | `esp32s3` | `0x3FCA_4C16` | `0x3FCB_0000` | `46,058 B` | `0` |
| `multich_tx` | `esp32s3` | `0x3FCA_5932` | `0x3FCB_0000` | `42,702 B` | `0` |
| `wifi_ncm` (`+bridge-usb-ncm`) | `esp32s3` | `0x3FCA_716E` | `0x3FCB_0000` | `36,498 B` | `0` |
| `bridge` | `esp32s3` | `0x3FCA_B09A` | `0x3FCB_0000` | `20,326 B` | `0` |
| `cc2510_rx` | `esp32s3` | `0x3FCA_BE3A` | `0x3FCB_0000` | `16,838 B` | `0` |
| `link_peer` | `esp32s3` | `0x3FCA_BF02` | `0x3FCB_0000` | `16,638 B` | `0` |
| `link_node` | `esp32s3` | `0x3FCA_BF52` | `0x3FCB_0000` | `16,558 B` | `0` |
| `ofdm_turbo_rx` | `esp32s3` | `0x3FCA_CB46` | `0x3FCB_0000` | `13,498 B` | `0` |
| `ofdm_turbo_tx` | `esp32s3` | `0x3FCA_DDDE` | `0x3FCB_0000` | `8,738 B` | `0` |
| `link_modem` (`+bridge-usb-ncm`) | `esp32s3` | `0x3FCA_F3E2` | `0x3FCB_0000` | `3,102 B` | `0` |
| `multich_rx` | `esp32s3` | `0x3FCA_FDBA` | `0x3FCB_0000` | `582 B` | `0` |
