# Hardware & Silicon Reference (`esp32-sdr-rs`)

This document explains how `esp32-sdr-rs` drives the undocumented radio baseband, analog filter, and RF synthesizer hardware on **ESP32-S3** and **classic ESP32** directly from bare-metal Rust (`esp-hal` + `esp-phy`). It is written for software engineers who want to understand *what* the register writes in `firmware/src/hal/` do and *why* the memory layout and timing constraints exist.

---

## 1. Quick RF Primer (For Software Engineers)

- **I/Q Baseband Samples:** Instead of sampling a 2.4 GHz carrier directly (which would require a multi-GHz ADC), the radio mixes the incoming RF signal with a local oscillator (**LO**) tuned near the channel frequency, producing two orthogonal low-frequency streams: **I** (in-phase) and **Q** (quadrature, 90 degrees shifted). Together, `(I, Q)` form a complex number whose phase rotation speed tells you frequency offset (`f_signal - f_LO`) and whose magnitude tells you signal amplitude.
- **Word Packing on ESP32/ESP32-S3:** The hardware IQ dump engine writes 32-bit words into internal SRAM containing packed signed 12-bit/16-bit I and Q samples (at `16 MS/s`, `40 MS/s`, or `80 MS/s`). The TX DAC engine reads packed 32-bit I/Q words out of the same SRAM banks and upconverts them to RF around the LO.
- **PLL / SDM:** A Phase-Locked Loop (**PLL**) with a Sigma-Delta Modulator (**SDM**) generates the LO frequency by multiplying the 40 MHz crystal reference by a fine fractional ratio.

---

## 2. ESP32-S3 Bare-Metal Radio Engine

Implementation lives in `firmware/src/hal/esp32s3/`.

### 2.1 Power, Clocks, and PHY Bring-Up Without ESP-IDF / FreeRTOS
Before touching any radio register, the power domain, clock gates, and resets must be brought up cleanly (`regs::power_on()`):

| Register | Address | Operation |
| :--- | :--- | :--- |
| `SYSTIMER_CONF` | `0x6002_3000` | Set bits `31` and `30` to enable crystal-locked `16 MHz` Unit 0 ticking |
| `POWER` | `0x6000_8090` | Clear `FORCE_OFF` (`1 << 17`), wait `10 us` |
| `CLOCKS` | `0x6002_6014` | Set `RADIO_CLOCKS = 0x0078_078F \| (1 << 6)` |
| `RESETS` | `0x6002_6018` | Pulse `RADIO_RESETS = 0b10_1010_0001_1111` high then low |
| `ISOLATION` | `0x6000_8094` | Clear `FORCE_ISOLATION` (`1 << 28`) |

Next, `esp_phy::enable_phy()` runs the stock RF calibration routines, followed by `phy_wifi_enable_set(1)`. Standard channel bring-up calls `set_chanfreq(2412, 0)` (to initialize calibration tables on Wi-Fi ch 1), then `set_rf_freq_offset(0, mhz, khz)` and `stop_tx_tone(1)`, then enables the receive path via ROM functions:
- `rom_pbus_workmode()` (`0x4000_5E2C`)
- `rom_pbus_xpd_tx_off()` (`0x4000_5E50`)
- `rom_pbus_xpd_rx_on(1)` (`0x4000_5E44`)
- `rom_set_rxclk_en(1)` (`0x4000_5F10`)

### 2.2 IQ DMA SRAM Banks & the Critical Stack-Collision Rule
The ESP32-S3 baseband DMA engine can take ownership of 64 KiB internal SRAM banks via `MEMORY_USE = 0x600C_101C`:

| Bank | SRAM Address Range | Words (32-bit) | `MEMORY_USE` Bit |
| :--- | :--- | ---: | :--- |
| **Bank 0** | `0x3FCB_0000..0x3FCB_FFFF` | `16,384` | `bit 0` (`1 << 0`) |
| **Bank 1** | `0x3FCC_0000..0x3FCC_FFFF` | `16,384` | `bit 1` (`1 << 1`) |

**Two critical memory invariants:**
1. **Static `.bss` must stay below `BANK0` (`0x3FCB_0000`):** When the DMA engine owns Bank 0, it overwrites the entire 64 KiB region with raw I/Q samples. `firmware/src/boot.rs` checks the linker symbol `_bss_end` against `BANK0` on every boot and refuses to start the radio if they overlap.
2. **Never hand Bank 2+ (`0x3FCD_0000+`) to DMA blindly under `esp-hal`:** `esp-hal`'s default linker script places CPU0's stack at the top of DRAM growing downward. Using only `BANK0` and `BANK1` keeps the DMA aperture safely below CPU0's stack while still enabling full double-buffered ping-pong streaming.

![ESP32-S3 DRAM and IQ DMA bank layout](plots/sram_dma_map.png)

### 2.3 Gapless Circular RX (`16` / `40` / `80 MS/s`) and `40` / `80 MS/s` TX
- **RX Control (`CONTROL = 0x6003_3D5C`):**
  - `RUN = 1 << 31`, `TRIGGER = 1 << 19`, `DONE = 1 << 18`, `RATE_16M = 1 << 16` (`15` CPU cycles/word, `16.000 MS/s`), `RATE_40M = 1 << 15` (`6` CPU cycles/word, native `40.000 MS/s` via `capture_raw_40m*` / `stream_gapless_40m_ccount`), both cleared = `80.000 MS/s` (`3` CPU cycles/word), `CIRCULAR = (1 << 17) | (1 << 14)`.
  - `SOURCE = 0x6003_3D90` is set to `RECEIVED = 0x000C_2040` to route ADC I/Q samples into the dump engine.
- **Hardware Write Pointer (`WRITE_INDEX = 0x6003_3D60`) & Whole-Lap Overrun Detection:**
  - In circular mode, the hardware increments `WRITE_INDEX` modulo `16,384` words continuously without stopping (`1,024 µs` / lap at `16 MS/s`, `409.6 µs` / lap at `40 MS/s`, `204.8 µs` / lap at `80 MS/s`).
  - Core 0 polls `WRITE_INDEX` from IRAM (`#[esp_hal::ram]`, avoiding SPI flash cache miss jitter) until `delta >= chunk_words`, atomically flips `MEMORY_USE` between `BANK0` and `BANK1`, samples the post-flip index (`cur2`) to prevent bank-flip index slip, and checks **elapsed `CCOUNT` against the ring lap budget** so any callback stall `>= 1` full lap is flagged as a true overrun instead of aliasing modulo `16,384`.
  - For two-way radar ranging, `poll_and_flip_ring_ccount_iram` locks the Xtensa `240 MHz` `CCOUNT` cycle counter directly onto the `WRITE_INDEX` edge (`4.167 ns` resolution), and `pie_trigger_at_ccount` in `firmware/src/hal/pie_kernels.S` uses a computed-jump 64-instruction `nop.n` sled for the final `1..=60` cycles so RX/TX triggers land on the exact single `240 MHz` CPU cycle without spin-loop quantization jitter.
- **TX Control (`TX_CONTROL = 0x6003_3D64`):**
  - Default DAC playback runs at `40 MS/s` (`6` CPU cycles/sample); setting `TX_RATE_80M = 1 << 15` doubles the DAC rate to `80 MS/s` (`3` CPU cycles/sample).
  - Holding `TRIGGER` high streams continuously in circular mode, allowing multi-bank TX waveforms longer than `16,384` words (`15,360` words = `384 µs`/bank at `40 MS/s`) with IRAM `CCOUNT`-paced bank flips (`start_circular_tx` / `flip_tx_bank_at_ccount` in `tx_dma.rs`).
- **Non-Inverted RX Gain (`GAIN = 0x6001_C02C`) & PBUS Latching (`rf_ctrl.rs`):**
  - Bits `[31:24]` hold the manual RX front-end gain index (`0 = min gain .. RX_GAIN_INDEX_MAX = 82`, `~1 dB/step`), where `RX_GAIN_INDEX_MAX = 82` is a named constant matching the observed `GAIN[14:8] = 0x52` silicon ceiling (and matching classic ESP32's non-inverted polarity). `set_rx_gain_pct(0..=100)` scales linearly onto `0..=RX_GAIN_INDEX_MAX` and preserves `SocRadio::held_gain` across PLL retunes and TX-to-RX turnarounds.
  - Silicon testing shows PBUS crosses the RX clock domain: after writing `GAIN`, `rf_ctrl.rs` waits `PBUS_LATCH_SETTLE_US` (**`2 µs`**, `0/50` readback misses vs `49/50` immediate). Active RF/BB PBUS gain words can be inspected via `RfDiag` (`0x6000_6118[17:9]` RF word, `0x6000_611C[26:18]` BB word).

### 2.4 Wideband Analog Baseband Filters (`I2C_BB_FILTER = 0x67`) & I/Q Calibration
By default, Wi-Fi configures the analog RX and TX RC low-pass filters for a ~20 MHz channel, which severely attenuates signals more than ±10 MHz from the LO even when sampling at `40` or `80 MS/s`.

- **Wideband RX & Arbitrary RC Filter Codes (`set_rx_wideband_40m`, `set_rx_filter_codes`, `restore_rx_filter_codes`):** Sets the `40 MHz` path bits in `FE_WIDTH_REG` (`0x6000_6100`, `0x0012_0000`) and `BB_ENABLE_REG` (`0x6002_600C`, `0x4`), pulses the baseband enable bit, and writes `filter_code` (`0..=63`: `0` = widest `±35 MHz` passband down to `63` = `-37.4 dB` at `+15 MHz`) to `I2C_BB_FILTER` (`0x67`) registers `6` (I) and `7` (Q) (versus `4`/`5` for `20 MHz` mode), with boot defaults saved for clean restore.
- **Wideband TX (`set_tx_wideband`):** Writing `0` to `I2C_BB_FILTER` (`0x67`) registers `12` (I) and `13` (Q) opens the TX analog filter to roughly `±35 MHz` (`±3 dB`), preventing passband roll-off on wideband OFDM, FDM, and `40`/`80 MS/s` waveforms.
- **RX I/Q Correction (`0x6000_607C[28:16]`):** `set_rx_iq_correction(amp, phase)` sets `bit 27 = 1` and clears `bit 28 = 0` so manual coefficients take effect (when `bit 28 = 1`, hardware auto-cal overrides manual writes; verified live across `42 dB -> 22 dB` IRR swing). `restore_rx_iq_correction()` restores the boot calibration word bit-for-bit.
- **On-Die PA TX I/Q Self-Calibration (`calibrate_tx_iq`, `~23 ms`):** Runs the ROM PA envelope-detector self-cal on the active frequency and applies only `TX_IQ_MASK` (`0x1FFF`) to `0x6000_607C` so RX I/Q bits `[31:13]` are never clobbered.

### 2.5 Direct `regi2c` RF PLL Tuning & the `5/6` LO Divider

![RF synthesizer tuning coverage and verified 2.4 GHz protocol bands](plots/rf_tuning_map.png)

Stock `set_rf_freq_offset` is fast (`~603–618 us`/hop) for standard ISM hopping (`tune_rom_khz` / `fast_tune_khz`, now supporting fractional kHz, automatic `5/6` LO divider switching across `< 2,210 MHz` ↔ `2.4 GHz`, and wideband filter/gain preservation), while sub-kHz direct control uses internal analog-bus (`regi2c`) writes (`rf_pll.rs`):

- **`I2C_SDM` (`0x63`):** 24-bit fractional-N divider word written across registers `3`, `4`, `5` (latched via register `0`: `0x07` -> `0x17`). Gives `457.76 Hz` step in normal mode and `381.47 Hz` step in `5/6` mode.
- **`I2C_RFPLL` (`0x62`):** Triggers VCO self-calibration (`reg 0`, waiting for done bit `reg 7 bit 1`), then scans the 9-bit VCO capacitor bank (`reg 1` + `reg 2 bit 4`) around the auto-cal value while monitoring the lock indicator (`reg 12 & 0x0C == 0`), pinning the manual capacitor to the center of the widest locked run.
- **`I2C_CKGEN` (`0x65`), register `0` bit `4` (`0x10`):** Enables the **`5/6` LO divider**, shifting the tuning range down from `2,210–2,790 MHz` into `1,841.67–2,325 MHz` (covering the `1,880–1,900 MHz` EU DECT band). Always calibrate the VCO with `CKGEN` in normal mode first, then enable `5/6` mode afterward.
- **Cached-register PLL hopping (`tune_hz_cached`):** On the first tune to a frequency, `tune_hz_cached` calibrates and centers `mid_cap` via `tune_hz_direct` and stores `(lo_hz, sdm_word, mid_cap, 5/6 mode)` in a 16-slot stack-resident `PllHopCache` (zero `.bss` cost). Subsequent hops to cached channels delta-write only the changed `I2C_CKGEN` / `I2C_RFPLL` / `I2C_SDM` bytes and wait `settle_us` (avoiding the `~603 us` ROM re-calibration path). Call `clear_pll_cache()` if chip temperature drifts significantly over long runs.
- **Fine CFO trimming (`retune_sdm_fine_hz`):** Once the VCO capacitor is locked, updating `I2C_SDM` alone trims frequency by `±2 MHz` in `< 25 us` without re-scanning the capacitor bank.

### 2.6 `~1 us` RX↔TX Front-End Turnaround (`hold_transmitter`)
Full PBUS `xpd_rx` / `xpd_tx` cycling takes milliseconds and induces large RX DC-offset settling transients. Instead, `hold_transmitter` switches the front-end mux in `~1 us` while keeping the PLL locked:
- `FRONT = 0x6000_6000` (`ON = 1 << 1`, `CHOICE = 0xFF << 10`, `FIRST = 18`).
- `MODE = 0x6000_6110` (`BOTH_OFF = 0xF00`).
- Calls the ROM/PHY takeover helper `g_phyFuns[188 / 4]()` after toggling `FRONT` bit `1` and copying `(FRONT >> 18) & 0xFF` into `FRONT[17:10]`, and clears the tone-generator DAC mux bit (`0x6000_6040[18]`) on `on = true` so CW tone-gen output cannot bleed into DAC SRAM playback.
- On return to RX (`on = false`), clears `MODE & BOTH_OFF` and restores `GAIN (0x6001_C02C)`.

### 2.7 ESP32-S3 PIE 128-Bit SIMD & Hardware AES-128
- The Xtensa LX7 core on ESP32-S3 includes **PIE** (Processor Instruction Extensions): eight 128-bit vector registers (`q0..q7`) that execute 8×`i16` or 16×`i8` MAC/butterfly/ACS operations per cycle.
- All PIE kernels live in `firmware/src/hal/pie_kernels.S` (assembled into IRAM `.rwtext` via `firmware/build.rs`), using zero-overhead `loopnez` hardware loops and strict 16-byte-aligned buffers (`#[repr(align(16))]`).
- `firmware/src/hal/pie/aes.rs` drives the ESP32-S3 hardware AES-128 peripheral directly behind `DspAccel::aes128_encrypt_block` (`HAS_HW_AES = true`), eliminating software AES lookup tables from release firmware.

---

## 3. Classic ESP32 (`ESP32-D0WD`, RX-Only) Hardware Map

Implementation lives in `firmware/src/hal/esp32.rs`.

- **Single 64 KiB MAC dump aperture:** `DUMP_BASE = 0x3FFE_8000..0x3FFF_7FFF` (`16,384` words; max safe snapshot `16,380` words; `16,320` words = `1.020 ms` at `16 MS/s`). Static `.bss` must finish below `0x3FFE_8000`.
- **Baseband registers (shifted `+0x34` vs ESP32-S3):**
  - `DUMP_CTRL = 0x6003_3D90` (`RUN = 1 << 31`, `TRIGGER = 1 << 19`, `DONE = 1 << 18`, `RATE_16M = 1 << 16`).
  - `DUMP_BYTES = 0x6003_3DC4`.
  - `RX_GAIN_REG = 0x3FF5_C02C` (non-inverted `0..72`; higher value = more gain, with `68–70` near peak sensitivity and `72` clipping).
  - `ADC_CTRL_REG = 0x3FF4_60A0` (`0x300` forces RX ADC on).
- **`DPORT_IRAM_DRAM_AHB_SEL` (`0x3FF0_00A8`) wait-state trap:**
  - Setting bits `6:5 = 0b11` routes the 64 KiB aperture to the MAC dump engine for capture. Leaving those bits set while the CPU reads the buffer causes heavy AHB bus wait states. `trigger_dump_16m_iram()` restores `DPORT_IRAM_DRAM_AHB_SEL` immediately after `DONE` asserts so CPU reads run at full DRAM speed.
- **Alternate LO band (`RX_LO` `block 0x65`, `host 4`, `reg 0`, `bit 4`):**
  - Enables tuning across `1,842–2,520 MHz`, verified live on EU DECT (`1,880–1,900 MHz`) and 2.4 GHz ISM (`2,400–2,480 MHz`).
- **Why Classic ESP32 TX is not implemented:**
  - While `DAC_TRIG` (`0x6003_3D98`) and `libphy` debug helpers exist on classic ESP32, reliable over-the-air TX playback from SRAM has not been verified with a second receiver in this repository. Rather than shipping an unverified TX path, `firmware/src/hal/esp32.rs` sets `RadioCaps::has_tx = false` and remains strictly RX-only.

---

## 4. Protocol Framing Reference Notes

### Nordic Enhanced ShockBurst (nRF24L01+ / BK2425, `crates/sdr-esb`)
- **PHY:** `1.000 Mbps` 2-GFSK (`±160–325 kHz` deviation), unwhitened.
- **Standard ESB packet layout:** 8-bit alternating preamble (`0xAA` or `0x55`, matching the MSB of the first address byte) + 3–5 byte target address (e.g., default example `E7:E7:E7:E7:E7`) + 9-bit Packet Control Field (`6b length`, `2b PID`, `1b NO_ACK`) + `0..32` byte payload + 16-bit CRC-16-CCITT (`poly = 0x1021`, `init = 0xFFFF`, MSB-first over address + PCF + payload).
- `sdr-esb` also includes a generic 8-byte air-mouse/HID payload decoder (`Mx3HidReport`) for USB HID keyboard, consumer control, and gyro delta fields.

### ETSI EN 300 175-2/-3 EU DECT (`crates/sdr-dect`, RX-Only)
- **Band & Channels:** EU DECT uses 10 carriers spaced `1.728 MHz` apart from `c0 = 1,897.344 MHz` down to `c9 = 1,881.792 MHz` (`f_c = 1,897.344 - c * 1.728 MHz`).
- **PHY:** `1.152 Mbps` GFSK (`BT = 0.5`, nominal deviation `±288 kHz`).
- **Decimation note:** Decimating `16 MS/s` RX captures by `4x` to `4 MS/s` (a tight low-pass boxcar filter before FM phase differentiation) suppresses out-of-band noise by ~6 dB compared to `8 MS/s`, significantly improving A-field CRC-16 decode rate on weak indoor signals.

---

## 5. Upstream Research Citations

The register maps and bring-up sequences documented above build directly on public community reverse-engineering from:
- `HeroesLament/newmodem` (MIT / Apache-2.0)
- `ESPARGOS/esp-sdr` (GPL-3.0)
- `h0m3us3r/eSpDR` (0BSD)
- `jochenhammes/esp32-sdr-trx` (0BSD)
- `jonathanmuller/NoModem` (AGPL-3.0 — register documentation referenced; zero AGPL source code reused)
- `ESP-DECT/esp-dect` (DECT classic ESP32 RX findings)
- `Keven-Crick/esp32-space-observatory` (GPL-3.0 — inspiration for exact-cycle `nop.n` sled trigger alignment and cached-register PLL hopping)
