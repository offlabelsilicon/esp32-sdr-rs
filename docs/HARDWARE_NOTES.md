# Hardware & Silicon Reference

Register-level reference for the bare-metal radio, analog filter, PLL, DMA, and SIMD drivers in `firmware/src/hal/` across **ESP32-S3** and **classic ESP32** (`esp-hal` + `esp-phy`, no ESP-IDF/FreeRTOS).

---

## 1. Baseband I/Q Overview

- **Complex I/Q baseband:** The RF mixer downconverts the carrier around the local oscillator (**LO**) into orthogonal **I** (in-phase) and **Q** (quadrature) streams. Phase slope gives frequency offset (`f_sig - f_LO`); magnitude gives envelope amplitude.
- **Packed 32-bit DMA words:** Hardware IQ DMA writes/reads packed signed 12-bit/16-bit `(I, Q)` words directly in internal SRAM at `16`, `40`, or `80 MS/s`.
- **PLL / SDM:** A fractional-N Sigma-Delta Modulator multiplies the `40 MHz` crystal to synthesize the LO with sub-kHz resolution.

---

## 2. ESP32-S3 Radio Engine (`firmware/src/hal/esp32s3/`)

### 2.1 Power, Clocks & PHY Bring-Up (`regs::power_on()`)

| Register | Address | Operation |
| :--- | :--- | :--- |
| `SYSTIMER_CONF` | `0x6002_3000` | Set bits `31:30` to enable crystal-locked `16 MHz` Unit 0 |
| `POWER` | `0x6000_8090` | Clear `FORCE_OFF` (`1 << 17`), wait `10 us` |
| `CLOCKS` | `0x6002_6014` | Set `RADIO_CLOCKS = 0x0078_078F \| (1 << 6)` |
| `RESETS` | `0x6002_6018` | Pulse `RADIO_RESETS = 0b10_1010_0001_1111` high then low |
| `ISOLATION` | `0x6000_8094` | Clear `FORCE_ISOLATION` (`1 << 28`) |

After power-on: `esp_phy::enable_phy()` → `phy_wifi_enable_set(1)` → `set_chanfreq(2412, 0)` → `set_rf_freq_offset(0, mhz, khz)` → `stop_tx_tone(1)` → ROM RX path (`rom_pbus_workmode` `0x4000_5E2C`, `rom_pbus_xpd_tx_off` `0x4000_5E50`, `rom_pbus_xpd_rx_on(1)` `0x4000_5E44`, `rom_set_rxclk_en(1)` `0x4000_5F10`).

### 2.2 IQ DMA SRAM Banks & Stack Safety

![ESP32-S3 DRAM and IQ DMA bank layout](plots/sram_dma_map.png)

| Bank | SRAM Range | Words (32-bit) | `MEMORY_USE` (`0x600C_101C`) |
| :--- | :--- | ---: | :--- |
| **Bank 0** | `0x3FCB_0000..0x3FCB_FFFF` | `16,384` | `bit 0` (`1 << 0`) |
| **Bank 1** | `0x3FCC_0000..0x3FCC_FFFF` | `16,384` | `bit 1` (`1 << 1`) |

- **`.bss` invariant:** Static `.bss` must end below `0x3FCB_0000` (`boot.rs` checks `_bss_end` at boot and halts on overlap).
- **Stack invariant:** `esp-hal` places CPU0's stack at the top of DRAM growing downward into `0x3FCD_0000+`. Restricting DMA to Banks 0–1 avoids stack collisions while still providing double-buffered ping-pong streaming.

### 2.3 Circular RX (`16` / `40` / `80 MS/s`) & TX (`40` / `80 MS/s`)

| Register | Address | Key Bits / Behavior |
| :--- | :--- | :--- |
| `CONTROL` | `0x6003_3D5C` | `RUN` (`1<<31`), `TRIGGER` (`1<<19`), `DONE` (`1<<18`), `CIRCULAR` (`1<<17 \| 1<<14`), `RATE_16M` (`1<<16`, `15` cyc/w), `RATE_40M` (`1<<15`, `6` cyc/w), both `0` = `80 MS/s` (`3` cyc/w) |
| `WRITE_INDEX` | `0x6003_3D60` | Hardware ring write pointer modulo `16,384` words (`1,024 / 409.6 / 204.8 us` per lap at `16 / 40 / 80 MS/s`) |
| `SOURCE` | `0x6003_3D90` | `RECEIVED = 0x000C_2040` routes ADC I/Q into the dump engine |
| `TX_CONTROL` | `0x6003_3D64` | Default `40 MS/s` (`6` cyc/w); `TX_RATE_80M = 1 << 15` (`3` cyc/w). Holding `TRIGGER` streams multi-bank circular TX (`15,360` w = `384 us`/bank @ `40 MS/s`, IRAM `CCOUNT`-paced via `tx_dma.rs`) |

- **IRAM polling & exact whole-lap overruns (`regs.rs`, `rx_dma.rs`):** Core 0 polls `WRITE_INDEX` from IRAM (`#[esp_hal::ram]`), flips `MEMORY_USE`, re-samples `cur2` after the flip to prevent index slip, and compares elapsed `CCOUNT` against the ring lap budget so stalls `>= 1` full lap are never masked by `& 0x3FFF`.
- **Single-cycle radar alignment:** `poll_and_flip_ring_ccount_iram` latches `240 MHz` `CCOUNT` on the `WRITE_INDEX` edge; `pie_trigger_at_ccount` (`pie_kernels.S`) uses a computed-jump 64-instruction `nop.n` sled for exact `4.167 ns` trigger placement.

### 2.4 RX Gain, Analog Filters & I/Q Calibration (`rf_ctrl.rs`)

| Subsystem | Register / Bus | Details |
| :--- | :--- | :--- |
| **Manual RX gain** | `0x6001_C02C[31:24]` | Non-inverted `0` (min) .. `RX_GAIN_INDEX_MAX = 82` (max, `~1 dB/step`, matching observed `GAIN[14:8] = 0x52`). `set_rx_gain_pct` scales `0..=100%` linearly and persists across retunes/TX. Wait `PBUS_LATCH_SETTLE_US = 2 us` for RX clock-domain latch (`0/50` misses vs `49/50` immediate). |
| **PBUS gain readback** | `0x6000_6118[17:9]` (RF), `0x6000_611C[26:18]` (BB) | Exposed via `RfDiag` for live gain verification. |
| **Analog RX/TX filters** | `I2C_BB_FILTER` (`0x67`), `FE_WIDTH_REG` (`0x6000_6100`), `BB_ENABLE_REG` (`0x6002_600C`) | `set_rx_wideband_40m` / `set_rx_filter_codes(0..=63)` sets `FE_WIDTH_REG \|= 0x0012_0000` and `BB_ENABLE_REG \|= 0x4`, pulses the baseband enable bit, and writes regs `6/7` (`40 MHz` path; `4/5` for `20 MHz`): `0` = widest `±35 MHz`, `63` = `-37.4 dB` @ `+15 MHz`. `set_tx_wideband` writes `0` to regs `12/13`. Boot codes saved for `restore_rx_filter_codes()`. |
| **Manual RX I/Q** | `0x6000_607C[28:16]` | `set_rx_iq_correction(a, p)` sets `bit 27 = 1` and clears `bit 28 = 0` (hardware auto-cal overrides manual writes when `bit 28 = 1`). `restore_rx_iq_correction()` restores boot word verbatim. |
| **PA TX I/Q self-cal** | `0x6000_607C[12:0]` | `calibrate_tx_iq()` runs the ROM PA envelope self-cal (`~23 ms`) and masks only `TX_IQ_MASK` (`0x1FFF`) so RX I/Q bits `[31:13]` are never disturbed. |

### 2.5 RF PLL Tuning & `5/6` LO Divider (`rf_pll.rs`)

![RF synthesizer tuning coverage and verified 2.4 GHz protocol bands](plots/rf_tuning_map.png)

- **ROM fast tuning (`tune_rom_khz` / `fast_tune_khz`):** `~603–618 us`/hop with fractional-kHz support, automatic `5/6` LO divider switching (`< 2,210 MHz` ↔ `2.4 GHz`), and wideband filter/gain preservation.
- **Direct `regi2c` tuning (`tune_hz_direct`):**
  - `I2C_SDM` (`0x63` regs `3..5`, latched via reg `0`: `0x07 -> 0x17`): 24-bit fractional-N word (`457.76 Hz` direct / `381.47 Hz` in `5/6` mode).
  - `I2C_RFPLL` (`0x62`): triggers VCO auto-cal (`reg 0`, wait `reg 7 bit 1`), then centers the 9-bit VCO cap (`reg 1` + `reg 2 bit 4`) across the widest locked run (`reg 12 & 0x0C == 0`).
  - `I2C_CKGEN` (`0x65` reg `0` bit `4`): enables the **`5/6` LO divider**, extending `2,210–2,790 MHz` down to `1,841.67–2,325 MHz` (EU DECT). Always calibrate VCO before enabling `5/6`.
- **Cached hopping & fine trim:** `tune_hz_cached` stores up to 16 calibrated `(lo_hz, sdm_word, mid_cap, 5/6)` entries in a stack-resident `PllHopCache` (delta-writes only changed bytes; call `clear_pll_cache()` if chip temperature drifts significantly over long runs). `retune_sdm_fine_hz` trims `±2 MHz` in `< 25 us` without VCO re-scan.

### 2.6 `~1 us` RX↔TX Switching (`hold_transmitter`) & PIE/AES
- **Fast front-end mux (`rf_pll.rs`):** Toggles `FRONT` (`0x6000_6000`, `ON = 1 << 1`, copying `FRONT[25:18]` to `FRONT[17:10]`), calls `g_phyFuns[188 / 4]()`, and clears the tone-gen DAC mux bit (`0x6000_6040[18]`) on TX to prevent CW bleed. Returning to RX clears `MODE` (`0x6000_6110 & 0xF00`) and restores `GAIN`.
- **PIE SIMD & HW AES (`firmware/src/hal/pie/`):** `pie_kernels.S` (IRAM `.rwtext`) uses 128-bit `q0..q7` vectors + `loopnez` on 16-byte-aligned buffers (`3.6x–9.4x` speedup). `pie/aes.rs` implements `DspAccel::aes128_encrypt_block` (`HAS_HW_AES = true`), eliminating software AES tables from release ELFs.

---

## 3. Classic ESP32 (`ESP32-D0WD`, RX-Only, `firmware/src/hal/esp32.rs`)

| Resource | Address / Range | Notes |
| :--- | :--- | :--- |
| **MAC dump aperture** | `0x3FFE_8000..0x3FFF_7FFF` | Single 64 KiB buffer (`16,384` w total, max safe snapshot `16,380` w; `16,320` w = `1.020 ms` @ `16 MS/s`); `_bss_end < 0x3FFE_8000` |
| **Baseband dump** | `DUMP_CTRL 0x6003_3D90`, `DUMP_BYTES 0x6003_3DC4` | Shifted `+0x34` vs ESP32-S3 (`RUN 1<<31`, `TRIG 1<<19`, `DONE 1<<18`, `RATE_16M 1<<16`) |
| **RX gain & ADC** | `RX_GAIN 0x3FF5_C02C`, `ADC_CTRL 0x3FF4_60A0` | Non-inverted `0..72` (`68–70` peak sensitivity, `72` clips); `0x300` forces RX ADC on |
| **AHB wait-state trap** | `DPORT_IRAM_DRAM_AHB_SEL 0x3FF0_00A8` | Bits `6:5 = 0b11` route SRAM to dump engine; `trigger_dump_16m_iram()` restores immediately on `DONE` to avoid CPU wait states |
| **Alternate LO band** | `RX_LO` `block 0x65`, `host 4`, `reg 0`, `bit 4` | Covers `1,842–2,520 MHz` (verified on EU DECT & 2.4 GHz ISM) |

*Why RX-only:* Although `DAC_TRIG` (`0x6003_3D98`) and `libphy` debug helpers exist on classic ESP32, SRAM DAC TX has not been verified over-the-air with a second receiver in this repository, so `RadioCaps::has_tx = false`.

---

## 4. Protocol Framing Notes

- **Nordic ESB (`crates/sdr-esb`):** `1 Mbps` unwhitened 2-GFSK (`±160–325 kHz`). Layout: 8-bit preamble (`0xAA`/`0x55`) + 3–5 B address + 9-bit PCF (`6b len`, `2b PID`, `1b NO_ACK`) + `0..32 B` payload + CRC-16-CCITT (`0x1021`, `init 0xFFFF`). Includes 8-byte `Mx3HidReport` decoder.
- **ETSI EU DECT (`crates/sdr-dect`, RX-only):** 10 carriers `1,897.344 - c * 1.728 MHz` (`c = 0..9`), `1.152 Mbps` GFSK (`BT = 0.5`, `±288 kHz`). `4x` boxcar decimation (`16 -> 4 MS/s`) before FM differentiation gains `~6 dB` SNR over `8 MS/s` on weak indoor signals.

---

## 5. Upstream Research Citations

- `HeroesLament/newmodem` (MIT / Apache-2.0)
- `ESPARGOS/esp-sdr` (GPL-3.0)
- `h0m3us3r/eSpDR` (0BSD)
- `jochenhammes/esp32-sdr-trx` (0BSD)
- `jonathanmuller/NoModem` (AGPL-3.0 — public register documentation referenced; zero AGPL source code reused)
- `ESP-DECT/esp-dect` (classic ESP32 DECT RX findings)
- `Keven-Crick/esp32-space-observatory` (GPL-3.0 — inspiration for `nop.n` sled alignment and cached-register PLL hopping)
