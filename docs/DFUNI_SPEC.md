# DFUni — Universal Modern Delta-Sigma DAC Controller Specification

**Platform:** Raspberry Pi Pico 2 (RP2350, `381 MHz` @ `1.25 V`, Flash `÷5 = 76.2 MHz`, `307.2 MHz @ 1.20 V` fallback).  
**Companion Projects:** `DSPMax` (original reference, untouched) and **`DFMax`** (heritage Multibit & R-2R digital filter).  
**Purpose:** Dedicated controller and serial audio bridge for **modern high-performance Delta-Sigma DACs (`|THD+N| >= 100 dB`)** requiring isolated **I²C / SPI** register maps, internal filter banks, DPLL/THD compensation, and Dual-Mono control.

## Hardware Isolation (No Sharing with OLED!)
- **Display:** `I2C0` (`GPIO 8` SDA, `GPIO 9` SCL) — SSD1309 `0x3C`
- **DAC Control I²C:** `I2C1` (`GPIO 10` SDA, `GPIO 11` SCL) — `400 kHz`
- **DAC Control SPI:** `SPI1` (`GPIO 26` SCK, `GPIO 27` MOSI, `GPIO 22` `CS_L`, `GPIO 7` `CS_R` for Dual-Mono)
- **Serial Audio Out:** `GPIO 6` (`DATA`), `GPIO 14` (`BCK`), `GPIO 15` (`LRCK`), `GPIO 13` (`MCLK`)

## Catalog (`src/dfuni_dac_catalog.h`, 55 Serial-Controlled I2C/SPI Targets, 7 Vendor Groups)
- **Cirrus / Crystal (9):** `CS4391A`, `CS4392`, `CS4396`, `CS4397`, `CS4398`, `CS4399`, `CS43122`, `CS43131`, `CS43198`
- **AKM (14):** `AK4393`, `AK4394`, `AK4395`, `AK4396`, `AK4397`, `AK4399`, `AK4414`, `AK4452`, `AK4458`, `AK4490EQ`, `AK4493S`, `AK4495S`, `AK4497EQ`, `AK4499EQ`
- **ESS Sabre (9):** `ES9018S`, `ES9018K2M`, `ES9026PRO`, `ES9028PRO`, `ES9038PRO`, `ES9038Q2M`, `ES9039PRO`, `ES9039Q2M`, `ES9068AS`
- **TI / Burr-Brown (14):** `PCM1730`, `PCM1738`, `PCM1791`, `PCM1791A`, `PCM1792`, `PCM1792A`, `PCM1795`, `PCM1796`, `PCM5121`, `PCM5122`, `PCM5141`, `PCM5142`, `PCM5242`, `PCM5252`
- **Analog Devices (3):** `AD1852`, `AD1855`, `AD1955`
- **Wolfson (4):** `WM8716`, `WM8740`, `WM8741`, `WM8742`
- **ROHM (2):** `BD34301EKV`, `BD34352EKV`

## Phase 1 Status (Completed)
- Portable bus HAL (`src/dfuni_bus.h`) + RP2350 `I2C1`/`SPI1` vtable (`src/dfuni_ctrl_bus.{h,c}` with `spi_mode` and repeated-start readback).
- Unified dispatcher (`src/dfuni_dac_driver.{h,c}`) with strict `dfuni_enforce_spec()` sanitization, monotonic integer volume curves (`0.5 dB` atten, AKM/TI `0..0xFF`, 14-bit linear), and Dual-Mono `addr_L/addr_R` + `CS_L/CS_R` handling.
- All 7 serial-controlled vendor family drivers implemented under `src/drivers/`:
  - `drv_cirrus.c` (`CS4391A..4398/43122` 8-bit, `CS4399/43131/43198` 16-bit paged)
  - `drv_akm.c` (`AK439x` SPI, `AK44xx` Velvet Sound I2C/SPI with `RSTN` sequencing, `SSLOW`, `SYNCE`, Sound Color)
  - `drv_ess.c` (`ES9018/9026/9028/9038/9068` I2C, `ES9039` I2C + 3-byte SPI, OSF bypass, DPLL BW, THD C2/C3)
  - `drv_ti_bb.c` (`PCM1730/1738` SPI, `PCM1791/1791A/1792/1792A/1795/1796` I2C-preferred with automatic SPI-like 16-bit fallback & non-volume regs via `_NHV`, `PCM5121/5122/5141/5142/5242/5252` Page 0 SLAS763/SLASE12 with Standby-sequenced ROM filter selection, Dual-Mono routing, Auto-Mute, Power-Down, HW/DSP volume, Soft Reset & I2C→SPI fallback)
  - `drv_analog_dev.c` (`AD1852/1855` 16-bit SPI, `AD1955` datasheet-verified 16-bit SPI Tables I/II: all non-volume controls `Power-Down`/`Mute`/`DataFmt`/`OutputFmt`/`Fs`/`DeEmp`/`SerialFmt`/`Width`/`MCLK`/`ZeroFlg`/`SACD`; volume regs `10`/`11` excluded via `_NHV`)
  - `drv_wolfson.c` (`WM8716/8740/8741/8742` 7-bit addr + 9-bit data framing, 5 FIR presets, `MODE8X`)
  - `drv_rohm.c` (`BD34301EKV/BD34352EKV` I2C/SPI with reset delay & FIR tuning)

## Roadmap (Next Development Phases)
1. Live I²S / S/PDIF / DSD bit-perfect audio bridge PIOs & DMA path (reusing `DFMax`'s `rt02` & `rx_ring` architecture).
2. Full Source/Target OLED submenu for internal filter banks, DPLL bandwidth, THD compensation, hardware volume, and dual-mono balancing.
3. Persistent Flash configuration storage and optional external DF-Bypass oversampling.
