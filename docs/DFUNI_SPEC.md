# DFUni — Universal Modern Delta-Sigma DAC Controller Specification

**Platform:** Raspberry Pi Pico 2 (RP2350, `381 MHz` @ `1.25 V`, Flash `÷5 = 76.2 MHz`, `307.2 MHz @ 1.20 V` fallback).  
**Companion Projects:** `DSPMax` (original reference, untouched) and **`DFMax`** (heritage Multibit & R-2R digital filter).  
**Purpose:** Dedicated controller and serial audio bridge for **modern high-performance Delta-Sigma DACs (`|THD+N| >= 100 dB`)** requiring isolated **I²C / SPI** register maps, internal filter banks, DPLL/THD compensation, and Dual-Mono control.

## Hardware Isolation (No Sharing with OLED!)
- **Display:** `I2C0` (`GPIO 8` SDA, `GPIO 9` SCL) — SSD1309 `0x3C`
- **DAC Control I²C:** `I2C1` (`GPIO 10` SDA, `GPIO 11` SCL) — `400 kHz`
- **DAC Control SPI:** `SPI1` (`GPIO 26` SCK, `GPIO 27` MOSI, `GPIO 22` `CS_L`, `GPIO 7` `CS_R` for Dual-Mono)
- **Serial Audio Out:** `GPIO 6` (`DATA`), `GPIO 14` (`BCK`), `GPIO 15` (`LRCK`), `GPIO 13` (`MCLK`)

## Catalog (`src/dfuni_dac_catalog.h`, 56 Targets, 8 Vendor Groups)
- **Cirrus / Crystal (11):** `CS4329`, `CS4390`, `CS4391A`, `CS4392`, `CS4396`, `CS4397`, `CS4398`, `CS4399`, `CS43122`, `CS43131`, `CS43198`
- **AKM (14):** `AK4393`, `AK4394`, `AK4395`, `AK4396`, `AK4397`, `AK4399`, `AK4414`, `AK4452`, `AK4458`, `AK4490EQ`, `AK4493S`, `AK4495S`, `AK4497EQ`, `AK4499EQ`
- **ESS Sabre (9):** `ES9018S`, `ES9018K2M`, `ES9026PRO`, `ES9028PRO`, `ES9038PRO`, `ES9038Q2M`, `ES9039PRO`, `ES9039Q2M`, `ES9068AS`
- **TI / Burr-Brown (8):** `PCM1730`, `PCM1738`, `PCM1791A`, `PCM1792A`, `PCM1794A`, `PCM1795`, `PCM1796`, `PCM1798`
- **Analog Devices (5):** `AD1852`, `AD1853`, `AD1854`, `AD1855`, `AD1955`
- **Wolfson (4):** `WM8716`, `WM8740`, `WM8741`, `WM8742`
- **ROHM (2):** `BD34301EKV`, `BD34352EKV`
- **NPC (3):** `SM5861AP`, `SM5864AP`, `SM5865CM`

## Roadmap (Next Development Phases)
1. Per-chip SPI/I²C register driver modules (`src/drivers/drv_*.c`) with verified power-up & reset sequences.
2. Live I²S / S/PDIF / DSD audio bridge PIOs & DMA path (reusing `DFMax`'s `rt02` & `rx_ring` architecture).
3. Full Source/Target OLED submenu for internal filter banks, DPLL bandwidth, THD compensation, hardware volume, and dual-mono balancing.
