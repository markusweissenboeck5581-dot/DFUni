# DFUni Hardware Pinout (Raspberry Pi Pico 2 / RP2350)

All signals are **3.3 V logic only**.

| Pico 2 Pin | GPIO | Function | Details |
| :--- | :--- | :--- | :--- |
| P01 / P06 | `GP0 / GP4` | `TCXO_OE` | Optional Dual-TCXO Enable (22.5792 / 24.5760 MHz) |
| P02 / P04 / P05 | `GP1 / GP2 / GP3` | `I2S_IN` | `DATA`, `BCK`, `LRCLK` (Slave input) |
| P07 | `GP5` | `SPDIF_IN` | Reserved optical S/PDIF input |
| P09 | `GP6` | `DAC_DATA` | Serial Audio Out (`I2S / LJ / RJ / DSD`) |
| P10 | `GP7` | `SPI1_CS_R` | Dual-Mono Right DAC Chip Select (active LOW) |
| P11 / P12 | `GP8 / GP9` | `I2C0` | SSD1309 OLED (`0x3C`, isolated from DACs) |
| **P14 / P15** | **`GP10 / GP11`** | **`I2C1`** | **Isolated DAC Control I²C (`400 kHz`)** |
| P16 | `GP12` | `MUTE_RELAY` | Hardware Mute Relay (active HIGH) |
| P17 | `GP13` | `MCLK_OUT` | Master Clock Output |
| P19 / P20 | `GP14 / GP15` | `DAC_BCK / LRCK` | Serial Audio Clocks |
| P21 / P22 | `GP16 / GP17` | `UART0` | Console TX / RX (`115200 8N1`) |
| P24 / P25 / P27 | `GP18 / GP19 / GP21` | `ENC` | Rotary Encoder A / B / Button |
| P26 | `GP20` | `GPIN0` | Optional external TCXO clock input |
| **P29** | **`GP22`** | **`SPI1_CS_L`** | **Stereo / Left DAC Chip Select (active LOW)** |
| **P31 / P32** | **`GP26 / GP27`** | **`SPI1 SCK / TX`** | **Dedicated DAC Control SPI (`1–10 MHz`)** |
| P34 | `GP28` | `ADC2` | 10k linear volume potentiometer |
