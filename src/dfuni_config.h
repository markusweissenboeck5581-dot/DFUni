/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_CONFIG_H
#define DFUNI_CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/vreg.h"

/* ============================================================================
 * DFUni - Universal Modern Delta-Sigma DAC Controller (RP2350 / Pico 2)
 *
 * Immutable system clock / power baseline inherited from DSPMax:
 *   - 381 MHz (1524 MHz VCO / 4), VREG 1.25 V, QSPI Flash /5 = 76.2 MHz
 *   - Fallback: 307.2 MHz (1536 MHz VCO / 5), VREG 1.20 V, QSPI Flash /4
 * ============================================================================ */

#ifndef DFUNI_CLOCK_MHZ
#define DFUNI_CLOCK_MHZ 381
#endif
#define DFUNI_SYS_CLOCK_HZ      (DFUNI_CLOCK_MHZ * 1000000u)
#define DFUNI_PLL_VCO_HZ        1524000000u
#define DFUNI_PLL_POSTDIV1      4u
#define DFUNI_PLL_POSTDIV2      1u
#define DFUNI_FLASH_CLKDIV      5u
#define DFUNI_VREG              VREG_VOLTAGE_1_25

#define DFUNI_FB_SYS_CLOCK_HZ   307200000u
#define DFUNI_FB_PLL_VCO_HZ     1536000000u
#define DFUNI_FB_PLL_POSTDIV1   5u
#define DFUNI_FB_PLL_POSTDIV2   1u
#define DFUNI_FB_FLASH_CLKDIV   4u
#define DFUNI_FB_VREG           VREG_VOLTAGE_1_20

/* --- Audio Source Pins (shared Pico 2 layout) --- */
#define DSPMAX_I2S_IN_DATA_PIN      1u
#define DSPMAX_I2S_IN_BCK_PIN       2u
#define DSPMAX_I2S_IN_LRCLK_PIN     3u
#define DSPMAX_SPDIF_IN_PIN         5u

/* --- Serial Audio Output to Delta-Sigma DAC --- */
#define DFUNI_DAC_DATA_PIN          6u  /* I2S / LJ / RJ serial data out */
#define DFUNI_DAC_BCK_PIN           14u /* BCK */
#define DFUNI_DAC_LRCK_PIN          15u /* LRCK / WS */

/* --- Isolated DAC Control Buses (NO sharing with OLED I2C0!) --- */
#define DFUNI_CTRL_I2C_PORT         i2c1
#define DFUNI_CTRL_I2C_SDA_PIN      10u /* Hardware I2C1 SDA (P14) */
#define DFUNI_CTRL_I2C_SCL_PIN      11u /* Hardware I2C1 SCL (P15) */
#define DFUNI_CTRL_I2C_BAUD_HZ      400000u

#define DFUNI_CTRL_SPI_PORT         spi1
#define DFUNI_CTRL_SPI_SCK_PIN      26u /* Hardware SPI1 SCK (P31) */
#define DFUNI_CTRL_SPI_MOSI_PIN     27u /* Hardware SPI1 TX  (P32) */
#define DFUNI_CTRL_SPI_CS_L_PIN     22u /* Chip Select L / Stereo (P29, active LOW) */
#define DFUNI_CTRL_SPI_CS_R_PIN     7u  /* Chip Select R / Dual-Mono (P10, active LOW) */
#define DFUNI_CTRL_SPI_BAUD_HZ      1000000u

/* --- Display (I2C0, strictly isolated from DAC I2C1) --- */
#define DSPMAX_I2C_PORT             i2c0
#define DSPMAX_I2C_SDA_PIN          8u
#define DSPMAX_I2C_SCL_PIN          9u
#define DSPMAX_I2C_BAUD_HZ          400000u
#define DSPMAX_OLED_I2C_ADDR        0x3Cu

/* --- Rotary Encoder & Analog Volume Pot --- */
#define DSPMAX_ENC_A_PIN            18u
#define DSPMAX_ENC_B_PIN            19u
#define DSPMAX_ENC_BTN_PIN          21u
#define DSPMAX_VOL_POT_PIN          28u
#define DSPMAX_VOL_POT_ADC_CH       2u
#define DSPMAX_VOL_STEPS_MAX        100u
#define DSPMAX_VOL_DEFAULT_STEP     80u

/* --- Dual-TCXO & MCLK (reuses tcxo_ctrl.{h,c}) --- */
#define DSPMAX_MCLK_OUT_PIN         13u
#define DSPMAX_EXT_MCLK_GPIN0_PIN   20u
#define DSPMAX_TCXO_44K_OE_PIN      0u
#define DSPMAX_TCXO_48K_OE_PIN      4u
#define DSPMAX_TCXO_44K_HZ          22579200u
#define DSPMAX_TCXO_48K_HZ          24576000u
#define DSPMAX_TCXO_DEADTIME_MS     2u
#define DSPMAX_TCXO_SETTLE_MS       10u

/* --- UART0 Console & Mute Relay --- */
#define DSPMAX_UART_TX_PIN          16u
#define DSPMAX_UART_RX_PIN          17u
#define DSPMAX_MUTE_RELAY_PIN       12u

/* --- Compatibility enums for reused tcxo_ctrl / volume_pot --- */
typedef enum {
    DSPMAX_CLK_FAMILY_44K = 0,
    DSPMAX_CLK_FAMILY_48K = 1
} dspmax_clk_family_t;

typedef enum {
    DSPMAX_POT_FLT_OFF   = 0,
    DSPMAX_POT_FLT_MED   = 1,
    DSPMAX_POT_FLT_STEEP = 2
} dspmax_pot_flt_t;

typedef enum {
    DFUNI_SRC_I2S_SLAVE = 0,
    DFUNI_SRC_SPDIF     = 1,
    DFUNI_SRC_SIGGEN    = 2
} dfuni_source_t;

typedef enum {
    DFUNI_CTRL_I2C = 0,
    DFUNI_CTRL_SPI = 1,
    DFUNI_CTRL_HW  = 2 /* Hardware-strapped mode (no register bus) */
} dfuni_ctrl_bus_t;

typedef enum {
    DFUNI_AUDIO_I2S = 0,
    DFUNI_AUDIO_LJ  = 1,
    DFUNI_AUDIO_RJ  = 2,
    DFUNI_AUDIO_DSD = 3
} dfuni_audio_fmt_t;

typedef enum {
    DFUNI_MODE_STEREO     = 0,
    DFUNI_MODE_DUAL_MONO  = 1,
    DFUNI_MODE_DF_BYPASS  = 2,
    DFUNI_MODE_DIRECT_NOS = 3,
    DFUNI_MODE_HW_FILTER  = 4
} dfuni_chip_mode_t;

typedef struct {
    dfuni_source_t    source;
    uint16_t          target_dac_id;
    dfuni_ctrl_bus_t  ctrl_bus;
    dfuni_audio_fmt_t audio_fmt;
    dfuni_chip_mode_t chip_mode;
    uint8_t           internal_filter_idx; /* Chip's internal FIR preset index */
    uint8_t           i2c_addr_7bit;
    uint8_t           i2c_addr_right_7bit; /* 0 => auto i2c_addr_7bit + 1 in Dual-Mono */
    uint8_t           dpll_bandwidth;      /* 0..15 (ESS / AKM DPLL tuning) */
    int16_t           thd_comp_c2;         /* 2nd-harmonic THD compensation */
    int16_t           thd_comp_c3;         /* 3rd-harmonic THD compensation */
    uint8_t           sound_color;         /* 0..3 (AKM Sound Color / ROHM tuning) */
    bool              deemphasis_en;
    bool              phase_invert;
    uint8_t           volume_step;
    bool              muted;
    bool              mclk_out_enabled;
    uint32_t          sample_rate_hz;
} dfuni_runtime_config_t;

#define DFUNI_RUNTIME_CONFIG_DEFAULT {           \
    .source              = DFUNI_SRC_I2S_SLAVE,  \
    .target_dac_id       = 0u,                   \
    .ctrl_bus            = DFUNI_CTRL_I2C,       \
    .audio_fmt           = DFUNI_AUDIO_I2S,      \
    .chip_mode           = DFUNI_MODE_STEREO,    \
    .internal_filter_idx = 0u,                   \
    .i2c_addr_7bit       = 0x48u,                \
    .i2c_addr_right_7bit = 0u,                   \
    .dpll_bandwidth      = 5u,                   \
    .thd_comp_c2         = 0,                    \
    .thd_comp_c3         = 0,                    \
    .sound_color         = 0u,                   \
    .deemphasis_en       = false,                \
    .phase_invert        = false,                \
    .volume_step         = DSPMAX_VOL_DEFAULT_STEP, \
    .muted               = false,                \
    .mclk_out_enabled    = true,                 \
    .sample_rate_hz      = 48000u                \
}

#endif /* DFUNI_CONFIG_H */
