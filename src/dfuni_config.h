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

#ifndef DSPMAX_CLOCK_MHZ
#ifdef DFUNI_CLOCK_MHZ
#define DSPMAX_CLOCK_MHZ DFUNI_CLOCK_MHZ
#else
#define DSPMAX_CLOCK_MHZ 381
#endif
#endif

#ifndef DFUNI_CLOCK_MHZ
#define DFUNI_CLOCK_MHZ DSPMAX_CLOCK_MHZ
#endif

#define DSPMAX_SYS_CLOCK_HZ     (DSPMAX_CLOCK_MHZ * 1000000u)
#if DSPMAX_CLOCK_MHZ == 381
#define DSPMAX_PLL_VCO_HZ       1524000000u
#define DSPMAX_PLL_POSTDIV1     4u
#define DSPMAX_PLL_POSTDIV2     1u
#define DSPMAX_FLASH_CLKDIV     5u
#elif DSPMAX_CLOCK_MHZ == 404 || DSPMAX_CLOCK_MHZ == 408 || DSPMAX_CLOCK_MHZ == 424 || DSPMAX_CLOCK_MHZ == 432
#define DSPMAX_PLL_VCO_HZ       (DSPMAX_SYS_CLOCK_HZ * 3u)
#define DSPMAX_PLL_POSTDIV1     3u
#define DSPMAX_PLL_POSTDIV2     1u
#define DSPMAX_FLASH_CLKDIV     6u
#else
#error Unsupported DSPMax/DFUni clock profile
#endif
#if defined(PICO_FLASH_SPI_CLKDIV) && PICO_FLASH_SPI_CLKDIV != DSPMAX_FLASH_CLKDIV
#error Flash divider mismatch
#endif
#define DSPMAX_VREG             VREG_VOLTAGE_1_25

#define DSPMAX_FB_SYS_CLOCK_HZ  307200000u
#define DSPMAX_FB_PLL_VCO_HZ    1536000000u
#define DSPMAX_FB_PLL_POSTDIV1  5u
#define DSPMAX_FB_PLL_POSTDIV2  1u
#define DSPMAX_FB_FLASH_CLKDIV  4u
#define DSPMAX_FB_VREG          VREG_VOLTAGE_1_20

#define DFUNI_SYS_CLOCK_HZ      DSPMAX_SYS_CLOCK_HZ
#define DFUNI_PLL_VCO_HZ        DSPMAX_PLL_VCO_HZ
#define DFUNI_PLL_POSTDIV1      DSPMAX_PLL_POSTDIV1
#define DFUNI_PLL_POSTDIV2      DSPMAX_PLL_POSTDIV2
#define DFUNI_FLASH_CLKDIV      DSPMAX_FLASH_CLKDIV
#define DFUNI_VREG              DSPMAX_VREG

#define DFUNI_FB_SYS_CLOCK_HZ   DSPMAX_FB_SYS_CLOCK_HZ
#define DFUNI_FB_PLL_VCO_HZ     DSPMAX_FB_PLL_VCO_HZ
#define DFUNI_FB_PLL_POSTDIV1   DSPMAX_FB_PLL_POSTDIV1
#define DFUNI_FB_PLL_POSTDIV2   DSPMAX_FB_PLL_POSTDIV2
#define DFUNI_FB_FLASH_CLKDIV   DSPMAX_FB_FLASH_CLKDIV
#define DFUNI_FB_VREG           DSPMAX_FB_VREG

/* --- Audio Source Pins (shared Pico 2 layout) --- */
#define DSPMAX_I2S_IN_DATA_PIN      1u
#define DSPMAX_I2S_IN_BCK_PIN       2u
#define DSPMAX_I2S_IN_LRCLK_PIN     3u
#define DSPMAX_SPDIF_IN_PIN         5u

/* --- Serial Audio Output to Delta-Sigma DAC (1-wire SE ONLY — never touch GP7/10/11/22/26/27!) --- */
#define DFUNI_DAC_DATA_PIN          6u  /* I2S / LJ / RJ serial data out */
#define DFUNI_DAC_BCK_PIN           14u /* BCK */
#define DFUNI_DAC_LRCK_PIN          15u /* LRCK / WS */

#define DSPMAX_DAC_OUT_DOL_PIN      DFUNI_DAC_DATA_PIN
#define DSPMAX_DAC_OUT_BCKO_PIN     DFUNI_DAC_BCK_PIN
#define DSPMAX_DAC_OUT_WCKO_PIN     DFUNI_DAC_LRCK_PIN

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
#define DSPMAX_VOL_DIM_STEP         54u
#define DSPMAX_VOL_MIN_DB           (-80.0f)
#define DSPMAX_ISO_HEADROOM_DB      (-4.0f)
#define DSPMAX_VOL_RAMP_DEFAULT_MS  12u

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

/* --- Audio, Oversampling & DMA Block Parameters --- */
#define DSPMAX_DEFAULT_FS_HZ        48000u
#define DSPMAX_OSR_1X               1u
#define DSPMAX_OSR_2X               2u
#define DSPMAX_OSR_4X               4u
#define DSPMAX_OSR_8X               8u
#define DSPMAX_OSR_MAX              DSPMAX_OSR_8X
#define DSPMAX_MAX_INPUT_FRAMES     8u
#define DSPMAX_MAX_OSR_SAMPLES      32u
#define DSPMAX_VCXO_MAX_PPM         1000.0f
#define DSPMAX_FIFO_DEFAULT_FRAMES  64u

/* --- Noise-Shaper Order --- */
#define DSPMAX_SHAPER_OFF           0u
#define DSPMAX_SHAPER_1ST           1u
#define DSPMAX_SHAPER_2ND           2u

/* --- Compatibility & DSP enums --- */
typedef enum {
    DSPMAX_CLK_FAMILY_44K = 0,
    DSPMAX_CLK_FAMILY_48K = 1
} dspmax_clk_family_t;

typedef enum {
    DSPMAX_CLK_ASYNC_VCXO = 0,
    DSPMAX_CLK_SYNC_SLAVE = 1
} dspmax_clk_mode_t;

typedef enum {
    DSPMAX_CLK_SRC_AUTO     = 0,
    DSPMAX_CLK_SRC_INTERNAL = 1,
    DSPMAX_CLK_SRC_EXT_TCXO = 2
} dspmax_clk_source_t;

typedef enum {
    DSPMAX_VCXO_BW_SLOW   = 0,
    DSPMAX_VCXO_BW_NORMAL = 1,
    DSPMAX_VCXO_BW_FAST   = 2
} dspmax_vcxo_bw_t;

typedef enum {
    DSPMAX_VOL_CURVE_PERC = 0,
    DSPMAX_VOL_CURVE_LOG  = 1,
    DSPMAX_VOL_CURVE_LIN  = 2
} dspmax_vol_curve_t;

typedef enum {
    DSPMAX_POT_FLT_OFF   = 0,
    DSPMAX_POT_FLT_MED   = 1,
    DSPMAX_POT_FLT_STEEP = 2
} dspmax_pot_flt_t;

/* Persistent IDs matching DSPMax/DFMax FIR profiles */
typedef enum {
    DSPMAX_FILTER_SHARP      = 0,
    DSPMAX_FILTER_SLOW       = 1,
    DSPMAX_FILTER_APODIZING  = 2,
    DSPMAX_FILTER_MIN_SHARP  = 3,
    DSPMAX_FILTER_MIN_SLOW   = 4,
    DSPMAX_FILTER_LOW_DISP   = 5,
    DSPMAX_FILTER_SUPER_SLOW = 6,
    DSPMAX_FILTER_NOS        = 7
} dspmax_filter_mode_t;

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
    dfuni_source_t       source;
    uint16_t             target_dac_id;
    dfuni_ctrl_bus_t     ctrl_bus;
    dfuni_audio_fmt_t    audio_fmt;
    dfuni_chip_mode_t    chip_mode;
    uint8_t              internal_filter_idx; /* Chip's internal FIR preset index */
    uint8_t              i2c_addr_7bit;
    uint8_t              i2c_addr_right_7bit; /* 0 => auto i2c_addr_7bit + 1 in Dual-Mono */
    uint8_t              dpll_bandwidth;      /* 0..15 (ESS / AKM DPLL tuning) */
    int16_t              thd_comp_c2;         /* 2nd-harmonic THD compensation */
    int16_t              thd_comp_c3;         /* 3rd-harmonic THD compensation */
    uint8_t              sound_color;         /* 0..3 (AKM Sound Color / ROHM tuning) */
    bool                 deemphasis_en;
    bool                 phase_invert;
    uint8_t              volume_step;
    bool                 muted;
    bool                 mclk_out_enabled;
    uint32_t             sample_rate_hz;

    /* DSPMax DSP, Clocking & Volume Engine Parameters */
    dspmax_filter_mode_t filter_mode;
    uint8_t              osr_factor;          /* 1, 2, 4, or 8 */
    uint8_t              output_bits;         /* 24, 20, 18, or 16 */
    bool                 dither_enabled;
    uint8_t              shaper_order;        /* 0, 1, or 2 */
    bool                 slew_limit;          /* true = SLOW 2/4mA, false = FAST 12mA */
    dspmax_clk_source_t  clk_source;          /* INTERNAL default / AUTO / EXT_TCXO */
    dspmax_clk_mode_t    clk_mode;            /* ASYNC default / SYNC */
    dspmax_vcxo_bw_t     vcxo_bw;
    uint16_t             fifo_target_frames;  /* 64 default (64..2048) */
    bool                 auto_fs;
    dspmax_vol_curve_t   vol_curve;
    dspmax_pot_flt_t     vol_pot_filter;
    bool                 vol_pot_enabled;
    uint8_t              vol_ramp_ms;         /* 12, 25, or 50 ms */
    bool                 hw_vol_sync;         /* true = DAC I2C/SPI volume, false = DSP Q0.31 */

    /* Extended non-volume DAC register controls (TI PCM179x & AD1955) */
    bool                 dac_power_down;      /* PCM179x Reg19 OPE / AD1955 Reg0 Bit15 */
    uint8_t              ti_os_rate;          /* PCM179x Reg20 OS[1:0]: 0=64x, 1=128x, 2=32x */
    uint8_t              ti_ats_rate;         /* PCM179x Reg19 ATS[1:0]: 0=1x, 1=1/2, 2=1/4, 3=1/8 */
    bool                 ti_inzd_mute;        /* PCM179x Reg19 INZD: Infinite Zero Detect Mute */
    bool                 ti_dfms_stereo;      /* PCM179x Reg19 DFMS: External DF Stereo Mode */
    bool                 ti_pcmz_en;          /* PCM179x Reg21 PCMZ: PCM Zero Flag Output Enable */
    uint8_t              ti_dz_mode;          /* PCM179x Reg21 DZ[1:0]: 0=OFF, 1=Even, 2=96h */
    uint8_t              ad1955_mclk_mode;    /* AD1955 Reg1[10:9]: 0=256fs, 1=512fs, 2=768fs */
    bool                 ad1955_zflag_low;    /* AD1955 Reg1[8]: 0=Active High, 1=Active Low */
    uint8_t              ad1955_sacd_cfg;     /* AD1955 Reg1[7:2] packed + bit6=SACD Master */
} dfuni_runtime_config_t;

#define DFUNI_RUNTIME_CONFIG_DEFAULT {              \
    .source              = DFUNI_SRC_I2S_SLAVE,     \
    .target_dac_id       = 0u,                      \
    .ctrl_bus            = DFUNI_CTRL_I2C,          \
    .audio_fmt           = DFUNI_AUDIO_I2S,         \
    .chip_mode           = DFUNI_MODE_STEREO,       \
    .internal_filter_idx = 0u,                      \
    .i2c_addr_7bit       = 0x48u,                   \
    .i2c_addr_right_7bit = 0u,                      \
    .dpll_bandwidth      = 5u,                      \
    .thd_comp_c2         = 0,                       \
    .thd_comp_c3         = 0,                       \
    .sound_color         = 0u,                      \
    .deemphasis_en       = false,                   \
    .phase_invert        = false,                   \
    .volume_step         = DSPMAX_VOL_DEFAULT_STEP, \
    .muted               = false,                   \
    .mclk_out_enabled    = true,                    \
    .sample_rate_hz      = DSPMAX_DEFAULT_FS_HZ,    \
    .filter_mode         = DSPMAX_FILTER_SHARP,     \
    .osr_factor          = DSPMAX_OSR_1X,           \
    .output_bits         = 24u,                     \
    .dither_enabled      = true,                    \
    .shaper_order        = DSPMAX_SHAPER_1ST,       \
    .slew_limit          = true,                    \
    .clk_source          = DSPMAX_CLK_SRC_INTERNAL, \
    .clk_mode            = DSPMAX_CLK_ASYNC_VCXO,   \
    .vcxo_bw             = DSPMAX_VCXO_BW_NORMAL,   \
    .fifo_target_frames  = DSPMAX_FIFO_DEFAULT_FRAMES, \
    .auto_fs             = true,                    \
    .vol_curve           = DSPMAX_VOL_CURVE_PERC,   \
    .vol_pot_filter      = DSPMAX_POT_FLT_STEEP,    \
    .vol_pot_enabled     = true,                    \
    .vol_ramp_ms         = DSPMAX_VOL_RAMP_DEFAULT_MS, \
    .hw_vol_sync         = true,                    \
    .dac_power_down      = false,                   \
    .ti_os_rate          = 0u,                      \
    .ti_ats_rate         = 0u,                      \
    .ti_inzd_mute        = false,                   \
    .ti_dfms_stereo      = false,                   \
    .ti_pcmz_en          = true,                    \
    .ti_dz_mode          = 0u,                      \
    .ad1955_mclk_mode    = 0u,                      \
    .ad1955_zflag_low    = false,                   \
    .ad1955_sacd_cfg     = 0u                       \
}

#endif /* DFUNI_CONFIG_H */
