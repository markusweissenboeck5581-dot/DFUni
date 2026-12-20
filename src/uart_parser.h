/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_UART_PARSER_H
#define DFUNI_UART_PARSER_H

#include <stdint.h>
#include <stdbool.h>
#include "dfuni_config.h"
#include "siggen.h"

#define UART_LINE_BUF_SIZE 64u

typedef enum {
    UART_CMD_NONE = 0,
    UART_CMD_UNKNOWN,
    UART_CMD_HELP,
    UART_CMD_MENU,
    UART_CMD_BACK,
    UART_CMD_EXIT,
    UART_CMD_STATUS,
    UART_CMD_PERF,
    UART_CMD_PERF_RESET,
    UART_CMD_PINOUT,
    UART_CMD_LOG,
    UART_CMD_SAVE_CFG,
    UART_CMD_FACTORY_RESET,
    UART_CMD_MENU_DIGIT,

    /* Source & DSPMax DSP Commands */
    UART_CMD_SET_INPUT,
    UART_CMD_SET_FILTER,
    UART_CMD_SET_OSR,
    UART_CMD_SET_BITS,
    UART_CMD_SET_DITHER,
    UART_CMD_SET_SHAPER,
    UART_CMD_SET_SLEW,
    UART_CMD_SET_FS,
    UART_CMD_SET_AUTO_FS,
    UART_CMD_SET_CLK_MODE,
    UART_CMD_SET_CLK_SOURCE,
    UART_CMD_SET_VCXO_BW,
    UART_CMD_SET_MCLK_OUT,
    UART_CMD_SET_FIFO_TARGET,
    UART_CMD_TCXO_RESCAN,
    UART_CMD_SET_VOL_STEP,
    UART_CMD_SET_VOL_DB,
    UART_CMD_SET_VOL_CURVE,
    UART_CMD_SET_VOL_POT,
    UART_CMD_SET_VOL_FILTER,
    UART_CMD_SET_VOL_RAMP,
    UART_CMD_SET_HW_VOL_SYNC,
    UART_CMD_POT_CAL,
    UART_CMD_SET_MUTE,
    UART_CMD_SET_DIAG,
    UART_CMD_GEN_WAVE,
    UART_CMD_GEN_FREQ,
    UART_CMD_GEN_LEVEL,
    UART_CMD_GEN_CH,

    /* DFUni Delta-Sigma Target & Register Commands */
    UART_CMD_TARGET_LIST,
    UART_CMD_TARGET_SET_CHIP,
    UART_CMD_SET_CTRL_BUS,
    UART_CMD_SET_AUDIO_FMT,
    UART_CMD_SET_CHIP_MODE,
    UART_CMD_SET_INT_FILTER,
    UART_CMD_SET_DPLL,
    UART_CMD_SET_SC,
    UART_CMD_SET_THD,
    UART_CMD_SET_PHASE,
    UART_CMD_SET_DEEMP,
    UART_CMD_SET_DAC_PWRDN,
    UART_CMD_SET_I2C_ADDR,
    UART_CMD_SET_TI_OS,
    UART_CMD_SET_TI_ATS,
    UART_CMD_SET_TI_INZD,
    UART_CMD_SET_TI_DFMS,
    UART_CMD_SET_TI_PCMZ,
    UART_CMD_SET_TI_DZ,
    UART_CMD_SET_AD_MCLK,
    UART_CMD_SET_AD_ZFLAG,
    UART_CMD_SET_AD_SACD,
    UART_CMD_SOFT_RESET_DAC,
    UART_CMD_PROBE_DAC,
    UART_CMD_APPLY_DAC,
    UART_CMD_I2C_SCAN,
} uart_cmd_id_t;

typedef struct {
    uart_cmd_id_t id;
    union {
        uint8_t              digit;
        dfuni_source_t       input_src;
        dspmax_filter_mode_t filter_mode;
        dfuni_ctrl_bus_t     ctrl_bus;
        dfuni_audio_fmt_t    audio_fmt;
        dfuni_chip_mode_t    chip_mode;
        dspmax_clk_mode_t    clk_mode;
        dspmax_clk_source_t  clk_source;
        dspmax_vcxo_bw_t     vcxo_bw;
        dspmax_vol_curve_t   vol_curve;
        dspmax_pot_flt_t     pot_filter;
        uint8_t              bits;
        uint8_t              osr;
        uint8_t              shaper;
        uint8_t              vol_step;
        uint8_t              vol_ramp_ms;
        uint8_t              u8_val;
        uint16_t             fifo_frames;
        uint16_t             target_id;
        uint8_t              pot_op; /* 0=status, 1=min, 2=max, 3=mid, 4=reset */
        uint32_t             fs_hz;
        bool                 flag;
        siggen_wave_t        gen_wave;
        siggen_channel_t     gen_ch;
        float                fval;
        struct { int16_t c2; int16_t c3; } thd;
        struct { uint8_t mask; uint8_t val; } sacd;
    } arg;
    char raw_line[UART_LINE_BUF_SIZE];
} uart_cmd_t;

typedef struct {
    char     line_buf[UART_LINE_BUF_SIZE];
    uint32_t line_len;
} uart_parser_t;

void uart_parser_init(uart_parser_t *parser);
bool uart_parser_poll(uart_parser_t *parser, uart_cmd_t *out_cmd);
void uart_parser_print_help(void);

#endif /* DFUNI_UART_PARSER_H */
