/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_UI_MENU_H
#define DFUNI_UI_MENU_H

#include <stdbool.h>
#include "ssd1309.h"
#include "rotary_encoder.h"
#include "volume_pot.h"
#include "uart_parser.h"

/* ============================================================================
 * DFUni - Source -> Target (Delta-Sigma DAC) -> DSP & Audio -> System UI
 *
 * Full DSPMax/DFMax feature parity on 128x64 SSD1309 OLED + Rotary Encoder +
 * ADC2 Volume Pot + synchronized 115200 8N1 USART CLI.
 * ============================================================================ */

typedef enum {
    MENU_STATE_IDLE = 0,        /* Home/Status (3 pages via encoder) */
    MENU_STATE_MAIN,            /* Source, Target (DAC), DSP & Audio, System */
    MENU_STATE_SOURCE,          /* I2S Slave / S/PDIF / Signal Generator */
    MENU_STATE_SRC_I2S,         /* Activate, Auto-Fs, Sample Rate, FIFO */
    MENU_STATE_SAMPLERATE,      /* 44.1 .. 192 kHz + Auto-Fs */
    MENU_STATE_SIGGEN,          /* State, Wave, Freq, Level, Ch, Presets */
    MENU_STATE_SIGGEN_WAVE,     /* 7-waveform selector */
    MENU_STATE_SIGGEN_PARAMS,   /* 13 Freq/Level presets */
    MENU_STATE_TARGET,          /* Select DAC / Target Options / Target Pinout */
    MENU_STATE_TARGET_VENDOR,   /* 8 Delta-Sigma vendor groups */
    MENU_STATE_TARGET_CHIP,     /* 56 chips filtered by selected vendor */
    MENU_STATE_TARGET_OPTS,     /* Ctrl, Audio, Mode, IntFlt, DPLL, SC, Phase, Deemp, MCLK, Slew, Scan, Probe */
    MENU_STATE_TARGET_PINOUT,   /* Live Pico 2 wiring for active DAC + bus */
    MENU_STATE_DSP,             /* Volume / Digital Filter / Oversampling / Quantizer */
    MENU_STATE_VOLUME,          /* Level, Mute, Dim, HW/DSP Vol, Src, Curve, Pot Flt, Ramp */
    MENU_STATE_FILTER,          /* All 7 audiophile FIR profiles */
    MENU_STATE_OSR,             /* Legal OSRs (1x/2x/4x/8x) for active DAC + Fs */
    MENU_STATE_QUANT,           /* Bits (24/20/18/16), Dither, Shaper, Soft-Mute */
    MENU_STATE_SYSTEM,          /* Clocking, Full Pinout, Events, Save, Factory, Perf */
    MENU_STATE_CLOCKING,        /* Source, Mode, VCXO BW, FIFO, MCLK, Auto-Fs, Rescan */
    MENU_STATE_PINOUT,          /* Full 5-page Pico 2 header reference */
    MENU_STATE_EVENTS           /* 32-entry SRAM Event / Error Log viewer */
} menu_state_t;

void ui_menu_init(ssd1309_t *oled, rotary_encoder_t *enc,
                  volume_pot_t *vol_pot, uart_parser_t *uart);
void ui_menu_poll(void);

#endif /* DFUNI_UI_MENU_H */
