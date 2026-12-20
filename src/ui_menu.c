/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "ui_menu.h"
#include "dfuni_config.h"
#include "dfuni_dac_catalog.h"
#include "dfuni_dac_driver.h"
#include "dfuni_ctrl_bus.h"
#include "filter_profiles.h"
#include "audio_engine.h"
#include "event_log.h"
#include "config_store.h"
#include "perf_diag.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/time.h"
#include "hardware/clocks.h"
#include "hardware/structs/qmi.h"
#include "hardware/regs/addressmap.h"

extern char __bss_end__[];

#define OLED_VISIBLE_ROWS  5u
#define OLED_ROW_START_Y   13u
#define OLED_ROW_PITCH_Y   10u

static ssd1309_t        *g_oled           = NULL;
static rotary_encoder_t *g_enc            = NULL;
static volume_pot_t     *g_vol_pot        = NULL;
static uart_parser_t    *g_uart           = NULL;
static bool              g_ui_initialized = false;

static menu_state_t    g_state             = MENU_STATE_IDLE;
static menu_state_t    g_fs_return_state   = MENU_STATE_SRC_I2S;
static uint8_t         g_cursor            = 0u;
static uint8_t         g_scroll            = 0u;
static uint8_t         g_home_page         = 0u;
static uint8_t         g_pinout_page       = 0u;
static uint8_t         g_selected_vendor   = 0u;
static bool            g_vol_edit_mode     = false;
static bool            g_vol_dim_active    = false;
static uint8_t         g_vol_dim_prev_step = DSPMAX_VOL_DEFAULT_STEP;
static uint8_t         g_siggen_edit_mode  = 0u; /* 0 = nav, 1 = freq, 2 = level */
static siggen_wave_t   g_siggen_last_wave  = SIGGEN_WAVE_SINE;
static bool            g_oled_dirty        = true;
static bool            g_diag_enabled      = false;
static absolute_time_t g_next_oled_refresh;
static absolute_time_t g_next_uart_diag;

static const uint32_t k_sample_rates[6] = {
    44100u, 48000u, 88200u, 96000u, 176400u, 192000u
};
static const uint8_t  k_osr_factors[4]  = { 8u, 4u, 2u, 1u };
static const uint8_t  k_word_bits[4]    = { 24u, 20u, 18u, 16u };
static const uint16_t k_fifo_opts[5]    = { 64u, 128u, 256u, 1024u, 2048u };
static const uint8_t  k_ramp_opts[3]    = { 12u, 25u, 50u };

typedef struct {
    const char *label;
    uint8_t     kind; /* 0 = freq, 1 = level */
    float       fval;
} siggen_preset_t;

static const siggen_preset_t k_siggen_presets[13] = {
    { " Freq 20 Hz",     0u,    20.0f },
    { " Freq 100 Hz",    0u,   100.0f },
    { " Freq 440 Hz",    0u,   440.0f },
    { " Freq 997 Hz",    0u,   997.0f },
    { " Freq 1000 Hz",   0u,  1000.0f },
    { " Freq 10000 Hz",  0u, 10000.0f },
    { " Freq 19000 Hz",  0u, 19000.0f },
    { " Freq 20000 Hz",  0u, 20000.0f },
    { " Level 0 dBFS",   1u,     0.0f },
    { " Level -3 dBFS",  1u,    -3.0f },
    { " Level -20 dBFS", 1u,   -20.0f },
    { " Level -60 dBFS", 1u,   -60.0f },
    { " Level -90 dBFS", 1u,   -90.0f }
};

/* ============================================================================
 * Helpers / short labels
 * ============================================================================ */
static const char *input_name(dfuni_source_t s) {
    if (s == DFUNI_SRC_SPDIF)  return "S/PDIF";
    if (s == DFUNI_SRC_SIGGEN) return "Signal Gen (int)";
    return "I2S-Slave";
}

static const char *filter_short(dspmax_filter_mode_t f) {
    const filter_profile_t *p = filter_profile(f);
    return p ? p->label : "Unknown";
}

static const char *shaper_short(uint8_t order) {
    if (order == DSPMAX_SHAPER_2ND) return "2nd";
    if (order == DSPMAX_SHAPER_1ST) return "1st";
    return "OFF";
}

static const char *siggen_wave_short(siggen_wave_t w) {
    switch (w) {
        case SIGGEN_WAVE_SINE:    return "Sine";
        case SIGGEN_WAVE_SWEEP:   return "Log-Sweep";
        case SIGGEN_WAVE_WHITE:   return "White Noise";
        case SIGGEN_WAVE_IMPULSE: return "Dirac 50ms";
        case SIGGEN_WAVE_SQUARE:  return "Square";
        case SIGGEN_WAVE_IMD:     return "CCIF 19+20k";
        case SIGGEN_WAVE_JTEST:   return "J-Test";
        default:                  return "OFF";
    }
}

static const char *siggen_ch_short(siggen_channel_t ch) {
    switch (ch) {
        case SIGGEN_CH_LEFT:   return "L";
        case SIGGEN_CH_RIGHT:  return "R";
        case SIGGEN_CH_INVERT: return "L/-R";
        default:               return "L+R";
    }
}

static const char *clk_src_short(dspmax_clk_source_t s) {
    if (s == DSPMAX_CLK_SRC_INTERNAL) return "INT PLL";
    if (s == DSPMAX_CLK_SRC_EXT_TCXO) return "EXT TCXO";
    return "AUTO";
}

static const char *vcxo_bw_short(dspmax_vcxo_bw_t b) {
    if (b == DSPMAX_VCXO_BW_SLOW) return "Slow";
    if (b == DSPMAX_VCXO_BW_FAST) return "Fast";
    return "Normal";
}

static const char *vol_curve_short(dspmax_vol_curve_t c) {
    if (c == DSPMAX_VOL_CURVE_LOG) return "Log";
    if (c == DSPMAX_VOL_CURVE_LIN) return "Lin";
    return "Perc";
}

static const char *pot_flt_short(dspmax_pot_flt_t f) {
    if (f == DSPMAX_POT_FLT_OFF) return "Off";
    if (f == DSPMAX_POT_FLT_MED) return "Med";
    return "Steep";
}

static uint8_t count_vendor_chips(uint8_t vendor) {
    uint8_t n = 0u;
    for (uint32_t i = 0u; i < DFUNI_DAC_COUNT; ++i) {
        if (g_dfuni_dacs[i].vendor == vendor) {
            n++;
        }
    }
    return n;
}

static const dfuni_dac_desc_t *nth_vendor_chip(uint8_t vendor, uint8_t idx) {
    uint8_t n = 0u;
    for (uint32_t i = 0u; i < DFUNI_DAC_COUNT; ++i) {
        if (g_dfuni_dacs[i].vendor == vendor) {
            if (n == idx) {
                return &g_dfuni_dacs[i];
            }
            n++;
        }
    }
    return &g_dfuni_dacs[0];
}

static void format_vol_header(char *buf, size_t len) {
    dfuni_runtime_config_t cfg;
    audio_engine_status_t  st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);

    if (st.muted || cfg.volume_step == 0u) {
        snprintf(buf, len, "   MUTE");
        return;
    }
    float db = audio_engine_get_volume_db();
    if (db > -0.05f) {
        snprintf(buf, len, "  0.0dB");
        return;
    }
    if (db < -99.9f) db = -99.9f;
    unsigned db10 = (unsigned)(-db * 10.0f + 0.5f);
    if (db10 > 999u) db10 = 999u;
    if (db10 >= 100u) {
        snprintf(buf, len, "-%u.%udB", (db10 / 10u) & 0x7Fu, db10 % 10u);
    } else {
        snprintf(buf, len, " -%u.%udB", (db10 / 10u) & 0xFu, db10 % 10u);
    }
}

static void enter_menu(menu_state_t next) {
    g_state            = next;
    g_cursor           = 0u;
    g_scroll           = 0u;
    g_vol_edit_mode    = false;
    g_siggen_edit_mode = 0u;
    g_oled_dirty       = true;
}

static const char *menu_title(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return "DFUni Menu";
        case MENU_STATE_SOURCE:        return "Source";
        case MENU_STATE_SRC_I2S:       return "I2S-Slave";
        case MENU_STATE_SAMPLERATE:    return "Sample Rate";
        case MENU_STATE_SIGGEN:        return "Signal Gen";
        case MENU_STATE_SIGGEN_WAVE:   return "SG Waveform";
        case MENU_STATE_SIGGEN_PARAMS: return "SG Presets";
        case MENU_STATE_TARGET:        return "Target DAC";
        case MENU_STATE_TARGET_VENDOR: return "Select Vendor";
        case MENU_STATE_TARGET_CHIP:   return g_dfuni_vendor_names[g_selected_vendor % DFUNI_VENDOR_COUNT];
        case MENU_STATE_TARGET_OPTS:   return "Target Opts";
        case MENU_STATE_TARGET_PINOUT: return "Target Pinout";
        case MENU_STATE_DSP:           return "DSP & Audio";
        case MENU_STATE_VOLUME:        return "Volume";
        case MENU_STATE_FILTER:        return "Digital Flt";
        case MENU_STATE_OSR:           return "Oversampling";
        case MENU_STATE_QUANT:         return "Quantizer";
        case MENU_STATE_SYSTEM:        return "System";
        case MENU_STATE_CLOCKING:      return "Clocking";
        case MENU_STATE_PINOUT:        return "Pico2 Pinout";
        case MENU_STATE_EVENTS:        return "Event Log";
        default:                       return "DFUni";
    }
}

static uint8_t target_opts_kind(const dfuni_dac_desc_t *d) {
    if (!d) return 0u;
    if (d->vendor == DFUNI_VENDOR_TI_BB) {
        if (strncmp(d->cli_name, "pcm5", 4) == 0) {
            return 4u; /* TI PCM5121/5122/5141/5142/5242/5252 Page 0 */
        }
        if ((d->cap_flags & (DFUNI_CCAP_I2C | DFUNI_CCAP_SPI)) == (DFUNI_CCAP_I2C | DFUNI_CCAP_SPI)) {
            return 1u; /* TI PCM1791/1791A/1792/1792A/1795/1796 dual-bus */
        }
    }
    if (strcmp(d->cli_name, "ad1955") == 0) {
        return 3u; /* Analog Devices AD1955 */
    }
    return 0u; /* Default 13-item layout */
}

static const char *ti_os_short(uint8_t os) {
    if (os == 1u) return "128x";
    if (os == 2u) return "32x";
    return "64x";
}

static const char *ti_ats_short(uint8_t ats) {
    if (ats == 1u) return "fs/2";
    if (ats == 2u) return "fs/4";
    if (ats == 3u) return "fs/8";
    return "fs/1";
}

static const char *ti_dz_short(uint8_t dz) {
    if (dz == 1u) return "Even";
    if (dz == 2u) return "96h";
    return "OFF";
}

static const char *ad1955_mclk_short(uint8_t mode) {
    if (mode == 1u) return "512fs";
    if (mode == 2u) return "768fs";
    return "256fs";
}

static uint8_t menu_item_count(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return 5u;  /* Source, Target, DSP, System, Close */
        case MENU_STATE_SOURCE:        return 4u;  /* I2S, S/PDIF, SigGen, Back */
        case MENU_STATE_SRC_I2S:       return 5u;  /* Activate, Auto-Fs, Fs, FIFO, Back */
        case MENU_STATE_SAMPLERATE:    return 8u;  /* 6 rates + Auto-Fs + Back */
        case MENU_STATE_SIGGEN:        return 7u;  /* State, Wave, Freq, Lvl, Ch, Presets, Back */
        case MENU_STATE_SIGGEN_WAVE:   return 8u;  /* 7 waves + Back */
        case MENU_STATE_SIGGEN_PARAMS: return 14u; /* 13 presets + Back */
        case MENU_STATE_TARGET:        return 4u;  /* Select DAC, Target Opts, Pinout, Back */
        case MENU_STATE_TARGET_VENDOR: return (uint8_t)(DFUNI_VENDOR_COUNT + 1u);
        case MENU_STATE_TARGET_CHIP:   return (uint8_t)(count_vendor_chips(g_selected_vendor) + 1u);
        case MENU_STATE_TARGET_OPTS: {
            dfuni_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            const uint8_t k = target_opts_kind(dfuni_dac_find(cfg.target_dac_id));
            if (k == 1u) return 20u; /* TI PCM179x dual-bus */
            if (k == 3u) return 18u; /* AD1955 */
            if (k == 4u) return 15u; /* TI PCM5xxx Page 0 */
            return 13u;              /* Default */
        }
        case MENU_STATE_DSP:           return 5u;  /* Volume, Filter, OSR, Quantizer, Back */
        case MENU_STATE_VOLUME:        return 9u;  /* Level, Mute, Dim, VolMode, Src, Curve, PotFlt, Ramp, Back */
        case MENU_STATE_FILTER:        return (uint8_t)(FILTER_PROFILE_COUNT + 1u);
        case MENU_STATE_OSR:           return 5u;  /* 8x, 4x, 2x, 1x NOS, Back */
        case MENU_STATE_QUANT:         return 10u; /* 4 bits + Dither + 3 shaper + Mute + Back */
        case MENU_STATE_SYSTEM:        return 7u;  /* Clocking, Pinout, Events, Save, Factory, Perf, Back */
        case MENU_STATE_CLOCKING:      return 9u;  /* 7 opts + live status + Back */
        default:                       return 0u;
    }
}

static void menu_item_label(menu_state_t s, uint8_t idx, char *buf, size_t len) {
    dfuni_runtime_config_t cfg;
    audio_engine_status_t  st;
    dfuni_driver_status_t  drv;
    siggen_config_t        sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_driver_status(&drv);
    audio_engine_get_siggen_config(&sg);
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg.target_dac_id);

    const uint8_t count = menu_item_count(s);
    if (count == 0u) {
        buf[0] = '\0';
        return;
    }
    if (idx == (uint8_t)(count - 1u)) {
        snprintf(buf, len, (s == MENU_STATE_MAIN) ? "< Close" : "< Back");
        return;
    }

    switch (s) {
        case MENU_STATE_MAIN: {
            static const char *const k_main[4] = {
                " Source", " Target (DAC)", " DSP & Audio", " System"
            };
            if (idx == 3u && event_log_has_alert()) {
                snprintf(buf, len, "!System");
            } else {
                snprintf(buf, len, "%s", k_main[idx]);
            }
            break;
        }
        case MENU_STATE_SOURCE: {
            static const char *const k_src[3] = {
                "I2S-Slave ->", "S/PDIF (rsv)", "Signal Gen ->"
            };
            const bool act = ((idx == 0u && cfg.source == DFUNI_SRC_I2S_SLAVE) ||
                              (idx == 1u && cfg.source == DFUNI_SRC_SPDIF) ||
                              (idx == 2u && cfg.source == DFUNI_SRC_SIGGEN));
            snprintf(buf, len, "%c%s", act ? '*' : ' ', k_src[idx]);
            break;
        }
        case MENU_STATE_SRC_I2S:
            switch (idx) {
                case 0u: snprintf(buf, len, "%cActivate I2S", (cfg.source == DFUNI_SRC_I2S_SLAVE) ? '*' : ' '); break;
                case 1u: snprintf(buf, len, "%cAuto-Fs: %s", cfg.auto_fs ? '*' : ' ', cfg.auto_fs ? "ON" : "OFF"); break;
                case 2u: snprintf(buf, len, " Rate: %lu Hz", (unsigned long)cfg.sample_rate_hz); break;
                default: snprintf(buf, len, " FIFO: %u Fr", (unsigned)cfg.fifo_target_frames); break;
            }
            break;
        case MENU_STATE_SAMPLERATE:
            if (idx < 6u) {
                snprintf(buf, len, "%c%lu Hz",
                         (cfg.sample_rate_hz == k_sample_rates[idx]) ? '*' : ' ',
                         (unsigned long)k_sample_rates[idx]);
            } else {
                snprintf(buf, len, "%cAuto-Fs: %s", cfg.auto_fs ? '*' : ' ', cfg.auto_fs ? "ON" : "OFF");
            }
            break;
        case MENU_STATE_SIGGEN: {
            const bool sg_on = (cfg.source == DFUNI_SRC_SIGGEN && sg.wave != SIGGEN_WAVE_OFF);
            const siggen_wave_t shown = sg_on ? sg.wave : g_siggen_last_wave;
            switch (idx) {
                case 0u: snprintf(buf, len, "%cState: %s", sg_on ? '*' : ' ', sg_on ? "ON" : "OFF"); break;
                case 1u: snprintf(buf, len, " Wave: %s", siggen_wave_short(shown)); break;
                case 2u:
                    if (g_siggen_edit_mode == 1u) snprintf(buf, len, ">Freq:[%.0fHz]", (double)sg.freq_hz);
                    else snprintf(buf, len, " Freq: %.0f Hz", (double)sg.freq_hz);
                    break;
                case 3u:
                    if (g_siggen_edit_mode == 2u) snprintf(buf, len, ">Lvl:[%.0fdBFS]", (double)sg.level_dbfs);
                    else snprintf(buf, len, " Lvl: %.0f dBFS", (double)sg.level_dbfs);
                    break;
                case 4u: snprintf(buf, len, " Ch: %s", siggen_ch_short(sg.channel)); break;
                default: snprintf(buf, len, " Presets ->"); break;
            }
            break;
        }
        case MENU_STATE_SIGGEN_WAVE: {
            const siggen_wave_t w = (siggen_wave_t)(idx + 1u);
            snprintf(buf, len, "%c%s", (sg.wave == w) ? '*' : ' ', siggen_wave_short(w));
            break;
        }
        case MENU_STATE_SIGGEN_PARAMS:
            snprintf(buf, len, "%s", k_siggen_presets[idx].label);
            break;
        case MENU_STATE_TARGET:
            switch (idx) {
                case 0u: snprintf(buf, len, " DAC: %s", d->oled_name); break;
                case 1u: snprintf(buf, len, " Target Opts ->"); break;
                default: snprintf(buf, len, " Target Pinout ->"); break;
            }
            break;
        case MENU_STATE_TARGET_VENDOR:
            snprintf(buf, len, "%c%s", (d->vendor == idx) ? '*' : ' ', g_dfuni_vendor_names[idx]);
            break;
        case MENU_STATE_TARGET_CHIP: {
            const dfuni_dac_desc_t *c = nth_vendor_chip(g_selected_vendor, idx);
            snprintf(buf, len, "%c%-13.13s -%u", (c->id == d->id) ? '*' : ' ', c->oled_name, (unsigned)c->thdn_neg_db);
            break;
        }
        case MENU_STATE_TARGET_OPTS: {
            const uint8_t kind = target_opts_kind(d);
            if (kind == 1u) {
                switch (idx) {
                    case 0u:
                        if (drv.fallback_used) snprintf(buf, len, " Ctrl: I2C->SPI");
                        else snprintf(buf, len, " Ctrl: %s", dfuni_ctrl_name(cfg.ctrl_bus));
                        break;
                    case 1u:  snprintf(buf, len, " Audio: %s", dfuni_audio_name(cfg.audio_fmt)); break;
                    case 2u:  snprintf(buf, len, " Mode: %s", dfuni_mode_name(cfg.chip_mode)); break;
                    case 3u:  snprintf(buf, len, " IntF: %s", dfuni_drv_filter_name(cfg.target_dac_id, cfg.internal_filter_idx)); break;
                    case 4u:  snprintf(buf, len, " OS Rate: %s", ti_os_short(cfg.ti_os_rate)); break;
                    case 5u:  snprintf(buf, len, "%cPhase Inv: %s", cfg.phase_invert ? '*' : ' ', cfg.phase_invert ? "ON" : "OFF"); break;
                    case 6u:  snprintf(buf, len, "%cDe-Emph: %s", cfg.deemphasis_en ? '*' : ' ', cfg.deemphasis_en ? "ON" : "OFF"); break;
                    case 7u:  snprintf(buf, len, " Mute Ramp: %s", ti_ats_short(cfg.ti_ats_rate)); break;
                    case 8u:  snprintf(buf, len, "%cInf Zero: %s", cfg.ti_inzd_mute ? '*' : ' ', cfg.ti_inzd_mute ? "ON" : "OFF"); break;
                    case 9u:  snprintf(buf, len, "%cDF Stereo: %s", cfg.ti_dfms_stereo ? '*' : ' ', cfg.ti_dfms_stereo ? "ON" : "OFF"); break;
                    case 10u: snprintf(buf, len, "%cPCM Zero: %s", cfg.ti_pcmz_en ? '*' : ' ', cfg.ti_pcmz_en ? "ON" : "OFF"); break;
                    case 11u: snprintf(buf, len, " DSD Zero: %s", ti_dz_short(cfg.ti_dz_mode)); break;
                    case 12u: snprintf(buf, len, "%cDAC Out: %s", !cfg.dac_power_down ? '*' : ' ', cfg.dac_power_down ? "OFF" : "ON"); break;
                    case 13u: snprintf(buf, len, " I2C Addr: 0x%02X", (unsigned)cfg.i2c_addr_7bit); break;
                    case 14u: snprintf(buf, len, "%cMCLK GP13: %s", cfg.mclk_out_enabled ? '*' : ' ', cfg.mclk_out_enabled ? "ON" : "OFF"); break;
                    case 15u: snprintf(buf, len, " PIO Slew: %s", cfg.slew_limit ? "LIM" : "OFF"); break;
                    case 16u: snprintf(buf, len, " > Soft Reset"); break;
                    case 17u: snprintf(buf, len, " > I2C1 Scan (UART)"); break;
                    default:  snprintf(buf, len, " > Probe [%s]", drv.chip_present ? "OK" : "ERR"); break;
                }
            } else if (kind == 3u) {
                switch (idx) {
                    case 0u:  snprintf(buf, len, " Ctrl: %s", dfuni_ctrl_name(cfg.ctrl_bus)); break;
                    case 1u:  snprintf(buf, len, " Audio: %s", dfuni_audio_name(cfg.audio_fmt)); break;
                    case 2u:  snprintf(buf, len, " Mode: %s", dfuni_mode_name(cfg.chip_mode)); break;
                    case 3u:  snprintf(buf, len, " MCLK Mode: %s", ad1955_mclk_short(cfg.ad1955_mclk_mode)); break;
                    case 4u:  snprintf(buf, len, "%cDe-Emph: %s", cfg.deemphasis_en ? '*' : ' ', cfg.deemphasis_en ? "ON" : "OFF"); break;
                    case 5u:  snprintf(buf, len, " Zero Flg: %s", cfg.ad1955_zflag_low ? "LOW" : "HIGH"); break;
                    case 6u:  snprintf(buf, len, " SACD Rate: %s", (cfg.ad1955_sacd_cfg & 0x20u) ? "128fs" : "64fs"); break;
                    case 7u:  snprintf(buf, len, " SACD Mode: %s", (cfg.ad1955_sacd_cfg & 0x10u) ? "Phase" : "Norm"); break;
                    case 8u:  snprintf(buf, len, " SACD Ph: %u", (unsigned)((cfg.ad1955_sacd_cfg >> 2) & 0x03u)); break;
                    case 9u:  snprintf(buf, len, "%cSACD Inv: %s", (cfg.ad1955_sacd_cfg & 0x02u) ? '*' : ' ', (cfg.ad1955_sacd_cfg & 0x02u) ? "ON" : "OFF"); break;
                    case 10u: snprintf(buf, len, " SACD Clk: %s", (cfg.ad1955_sacd_cfg & 0x01u) ? "Fall" : "Rise"); break;
                    case 11u: snprintf(buf, len, " SACD Role: %s", (cfg.ad1955_sacd_cfg & 0x40u) ? "Mst" : "Slv"); break;
                    case 12u: snprintf(buf, len, "%cPower-Dn: %s", cfg.dac_power_down ? '*' : ' ', cfg.dac_power_down ? "ON" : "OFF"); break;
                    case 13u: snprintf(buf, len, "%cPhase Inv: %s", cfg.phase_invert ? '*' : ' ', cfg.phase_invert ? "ON" : "OFF"); break;
                    case 14u: snprintf(buf, len, "%cMCLK GP13: %s", cfg.mclk_out_enabled ? '*' : ' ', cfg.mclk_out_enabled ? "ON" : "OFF"); break;
                    case 15u: snprintf(buf, len, " PIO Slew: %s", cfg.slew_limit ? "LIM" : "OFF"); break;
                    default:  snprintf(buf, len, " > Soft Reset"); break;
                }
            } else if (kind == 4u) {
                switch (idx) {
                    case 0u:
                        if (drv.fallback_used) snprintf(buf, len, " Ctrl: I2C->SPI");
                        else snprintf(buf, len, " Ctrl: %s", dfuni_ctrl_name(cfg.ctrl_bus));
                        break;
                    case 1u:  snprintf(buf, len, " Audio: %s", dfuni_audio_name(cfg.audio_fmt)); break;
                    case 2u:  snprintf(buf, len, " Mode: %s", dfuni_mode_name(cfg.chip_mode)); break;
                    case 3u:  snprintf(buf, len, " IntF: %s", dfuni_drv_filter_name(cfg.target_dac_id, cfg.internal_filter_idx)); break;
                    case 4u:  snprintf(buf, len, "%cDe-Emph: %s", cfg.deemphasis_en ? '*' : ' ', cfg.deemphasis_en ? "ON" : "OFF"); break;
                    case 5u:  snprintf(buf, len, "%cAuto-Mute: %s", cfg.ti_inzd_mute ? '*' : ' ', cfg.ti_inzd_mute ? "ON" : "OFF"); break;
                    case 6u:  snprintf(buf, len, "%cPower-Dn: %s", cfg.dac_power_down ? '*' : ' ', cfg.dac_power_down ? "ON" : "OFF"); break;
                    case 7u:  snprintf(buf, len, "%cPhase Inv: %s", cfg.phase_invert ? '*' : ' ', cfg.phase_invert ? "ON" : "OFF"); break;
                    case 8u:  snprintf(buf, len, " I2C Addr: 0x%02X", (unsigned)cfg.i2c_addr_7bit); break;
                    case 9u:  snprintf(buf, len, "%cMCLK GP13: %s", cfg.mclk_out_enabled ? '*' : ' ', cfg.mclk_out_enabled ? "ON" : "OFF"); break;
                    case 10u: snprintf(buf, len, " PIO Slew: %s", cfg.slew_limit ? "LIM" : "OFF"); break;
                    case 11u: snprintf(buf, len, " > Soft Reset"); break;
                    case 12u: snprintf(buf, len, " > I2C1 Scan (UART)"); break;
                    default:  snprintf(buf, len, " > Probe [%s]", drv.chip_present ? "OK" : "ERR"); break;
                }
            } else {
                switch (idx) {
                    case 0u:
                        if (drv.fallback_used) {
                            snprintf(buf, len, " Ctrl: I2C->SPI");
                        } else {
                            snprintf(buf, len, " Ctrl: %s", dfuni_ctrl_name(cfg.ctrl_bus));
                        }
                        break;
                    case 1u:  snprintf(buf, len, " Audio: %s", dfuni_audio_name(cfg.audio_fmt)); break;
                    case 2u:  snprintf(buf, len, " Mode: %s", dfuni_mode_name(cfg.chip_mode)); break;
                    case 3u:  snprintf(buf, len, " IntF: %s", dfuni_drv_filter_name(cfg.target_dac_id, cfg.internal_filter_idx)); break;
                    case 4u:  snprintf(buf, len, " DPLL BW: %u", (unsigned)cfg.dpll_bandwidth); break;
                    case 5u:  snprintf(buf, len, " SoundClr: %u", (unsigned)cfg.sound_color); break;
                    case 6u:  snprintf(buf, len, "%cPhase Inv: %s", cfg.phase_invert ? '*' : ' ', cfg.phase_invert ? "ON" : "OFF"); break;
                    case 7u:  snprintf(buf, len, "%cDe-Emph: %s", cfg.deemphasis_en ? '*' : ' ', cfg.deemphasis_en ? "ON" : "OFF"); break;
                    case 8u:  snprintf(buf, len, "%cMCLK GP13: %s", cfg.mclk_out_enabled ? '*' : ' ', cfg.mclk_out_enabled ? "ON" : "OFF"); break;
                    case 9u:  snprintf(buf, len, " PIO Slew: %s", cfg.slew_limit ? "LIM" : "OFF"); break;
                    case 10u: snprintf(buf, len, " > I2C1 Scan (UART)"); break;
                    default:  snprintf(buf, len, " > Probe [%s]", drv.chip_present ? "OK" : "ERR"); break;
                }
            }
            break;
        }
        case MENU_STATE_DSP:
            switch (idx) {
                case 0u: snprintf(buf, len, " Volume ->"); break;
                case 1u: snprintf(buf, len, " Ext FIR ->"); break;
                case 2u: snprintf(buf, len, " Oversamp: %ux", (unsigned)cfg.osr_factor); break;
                default: snprintf(buf, len, " Quantizer ->"); break;
            }
            break;
        case MENU_STATE_VOLUME:
            switch (idx) {
                case 0u:
                    if (g_vol_edit_mode) snprintf(buf, len, ">Level: [%3u%%]", (unsigned)cfg.volume_step);
                    else snprintf(buf, len, " Level: %3u%%", (unsigned)cfg.volume_step);
                    break;
                case 1u: snprintf(buf, len, "%cMute: %s", st.muted ? '*' : ' ', st.muted ? "ON" : "OFF"); break;
                case 2u: snprintf(buf, len, "%cDim(-20dB): %s", g_vol_dim_active ? '*' : ' ', g_vol_dim_active ? "ON" : "OFF"); break;
                case 3u:
                    if (!dfuni_hw_vol_allowed(d)) snprintf(buf, len, " Mode: DSP 64b (fix)");
                    else snprintf(buf, len, " Mode: %s", (cfg.hw_vol_sync && cfg.ctrl_bus != DFUNI_CTRL_HW) ? "DAC HW" : "DSP 64b");
                    break;
                case 4u: snprintf(buf, len, " Src: %s", cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder"); break;
                case 5u: snprintf(buf, len, " Curve: %s", vol_curve_short(cfg.vol_curve)); break;
                case 6u: snprintf(buf, len, " Pot Flt: %s", pot_flt_short(cfg.vol_pot_filter)); break;
                default: snprintf(buf, len, " Ramp: %u ms", (unsigned)cfg.vol_ramp_ms); break;
            }
            break;
        case MENU_STATE_FILTER:
            snprintf(buf, len, "%c%s",
                     (cfg.filter_mode == filter_profiles[idx].id) ? '*' : ' ',
                     filter_profiles[idx].label);
            break;
        case MENU_STATE_OSR: {
            const uint8_t osr = k_osr_factors[idx];
            const bool legal = audio_engine_is_osr_valid_active(osr);
            if (!legal) {
                snprintf(buf, len, " %ux (max Fs)", (unsigned)osr);
            } else if (osr == 1u) {
                snprintf(buf, len, "%c1x NOS", (cfg.osr_factor == 1u) ? '*' : ' ');
            } else {
                snprintf(buf, len, "%c%ux Oversamp.", (cfg.osr_factor == osr) ? '*' : ' ', (unsigned)osr);
            }
            break;
        }
        case MENU_STATE_QUANT:
            if (idx < 4u) {
                snprintf(buf, len, "%cBits: %u Bit", (cfg.output_bits == k_word_bits[idx]) ? '*' : ' ', (unsigned)k_word_bits[idx]);
            } else {
                switch (idx) {
                    case 4u: snprintf(buf, len, "%cDither: %s", cfg.dither_enabled ? '*' : ' ', cfg.dither_enabled ? "ON" : "OFF"); break;
                    case 5u: snprintf(buf, len, "%cShaper: OFF", (cfg.shaper_order == 0u) ? '*' : ' '); break;
                    case 6u: snprintf(buf, len, "%cShaper: 1st", (cfg.shaper_order == 1u) ? '*' : ' '); break;
                    case 7u: snprintf(buf, len, "%cShaper: 2nd", (cfg.shaper_order == 2u) ? '*' : ' '); break;
                    default: snprintf(buf, len, "%cSoft-Mute: %s", st.muted ? '*' : ' ', st.muted ? "ON" : "OFF"); break;
                }
            }
            break;
        case MENU_STATE_SYSTEM:
            switch (idx) {
                case 0u: snprintf(buf, len, " Clocking ->"); break;
                case 1u: snprintf(buf, len, " Pinout P01-40"); break;
                case 2u: snprintf(buf, len, "%cEvents / Log", event_log_has_alert() ? '!' : ' '); break;
                case 3u: snprintf(buf, len, " Save Config"); break;
                case 4u: snprintf(buf, len, " Factory Reset"); break;
                default: snprintf(buf, len, " Perf Diag (UART)"); break;
            }
            break;
        case MENU_STATE_CLOCKING:
            switch (idx) {
                case 0u: snprintf(buf, len, " Source: %s", clk_src_short(cfg.clk_source)); break;
                case 1u: snprintf(buf, len, " Mode: %s", (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC Int" : "ASYNC VCXO"); break;
                case 2u: snprintf(buf, len, " VCXO BW: %s", vcxo_bw_short(cfg.vcxo_bw)); break;
                case 3u: snprintf(buf, len, " FIFO: %u Fr", (unsigned)cfg.fifo_target_frames); break;
                case 4u: snprintf(buf, len, " MCLK GP13: %s", cfg.mclk_out_enabled ? "ON" : "OFF"); break;
                case 5u: snprintf(buf, len, " Auto-Fs: %s", cfg.auto_fs ? "ON" : "OFF"); break;
                case 6u: snprintf(buf, len, " > TCXO Re-Scan"); break;
                default:
                    if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
                        snprintf(buf, len, " [IntPLL %+.0fppm]", (double)st.vcxo_trim_ppm);
                    } else if (st.ext_tcxo_detected) {
                        snprintf(buf, len, " [TCXO %.2fMHz]", (double)st.measured_tcxo_khz / 1000.0);
                    } else {
                        snprintf(buf, len, " [NoTCXO->PLL]");
                    }
                    break;
            }
            break;
        default:
            buf[0] = '\0';
            break;
    }
}

/* ============================================================================
 * Printing helpers (Status / Pinout / Menu)
 * ============================================================================ */
static void print_uart_status(void) {
    dfuni_runtime_config_t cfg;
    audio_engine_status_t  st;
    dfuni_driver_status_t  drv;
    siggen_config_t        sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_driver_status(&drv);
    audio_engine_get_siggen_config(&sg);
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg.target_dac_id);

    printf("\n=== DFUni Status (%lu MHz) ===\n", (unsigned long)(clock_get_hz(clk_sys) / 1000000u));
    printf("  Target    : %s (%s, THD+N -%u dB, max %lu kHz)\n",
           d->oled_name, g_dfuni_vendor_names[d->vendor],
           (unsigned)d->thdn_neg_db, (unsigned long)(d->max_fs_hz / 1000u));
    printf("  Driver    : %s | bus=%s active=%s%s present=%s locked=%s id=0x%02X writes=%u/%u\n",
           drv.driver_name ? drv.driver_name : "none",
           drv.bus_ok ? "OK" : "ERR",
           dfuni_ctrl_name(drv.active_ctrl_bus),
           drv.fallback_used ? "(fb)" : "",
           drv.chip_present ? "Y" : "N",
           drv.locked ? "Y" : "N", (unsigned)drv.chip_id_raw,
           (unsigned)drv.writes_ok, (unsigned)drv.writes_fail);
    printf("  Ctrl/Fmt  : %s (I2C L=0x%02X R=0x%02X) | %s | Mode: %s | IntF[%u/%u]: %s\n",
           dfuni_ctrl_name(cfg.ctrl_bus), (unsigned)cfg.i2c_addr_7bit,
           (unsigned)dfuni_resolve_right_i2c_addr(&cfg, d),
           dfuni_audio_name(cfg.audio_fmt), dfuni_mode_name(cfg.chip_mode),
           (unsigned)cfg.internal_filter_idx, (unsigned)d->int_filter_cnt,
           dfuni_drv_filter_name(cfg.target_dac_id, cfg.internal_filter_idx));
    printf("  Input/DSP : %s (%s) | FIR: %s | OSR: %ux | %ub | Dither=%s Shaper=%s\n",
           input_name(cfg.source),
           (cfg.source == DFUNI_SRC_SIGGEN) ? "INT" : (st.rx_locked ? "LOCKED" : "WAIT"),
           (cfg.osr_factor == 1u) ? "NOS (1x)" : filter_short(cfg.filter_mode),
           (unsigned)cfg.osr_factor, (unsigned)cfg.output_bits,
           cfg.dither_enabled ? "ON" : "OFF", shaper_short(cfg.shaper_order));
    if (cfg.source == DFUNI_SRC_SIGGEN) {
        printf("  SigGen    : %s | %.1f Hz | %.1f dBFS | Ch=%s\n",
               siggen_wave_short(sg.wave), (double)sg.freq_hz,
               (double)sg.level_dbfs, siggen_ch_short(sg.channel));
    }
    printf("  Volume    : %u%% (%.1f dB) | Mode=%s | Src=%s | Curve=%s | PotFlt=%s | Ramp=%ums | Mute=%s\n",
           (unsigned)cfg.volume_step, (double)audio_engine_get_volume_db(),
           (cfg.hw_vol_sync && cfg.ctrl_bus != DFUNI_CTRL_HW) ? "DAC-HW" : "DSP-64b",
           cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder",
           vol_curve_short(cfg.vol_curve), pot_flt_short(cfg.vol_pot_filter),
           (unsigned)cfg.vol_ramp_ms, st.muted ? "ON" : "OFF");
    if (target_opts_kind(d) == 1u) {
        printf("  Tuning    : OS=%s ATS=%s INZD=%s DFMS=%s PCMZ=%s DZ=%s OPE=%s Phase=%s DeEmp=%s Slew=%s\n",
               ti_os_short(cfg.ti_os_rate), ti_ats_short(cfg.ti_ats_rate),
               cfg.ti_inzd_mute ? "ON" : "OFF", cfg.ti_dfms_stereo ? "ON" : "OFF",
               cfg.ti_pcmz_en ? "ON" : "OFF", ti_dz_short(cfg.ti_dz_mode),
               cfg.dac_power_down ? "OFF" : "ON",
               cfg.phase_invert ? "INV" : "NORM", cfg.deemphasis_en ? "ON" : "OFF",
               cfg.slew_limit ? "LIM" : "OFF");
    } else if (target_opts_kind(d) == 4u) {
        printf("  Tuning    : AutoMute=%s PwrDn=%s Phase=%s DeEmp=%s Slew=%s\n",
               cfg.ti_inzd_mute ? "ON" : "OFF",
               cfg.dac_power_down ? "ON" : "OFF",
               cfg.phase_invert ? "INV" : "NORM", cfg.deemphasis_en ? "ON" : "OFF",
               cfg.slew_limit ? "LIM" : "OFF");
    } else if (target_opts_kind(d) == 3u) {
        printf("  Tuning    : MCLK=%s ZFlg=%s SACD=0x%02X PwrDn=%s Phase=%s DeEmp=%s Slew=%s\n",
               ad1955_mclk_short(cfg.ad1955_mclk_mode),
               cfg.ad1955_zflag_low ? "LO" : "HI",
               (unsigned)cfg.ad1955_sacd_cfg,
               cfg.dac_power_down ? "ON" : "OFF",
               cfg.phase_invert ? "INV" : "NORM", cfg.deemphasis_en ? "ON" : "OFF",
               cfg.slew_limit ? "LIM" : "OFF");
    } else {
        printf("  Tuning    : DPLL=%u SC=%u C2=%d C3=%d Phase=%s DeEmp=%s Slew=%s\n",
               (unsigned)cfg.dpll_bandwidth, (unsigned)cfg.sound_color,
               (int)cfg.thd_comp_c2, (int)cfg.thd_comp_c3,
               cfg.phase_invert ? "INV" : "NORM", cfg.deemphasis_en ? "ON" : "OFF",
               cfg.slew_limit ? "LIM" : "OFF");
    }
    printf("  Clock/DMA : %lu Hz (Auto=%s Det=%lu) | %s | Lat=%.2fms | FIFO %lu/%u | UR=%lu OR=%lu | VCXO=%.1fppm | CPU=%u%% | REL=%s\n\n",
           (unsigned long)cfg.sample_rate_hz, cfg.auto_fs ? "ON" : "OFF",
           (unsigned long)st.detected_fs_hz,
           (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC" : "ASYNC",
           (double)st.latency_ms, (unsigned long)st.dma_rx_level,
           (unsigned)st.dma_rx_capacity, (unsigned long)st.dma_rx_underruns,
           (unsigned long)st.dma_rx_overruns, (double)st.vcxo_trim_ppm,
           (unsigned)st.cpu_load_pct, st.relay_on ? "ON" : "OFF");
}

static void print_uart_pinout(void) {
    dfuni_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg.target_dac_id);
    printf("\n=== DFUni Pico 2 Pinout [%s] ===\n", d->oled_name);
    printf("  P09 | GP6  : DAC Serial Audio DATA (%s)\n", dfuni_audio_name(cfg.audio_fmt));
    printf("  P19 | GP14 : DAC BCK (64x OSR*Fs)\n");
    printf("  P20 | GP15 : DAC LRCK / WS\n");
    printf("  P17 | GP13 : MCLK OUT [%s]\n", cfg.mclk_out_enabled ? "ON" : "OFF");
    printf("  P14 | GP10 : DAC Ctrl I2C1 SDA (isolated, 400 kHz)\n");
    printf("  P15 | GP11 : DAC Ctrl I2C1 SCL (isolated, 400 kHz)\n");
    printf("  P31 | GP26 : DAC Ctrl SPI1 SCK\n");
    printf("  P32 | GP27 : DAC Ctrl SPI1 MOSI\n");
    printf("  P29 | GP22 : DAC Ctrl SPI1 CS_L (Stereo / Left)\n");
    printf("  P10 | GP7  : DAC Ctrl SPI1 CS_R (Dual-Mono Right)\n");
    printf("  P11 | GP8  : OLED I2C0 SDA (0x3C)\n");
    printf("  P12 | GP9  : OLED I2C0 SCL\n");
    printf("  P02/04/05  : GP1/2/3 I2S Slave IN (DATA/BCK/LRCLK)\n");
    printf("  P01 | GP0  : TCXO 44.1k OE | P06 | GP4 : TCXO 48k OE\n");
    printf("  P26 | GP20 : EXT MCLK IN (GPIN0)\n");
    printf("  P16 | GP12 : Hardware Mute Relay\n");
    printf("  P21 | GP16 : UART0 TX | P22 | GP17 : UART0 RX\n");
    printf("  P24/25/27  : GP18/19/21 Encoder A / B / Button\n");
    printf("  P34 | GP28 : Volume Pot 10k lin (ADC2)\n\n");
}

static void print_uart_menu(void) {
    if (g_state == MENU_STATE_IDLE) {
        printf("[Menu closed - use 'menu', 'help' or rotary encoder]\n");
        return;
    }
    if (g_state == MENU_STATE_PINOUT || g_state == MENU_STATE_TARGET_PINOUT || g_state == MENU_STATE_EVENTS) {
        return;
    }
    const uint8_t count = menu_item_count(g_state);
    printf("\n=== %s ===\n", menu_title(g_state));
    for (uint8_t i = 0u; i < count; ++i) {
        char lbl[32];
        menu_item_label(g_state, i, lbl, sizeof(lbl));
        if (i == (uint8_t)(count - 1u)) {
            printf("  [0] %s\n> ", lbl);
        } else {
            printf("  [%u] %s\n", (unsigned)(i + 1u), lbl);
        }
    }
}

/* ============================================================================
 * OLED Rendering (DSPMax/DFMax exact layout)
 * ============================================================================ */
static void render_header(const char *left_13) {
    char vol_str[16];
    char line[36];
    format_vol_header(vol_str, sizeof(vol_str));
    ssd1309_fill_rect(g_oled, 0u, 0u, SSD1309_WIDTH, 10u, true);
    snprintf(line, sizeof(line), "%-13.13s %7s", left_13, vol_str);
    ssd1309_draw_str(g_oled, 1u, 1u, line, true);
}

static void render_home(void) {
    dfuni_runtime_config_t cfg;
    audio_engine_status_t  st;
    dfuni_driver_status_t  drv;
    siggen_config_t        sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_driver_status(&drv);
    audio_engine_get_siggen_config(&sg);
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg.target_dac_id);

    char hdr[20];
    char line[36];
    const char *badge = (cfg.source == DFUNI_SRC_SIGGEN) ? "GEN " : (st.rx_locked ? "LOCK" : "WAIT");
    snprintf(hdr, sizeof(hdr), "DFU %u/3 %s", (unsigned)(g_home_page + 1u), badge);
    render_header(hdr);

    if (g_home_page == 0u) {
        if (cfg.source == DFUNI_SRC_SIGGEN) {
            snprintf(line, sizeof(line), "GEN: %-16.16s", siggen_wave_short(sg.wave));
        } else {
            snprintf(line, sizeof(line), "IN : %-16.16s", input_name(cfg.source));
        }
        ssd1309_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "DAC: %-16.16s", d->oled_name);
        ssd1309_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "FLT: %-16.16s",
                 (cfg.osr_factor == 1u) ? dfuni_drv_filter_name(cfg.target_dac_id, cfg.internal_filter_idx)
                                        : filter_short(cfg.filter_mode));
        ssd1309_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "FS:%uk %ux %ub %-3s",
                 (unsigned)((cfg.sample_rate_hz / 1000u) & 0xFFu),
                 (unsigned)(cfg.osr_factor & 0xFu),
                 (unsigned)(cfg.output_bits & 0x3Fu),
                 dfuni_audio_name(cfg.audio_fmt));
        ssd1309_draw_str(g_oled, 0u, 42u, line, false);

        snprintf(line, sizeof(line), "%-4.4s %-3s %s%s",
                 drv.fallback_used ? "I>SP" : dfuni_ctrl_name(cfg.ctrl_bus),
                 drv.bus_ok ? "OK" : "ERR",
                 cfg.hw_vol_sync ? "HWV" : "DSP",
                 event_log_has_alert() ? " !" : "");
        ssd1309_draw_str(g_oled, 0u, 54u, line, false);
    } else if (g_home_page == 1u) {
        const char *tcxo_lbl = (st.clk_family == DSPMAX_CLK_FAMILY_44K) ? "22.58M" : "24.58M";
        snprintf(line, sizeof(line), "TCXO:%s %s", tcxo_lbl, st.ext_tcxo_detected ? "EXT" : "PLL");
        ssd1309_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "DMA:%lu/%u L:%.1fms",
                 (unsigned long)st.dma_rx_level, (unsigned)st.dma_rx_capacity, (double)st.latency_ms);
        ssd1309_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "%s:%+.0fppm CPU:%u%%",
                 (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC" : "VCXO",
                 (double)st.vcxo_trim_ppm, (unsigned)st.cpu_load_pct);
        ssd1309_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "UR:%lu OR:%lu A:%s",
                 (unsigned long)st.dma_rx_underruns, (unsigned long)st.dma_rx_overruns,
                 cfg.auto_fs ? "ON" : "OF");
        ssd1309_draw_str(g_oled, 0u, 42u, line, false);

        if (cfg.source == DFUNI_SRC_SIGGEN) {
            snprintf(line, sizeof(line), "SG:%.0fHz %.0fdB %s",
                     (double)sg.freq_hz, (double)sg.level_dbfs, siggen_ch_short(sg.channel));
        } else {
            snprintf(line, sizeof(line), "DPLL:%u SC:%u %s",
                     (unsigned)cfg.dpll_bandwidth, (unsigned)cfg.sound_color,
                     dfuni_mode_name(cfg.chip_mode));
        }
        ssd1309_draw_str(g_oled, 0u, 54u, line, false);
    } else {
        const uint32_t sys_hz    = clock_get_hz(clk_sys);
        const uint32_t qmi_div   = (qmi_hw->m[0].timing & QMI_M0_TIMING_CLKDIV_BITS) >> QMI_M0_TIMING_CLKDIV_LSB;
        const double   flash_mhz = (qmi_div > 0u) ? ((double)sys_hz / (double)qmi_div / 1e6) : 0.0;
        const uint32_t ram_kb    = (uint32_t)(((uintptr_t)__bss_end__ - (uintptr_t)SRAM_BASE) / 1024u);
        const uint32_t up_s      = to_ms_since_boot(get_absolute_time()) / 1000u;

        snprintf(line, sizeof(line), "SYS: %.1fMHz %s",
                 (double)sys_hz / 1e6, (sys_hz >= DSPMAX_SYS_CLOCK_HZ) ? "1.25V" : "1.20V");
        ssd1309_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "FLS: %.1fMHz (/%lu)", flash_mhz, (unsigned long)qmi_div);
        ssd1309_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "RAM: %lu / 520 KB", (unsigned long)ram_kb);
        ssd1309_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "CPU: %u%%  REL:%s", (unsigned)st.cpu_load_pct, st.relay_on ? "ON" : "OFF");
        ssd1309_draw_str(g_oled, 0u, 42u, line, false);

        snprintf(line, sizeof(line), "UP : %02lu:%02lu:%02lu",
                 (unsigned long)((up_s / 3600u) % 100u),
                 (unsigned long)((up_s / 60u) % 60u),
                 (unsigned long)(up_s % 60u));
        ssd1309_draw_str(g_oled, 0u, 54u, line, false);
    }
}

static void render_menu(void) {
    const uint8_t count = menu_item_count(g_state);
    if (g_cursor < g_scroll) {
        g_scroll = g_cursor;
    } else if (g_cursor >= (uint8_t)(g_scroll + OLED_VISIBLE_ROWS)) {
        g_scroll = (uint8_t)(g_cursor - OLED_VISIBLE_ROWS + 1u);
    }

    render_header(menu_title(g_state));

    for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
        const uint8_t idx = (uint8_t)(g_scroll + row);
        if (idx >= count) {
            break;
        }
        const uint8_t y   = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
        const bool    sel = (idx == g_cursor);
        char lbl[32];
        menu_item_label(g_state, idx, lbl, sizeof(lbl));
        if (sel) {
            ssd1309_fill_rect(g_oled, 0u, (uint8_t)(y - 1u), SSD1309_WIDTH, 9u, true);
        }
        ssd1309_draw_str(g_oled, 2u, y, lbl, sel);
    }
}

static void render_pinout(void) {
    dfuni_runtime_config_t cfg;
    dfuni_driver_status_t  drv;
    audio_engine_get_config(&cfg);
    audio_engine_get_driver_status(&drv);
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg.target_dac_id);
    char hdr[20];
    char line4[24];
    const char *rows[5] = { "", "", "", "", "" };

    if (g_state == MENU_STATE_TARGET_PINOUT && g_pinout_page == 0u) {
        const bool is_ad1955 = (strcmp(d->cli_name, "ad1955") == 0);
        const bool is_pcm179x_dual = (d->vendor == DFUNI_VENDOR_TI_BB) &&
                                     ((d->cap_flags & (DFUNI_CCAP_I2C | DFUNI_CCAP_SPI)) ==
                                      (DFUNI_CCAP_I2C | DFUNI_CCAP_SPI));
        if (is_ad1955) {
            snprintf(hdr, sizeof(hdr), "TGT 1/5:%s", d->oled_name);
            rows[0] = "GP6/14/15:DATA/BCK/WS";
            rows[1] = "GP13: MCLK OUT";
            rows[2] = "GP26:CCLK GP27:CDATA";
            rows[3] = "GP22:CLATCH_L 7:R";
            rows[4] = "AD1955 SPI1 16-bit";
            render_header(hdr);
            for (uint8_t r = 0u; r < 5u; ++r) {
                ssd1309_draw_str(g_oled, 0u, (uint8_t)(OLED_ROW_START_Y + r * OLED_ROW_PITCH_Y), rows[r], false);
            }
            return;
        }
        if (is_pcm179x_dual) {
            snprintf(hdr, sizeof(hdr), "TGT 1/5:%s", d->oled_name);
            rows[0] = "GP6/14/15:DATA/BCK/WS";
            rows[1] = "GP13: MCLK OUT";
            snprintf(line4, sizeof(line4), "I2C1 GP10/11 (0x%02X)", (unsigned)cfg.i2c_addr_7bit);
            rows[2] = line4;
            rows[3] = "SPI GP26/27 CS22/7";
            rows[4] = drv.fallback_used ? "Act: SPI-fb (I2C NACK)" :
                      (drv.active_ctrl_bus == DFUNI_CTRL_SPI) ? "Act: SPI-like (Mode0)" :
                                                                "Pref I2C -> SPI fb";
            render_header(hdr);
            for (uint8_t r = 0u; r < 5u; ++r) {
                ssd1309_draw_str(g_oled, 0u, (uint8_t)(OLED_ROW_START_Y + r * OLED_ROW_PITCH_Y), rows[r], false);
            }
            return;
        }
    }

    if (g_pinout_page == 0u) {
        snprintf(hdr, sizeof(hdr), "PIN 1/5:AUDIO");
        rows[0] = "P09 GP6 : DAC DATA";
        rows[1] = "P19 GP14: DAC BCK";
        rows[2] = "P20 GP15: DAC LRCK";
        rows[3] = "P17 GP13: MCLK OUT";
        rows[4] = d->oled_name;
    } else if (g_pinout_page == 1u) {
        snprintf(hdr, sizeof(hdr), "PIN 2/5:CTRL");
        rows[0] = "P14 GP10: I2C1 SDA";
        rows[1] = "P15 GP11: I2C1 SCL";
        rows[2] = "P31 GP26: SPI1 SCK";
        rows[3] = "P32 GP27: SPI1 MOSI";
        rows[4] = "P29:CS_L  P10:CS_R";
    } else if (g_pinout_page == 2u) {
        snprintf(hdr, sizeof(hdr), "PIN 3/5:IN");
        rows[0] = "P02 GP1 : I2S IN D";
        rows[1] = "P04 GP2 : I2S IN B";
        rows[2] = "P05 GP3 : I2S IN WS";
        rows[3] = "P07 GP5 : SPDIF IN";
        rows[4] = "P26 GP20: EXT MCLK";
    } else if (g_pinout_page == 3u) {
        snprintf(hdr, sizeof(hdr), "PIN 4/5:UI");
        rows[0] = "P11 GP8 : OLED SDA";
        rows[1] = "P12 GP9 : OLED SCL";
        rows[2] = "P24 GP18: ENC A";
        rows[3] = "P25 GP19: ENC B";
        rows[4] = "P27 GP21: ENC BTN";
    } else {
        snprintf(hdr, sizeof(hdr), "PIN 5/5:SYS");
        rows[0] = "P01 GP0 : TCXO44 OE";
        rows[1] = "P06 GP4 : TCXO48 OE";
        rows[2] = "P16 GP12: MUTE REL";
        rows[3] = "P21/22  : UART0";
        rows[4] = "P34 GP28: VOL POT";
    }

    render_header(hdr);
    for (uint8_t r = 0u; r < 5u; ++r) {
        ssd1309_draw_str(g_oled, 0u, (uint8_t)(OLED_ROW_START_Y + r * OLED_ROW_PITCH_Y), rows[r], false);
    }
}

static void render_events(void) {
    render_header("Event Log");
    const uint32_t n = event_log_count();
    if (n == 0u) {
        ssd1309_draw_str(g_oled, 2u, 26u, "(no events logged)", false);
        return;
    }
    for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
        const uint32_t idx = (uint32_t)g_scroll + row;
        event_entry_t e;
        if (!event_log_get_recent(idx, &e)) {
            break;
        }
        char line[24];
        event_log_format_short(&e, line, sizeof(line));
        const uint8_t y = (uint8_t)(OLED_ROW_START_Y + row * OLED_ROW_PITCH_Y);
        ssd1309_draw_str(g_oled, 2u, y, line, false);
    }
}

static void render_oled(void) {
    if (!g_oled || !g_oled->present) {
        return;
    }
    g_oled_dirty = false;
    ssd1309_clear(g_oled);
    if (g_state == MENU_STATE_IDLE) {
        render_home();
    } else if (g_state == MENU_STATE_PINOUT || g_state == MENU_STATE_TARGET_PINOUT) {
        render_pinout();
    } else if (g_state == MENU_STATE_EVENTS) {
        render_events();
    } else {
        render_menu();
    }
    (void)ssd1309_flush(g_oled);
}

/* ============================================================================
 * Flash Save / Factory Reset helpers
 * ============================================================================ */
static void do_save_config(void) {
    dfuni_runtime_config_t cfg;
    volume_pot_cal_t       cal;
    audio_engine_get_config(&cfg);
    if (g_vol_pot) {
        volume_pot_get_cal(g_vol_pot, &cal);
    } else {
        memset(&cal, 0, sizeof(cal));
        cal.min_raw = 40.0f;
        cal.max_raw = 4055.0f;
        cal.gamma   = 1.0f;
    }
    const bool prev_mute = cfg.muted;
    const bool guard_ok  = audio_engine_flash_guard(true);
    bool ok = false;
    if (guard_ok) {
        ok = config_store_save(&cfg, &cal);
    }
    (void)audio_engine_flash_guard(false);
    audio_engine_set_mute(prev_mute);
    event_log_push(ok ? EVT_INFO : EVT_ERR, EVT_CFG_SAVED, ok ? 0u : 1u);
    printf("Config save: %s\n", ok ? "OK (CRC32 verified)" : "FAILED");
}

static void do_factory_reset(void) {
    const bool guard_ok = audio_engine_flash_guard(true);
    bool ok = false;
    if (guard_ok) {
        ok = config_store_factory_reset();
    }
    (void)audio_engine_flash_guard(false);
    event_log_push(EVT_INFO, EVT_CFG_RESET, 0u);
    printf("Factory reset: %s (reboot to apply defaults)\n", ok ? "OK" : "FAILED");
}

/* ============================================================================
 * Menu Item Activation
 * ============================================================================ */
static void activate_item(uint8_t idx) {
    dfuni_runtime_config_t cfg;
    audio_engine_status_t  st;
    siggen_config_t        sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg.target_dac_id);

    const uint8_t count = menu_item_count(g_state);
    if (count == 0u || idx >= count) {
        return;
    }

    if (idx == (uint8_t)(count - 1u)) {
        switch (g_state) {
            case MENU_STATE_MAIN:          enter_menu(MENU_STATE_IDLE); break;
            case MENU_STATE_SRC_I2S:
            case MENU_STATE_SIGGEN:        enter_menu(MENU_STATE_SOURCE); break;
            case MENU_STATE_SIGGEN_WAVE:
            case MENU_STATE_SIGGEN_PARAMS: enter_menu(MENU_STATE_SIGGEN); break;
            case MENU_STATE_SAMPLERATE:    enter_menu(g_fs_return_state); break;
            case MENU_STATE_TARGET_VENDOR:
            case MENU_STATE_TARGET_OPTS:   enter_menu(MENU_STATE_TARGET); break;
            case MENU_STATE_TARGET_CHIP:   enter_menu(MENU_STATE_TARGET_VENDOR); break;
            case MENU_STATE_VOLUME:
            case MENU_STATE_FILTER:
            case MENU_STATE_OSR:
            case MENU_STATE_QUANT:         enter_menu(MENU_STATE_DSP); break;
            case MENU_STATE_CLOCKING:      enter_menu(MENU_STATE_SYSTEM); break;
            default:                       enter_menu(MENU_STATE_MAIN); break;
        }
        return;
    }

    switch (g_state) {
        case MENU_STATE_MAIN:
            if (idx == 0u) enter_menu(MENU_STATE_SOURCE);
            else if (idx == 1u) enter_menu(MENU_STATE_TARGET);
            else if (idx == 2u) enter_menu(MENU_STATE_DSP);
            else if (idx == 3u) enter_menu(MENU_STATE_SYSTEM);
            break;

        case MENU_STATE_SOURCE:
            if (idx == 0u) enter_menu(MENU_STATE_SRC_I2S);
            else if (idx == 1u) audio_engine_set_input(DFUNI_SRC_SPDIF);
            else if (idx == 2u) enter_menu(MENU_STATE_SIGGEN);
            break;

        case MENU_STATE_SRC_I2S:
            if (idx == 0u) audio_engine_set_input(DFUNI_SRC_I2S_SLAVE);
            else if (idx == 1u) audio_engine_set_auto_fs(!cfg.auto_fs);
            else if (idx == 2u) { g_fs_return_state = MENU_STATE_SRC_I2S; enter_menu(MENU_STATE_SAMPLERATE); }
            else if (idx == 3u) {
                uint32_t fi = 0u;
                for (uint32_t i = 0u; i < 5u; ++i) {
                    if (cfg.fifo_target_frames == k_fifo_opts[i]) { fi = i; break; }
                }
                (void)audio_engine_set_fifo_target(k_fifo_opts[(fi + 1u) % 5u]);
            }
            break;

        case MENU_STATE_SAMPLERATE:
            if (idx < 6u) audio_engine_set_sample_rate(k_sample_rates[idx]);
            else audio_engine_set_auto_fs(!cfg.auto_fs);
            break;

        case MENU_STATE_SIGGEN:
            if (idx == 0u) {
                const bool on = (cfg.source == DFUNI_SRC_SIGGEN && sg.wave != SIGGEN_WAVE_OFF);
                if (on) {
                    g_siggen_last_wave = sg.wave;
                    audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
                } else {
                    audio_engine_set_siggen_wave(g_siggen_last_wave);
                }
            } else if (idx == 1u) enter_menu(MENU_STATE_SIGGEN_WAVE);
            else if (idx == 2u) g_siggen_edit_mode = 1u;
            else if (idx == 3u) g_siggen_edit_mode = 2u;
            else if (idx == 4u) audio_engine_set_siggen_channel((siggen_channel_t)(((int)sg.channel + 1) % 4));
            else if (idx == 5u) enter_menu(MENU_STATE_SIGGEN_PARAMS);
            break;

        case MENU_STATE_SIGGEN_WAVE:
            g_siggen_last_wave = (siggen_wave_t)(idx + 1u);
            audio_engine_set_siggen_wave(g_siggen_last_wave);
            break;

        case MENU_STATE_SIGGEN_PARAMS:
            if (k_siggen_presets[idx].kind == 0u) audio_engine_set_siggen_freq(k_siggen_presets[idx].fval);
            else audio_engine_set_siggen_level_db(k_siggen_presets[idx].fval);
            if (cfg.source != DFUNI_SRC_SIGGEN) audio_engine_set_siggen_wave(g_siggen_last_wave);
            break;

        case MENU_STATE_TARGET:
            if (idx == 0u) enter_menu(MENU_STATE_TARGET_VENDOR);
            else if (idx == 1u) enter_menu(MENU_STATE_TARGET_OPTS);
            else if (idx == 2u) { g_pinout_page = 0u; enter_menu(MENU_STATE_TARGET_PINOUT); }
            break;

        case MENU_STATE_TARGET_VENDOR:
            g_selected_vendor = idx;
            enter_menu(MENU_STATE_TARGET_CHIP);
            break;

        case MENU_STATE_TARGET_CHIP: {
            const dfuni_dac_desc_t *c = nth_vendor_chip(g_selected_vendor, idx);
            (void)audio_engine_set_target_dac(c->id);
            break;
        }

        case MENU_STATE_TARGET_OPTS: {
            const uint8_t kind = target_opts_kind(d);
            if (kind == 1u) {
                switch (idx) {
                    case 0u:
                        for (uint8_t step = 1u; step <= 2u; ++step) {
                            const dfuni_ctrl_bus_t next = (dfuni_ctrl_bus_t)(((int)cfg.ctrl_bus + step) % 2);
                            if (dfuni_ctrl_allowed(d, next)) { (void)audio_engine_set_ctrl_bus(next); break; }
                        }
                        break;
                    case 1u:
                        for (uint8_t step = 1u; step <= 4u; ++step) {
                            const dfuni_audio_fmt_t next = (dfuni_audio_fmt_t)(((int)cfg.audio_fmt + step) % 4);
                            if (dfuni_audio_allowed(d, next)) { (void)audio_engine_set_audio_fmt(next); break; }
                        }
                        break;
                    case 2u:
                        for (uint8_t step = 1u; step <= 5u; ++step) {
                            const dfuni_chip_mode_t next = (dfuni_chip_mode_t)(((int)cfg.chip_mode + step) % 5);
                            if (dfuni_mode_allowed(d, next)) { (void)audio_engine_set_chip_mode(next); break; }
                        }
                        break;
                    case 3u:
                        if (d->int_filter_cnt > 0u) {
                            (void)audio_engine_set_internal_filter((uint8_t)((cfg.internal_filter_idx + 1u) % d->int_filter_cnt));
                        }
                        break;
                    case 4u:  audio_engine_set_ti_os_rate((uint8_t)((cfg.ti_os_rate + 1u) % 3u)); break;
                    case 5u:  audio_engine_set_phase_invert(!cfg.phase_invert); break;
                    case 6u:  audio_engine_set_deemphasis(!cfg.deemphasis_en); break;
                    case 7u:  audio_engine_set_ti_ats_rate((uint8_t)((cfg.ti_ats_rate + 1u) % 4u)); break;
                    case 8u:  audio_engine_set_ti_inzd_mute(!cfg.ti_inzd_mute); break;
                    case 9u:  audio_engine_set_ti_dfms_stereo(!cfg.ti_dfms_stereo); break;
                    case 10u: audio_engine_set_ti_pcmz_en(!cfg.ti_pcmz_en); break;
                    case 11u: audio_engine_set_ti_dz_mode((uint8_t)((cfg.ti_dz_mode + 1u) % 3u)); break;
                    case 12u: audio_engine_set_dac_power_down(!cfg.dac_power_down); break;
                    case 13u: {
                        const uint8_t next_addr = (uint8_t)(0x4Cu + ((cfg.i2c_addr_7bit - 0x4Cu + 1u) & 0x03u));
                        audio_engine_set_i2c_addr(next_addr);
                        break;
                    }
                    case 14u: audio_engine_set_mclk_out(!cfg.mclk_out_enabled); break;
                    case 15u: audio_engine_set_slew_limit(!cfg.slew_limit); break;
                    case 16u: (void)audio_engine_soft_reset_dac(); break;
                    case 17u: dfuni_ctrl_i2c_scan_uart(); break;
                    case 18u: (void)audio_engine_probe_dac(); break;
                    default: break;
                }
            } else if (kind == 3u) {
                switch (idx) {
                    case 1u:
                        for (uint8_t step = 1u; step <= 4u; ++step) {
                            const dfuni_audio_fmt_t next = (dfuni_audio_fmt_t)(((int)cfg.audio_fmt + step) % 4);
                            if (dfuni_audio_allowed(d, next)) { (void)audio_engine_set_audio_fmt(next); break; }
                        }
                        break;
                    case 2u:
                        for (uint8_t step = 1u; step <= 5u; ++step) {
                            const dfuni_chip_mode_t next = (dfuni_chip_mode_t)(((int)cfg.chip_mode + step) % 5);
                            if (dfuni_mode_allowed(d, next)) { (void)audio_engine_set_chip_mode(next); break; }
                        }
                        break;
                    case 3u:  audio_engine_set_ad1955_mclk_mode((uint8_t)((cfg.ad1955_mclk_mode + 1u) % 3u)); break;
                    case 4u:  audio_engine_set_deemphasis(!cfg.deemphasis_en); break;
                    case 5u:  audio_engine_set_ad1955_zflag_low(!cfg.ad1955_zflag_low); break;
                    case 6u:  audio_engine_set_ad1955_sacd_cfg((uint8_t)(cfg.ad1955_sacd_cfg ^ 0x20u)); break;
                    case 7u:  audio_engine_set_ad1955_sacd_cfg((uint8_t)(cfg.ad1955_sacd_cfg ^ 0x10u)); break;
                    case 8u: {
                        const uint8_t np = (uint8_t)((((cfg.ad1955_sacd_cfg >> 2) + 1u) & 0x03u) << 2);
                        audio_engine_set_ad1955_sacd_cfg((uint8_t)((cfg.ad1955_sacd_cfg & ~0x0Cu) | np));
                        break;
                    }
                    case 9u:  audio_engine_set_ad1955_sacd_cfg((uint8_t)(cfg.ad1955_sacd_cfg ^ 0x02u)); break;
                    case 10u: audio_engine_set_ad1955_sacd_cfg((uint8_t)(cfg.ad1955_sacd_cfg ^ 0x01u)); break;
                    case 11u: audio_engine_set_ad1955_sacd_cfg((uint8_t)(cfg.ad1955_sacd_cfg ^ 0x40u)); break;
                    case 12u: audio_engine_set_dac_power_down(!cfg.dac_power_down); break;
                    case 13u: audio_engine_set_phase_invert(!cfg.phase_invert); break;
                    case 14u: audio_engine_set_mclk_out(!cfg.mclk_out_enabled); break;
                    case 15u: audio_engine_set_slew_limit(!cfg.slew_limit); break;
                    case 16u: (void)audio_engine_soft_reset_dac(); break;
                    default: break;
                }
            } else if (kind == 4u) {
                switch (idx) {
                    case 0u:
                        for (uint8_t step = 1u; step <= 2u; ++step) {
                            const dfuni_ctrl_bus_t next = (dfuni_ctrl_bus_t)(((int)cfg.ctrl_bus + step) % 2);
                            if (dfuni_ctrl_allowed(d, next)) { (void)audio_engine_set_ctrl_bus(next); break; }
                        }
                        break;
                    case 1u:
                        for (uint8_t step = 1u; step <= 4u; ++step) {
                            const dfuni_audio_fmt_t next = (dfuni_audio_fmt_t)(((int)cfg.audio_fmt + step) % 4);
                            if (dfuni_audio_allowed(d, next)) { (void)audio_engine_set_audio_fmt(next); break; }
                        }
                        break;
                    case 2u:
                        for (uint8_t step = 1u; step <= 5u; ++step) {
                            const dfuni_chip_mode_t next = (dfuni_chip_mode_t)(((int)cfg.chip_mode + step) % 5);
                            if (dfuni_mode_allowed(d, next)) { (void)audio_engine_set_chip_mode(next); break; }
                        }
                        break;
                    case 3u:
                        if (d->int_filter_cnt > 0u) {
                            (void)audio_engine_set_internal_filter((uint8_t)((cfg.internal_filter_idx + 1u) % d->int_filter_cnt));
                        }
                        break;
                    case 4u:  audio_engine_set_deemphasis(!cfg.deemphasis_en); break;
                    case 5u:  audio_engine_set_ti_inzd_mute(!cfg.ti_inzd_mute); break;
                    case 6u:  audio_engine_set_dac_power_down(!cfg.dac_power_down); break;
                    case 7u:  audio_engine_set_phase_invert(!cfg.phase_invert); break;
                    case 8u: {
                        const uint8_t next_addr = (uint8_t)(0x4Cu + ((cfg.i2c_addr_7bit - 0x4Cu + 1u) & 0x03u));
                        audio_engine_set_i2c_addr(next_addr);
                        break;
                    }
                    case 9u:  audio_engine_set_mclk_out(!cfg.mclk_out_enabled); break;
                    case 10u: audio_engine_set_slew_limit(!cfg.slew_limit); break;
                    case 11u: (void)audio_engine_soft_reset_dac(); break;
                    case 12u: dfuni_ctrl_i2c_scan_uart(); break;
                    case 13u: (void)audio_engine_probe_dac(); break;
                    default: break;
                }
            } else {
                switch (idx) {
                    case 0u:
                        for (uint8_t step = 1u; step <= 2u; ++step) {
                            const dfuni_ctrl_bus_t next = (dfuni_ctrl_bus_t)(((int)cfg.ctrl_bus + step) % 2);
                            if (dfuni_ctrl_allowed(d, next)) { (void)audio_engine_set_ctrl_bus(next); break; }
                        }
                        break;
                    case 1u:
                        for (uint8_t step = 1u; step <= 4u; ++step) {
                            const dfuni_audio_fmt_t next = (dfuni_audio_fmt_t)(((int)cfg.audio_fmt + step) % 4);
                            if (dfuni_audio_allowed(d, next)) { (void)audio_engine_set_audio_fmt(next); break; }
                        }
                        break;
                    case 2u:
                        for (uint8_t step = 1u; step <= 5u; ++step) {
                            const dfuni_chip_mode_t next = (dfuni_chip_mode_t)(((int)cfg.chip_mode + step) % 5);
                            if (dfuni_mode_allowed(d, next)) { (void)audio_engine_set_chip_mode(next); break; }
                        }
                        break;
                    case 3u:
                        if (d->int_filter_cnt > 0u) {
                            (void)audio_engine_set_internal_filter((uint8_t)((cfg.internal_filter_idx + 1u) % d->int_filter_cnt));
                        }
                        break;
                    case 4u: audio_engine_set_dpll_bw((uint8_t)((cfg.dpll_bandwidth + 1u) % 16u)); break;
                    case 5u: audio_engine_set_sound_color((uint8_t)((cfg.sound_color + 1u) % 4u)); break;
                    case 6u: audio_engine_set_phase_invert(!cfg.phase_invert); break;
                    case 7u: audio_engine_set_deemphasis(!cfg.deemphasis_en); break;
                    case 8u: audio_engine_set_mclk_out(!cfg.mclk_out_enabled); break;
                    case 9u: audio_engine_set_slew_limit(!cfg.slew_limit); break;
                    case 10u: dfuni_ctrl_i2c_scan_uart(); break;
                    case 11u: (void)audio_engine_probe_dac(); break;
                    default: break;
                }
            }
            break;
        }

        case MENU_STATE_DSP:
            if (idx == 0u) enter_menu(MENU_STATE_VOLUME);
            else if (idx == 1u) enter_menu(MENU_STATE_FILTER);
            else if (idx == 2u) enter_menu(MENU_STATE_OSR);
            else if (idx == 3u) enter_menu(MENU_STATE_QUANT);
            break;

        case MENU_STATE_VOLUME:
            switch (idx) {
                case 0u: g_vol_edit_mode = true; break;
                case 1u: audio_engine_set_mute(!st.muted); break;
                case 2u:
                    if (!g_vol_dim_active) {
                        g_vol_dim_prev_step = cfg.volume_step;
                        g_vol_dim_active    = true;
                        audio_engine_set_volume_step(DSPMAX_VOL_DIM_STEP);
                    } else {
                        g_vol_dim_active = false;
                        audio_engine_set_volume_step(g_vol_dim_prev_step);
                    }
                    break;
                case 3u: audio_engine_set_hw_vol_sync(!cfg.hw_vol_sync); break;
                case 4u:
                    audio_engine_set_vol_pot_enabled(!cfg.vol_pot_enabled);
                    if (g_vol_pot) volume_pot_set_enabled(g_vol_pot, !cfg.vol_pot_enabled);
                    break;
                case 5u: audio_engine_set_vol_curve((dspmax_vol_curve_t)(((int)cfg.vol_curve + 1) % 3)); break;
                case 6u: {
                    const dspmax_pot_flt_t next = (dspmax_pot_flt_t)(((int)cfg.vol_pot_filter + 1) % 3);
                    audio_engine_set_vol_pot_filter(next);
                    if (g_vol_pot) volume_pot_set_filter_mode(g_vol_pot, (uint8_t)next);
                    break;
                }
                case 7u: {
                    uint8_t ri = 0u;
                    for (uint8_t i = 0u; i < 3u; ++i) if (cfg.vol_ramp_ms == k_ramp_opts[i]) ri = i;
                    (void)audio_engine_set_vol_ramp_ms(k_ramp_opts[(ri + 1u) % 3u]);
                    break;
                }
                default: break;
            }
            break;

        case MENU_STATE_FILTER:
            audio_engine_set_filter(filter_profiles[idx].id);
            break;

        case MENU_STATE_OSR:
            (void)audio_engine_set_osr(k_osr_factors[idx]);
            break;

        case MENU_STATE_QUANT:
            if (idx < 4u) (void)audio_engine_set_output_bits(k_word_bits[idx]);
            else if (idx == 4u) audio_engine_set_dither(!cfg.dither_enabled);
            else if (idx == 5u) audio_engine_set_shaper_order(0u);
            else if (idx == 6u) audio_engine_set_shaper_order(1u);
            else if (idx == 7u) audio_engine_set_shaper_order(2u);
            else if (idx == 8u) audio_engine_set_mute(!st.muted);
            break;

        case MENU_STATE_SYSTEM:
            if (idx == 0u) enter_menu(MENU_STATE_CLOCKING);
            else if (idx == 1u) { g_pinout_page = 0u; enter_menu(MENU_STATE_PINOUT); }
            else if (idx == 2u) { event_log_clear_alert(); enter_menu(MENU_STATE_EVENTS); }
            else if (idx == 3u) do_save_config();
            else if (idx == 4u) do_factory_reset();
            else if (idx == 5u) perf_diag_print_uart();
            break;

        case MENU_STATE_CLOCKING:
            switch (idx) {
                case 0u: audio_engine_set_clk_source((dspmax_clk_source_t)(((int)cfg.clk_source + 1) % 3)); break;
                case 1u: audio_engine_set_clk_mode((cfg.clk_mode == DSPMAX_CLK_ASYNC_VCXO) ? DSPMAX_CLK_SYNC_SLAVE : DSPMAX_CLK_ASYNC_VCXO); break;
                case 2u: audio_engine_set_vcxo_bw((dspmax_vcxo_bw_t)(((int)cfg.vcxo_bw + 1) % 3)); break;
                case 3u: {
                    uint32_t fi = 0u;
                    for (uint32_t i = 0u; i < 5u; ++i) if (cfg.fifo_target_frames == k_fifo_opts[i]) fi = i;
                    (void)audio_engine_set_fifo_target(k_fifo_opts[(fi + 1u) % 5u]);
                    break;
                }
                case 4u: audio_engine_set_mclk_out(!cfg.mclk_out_enabled); break;
                case 5u: audio_engine_set_auto_fs(!cfg.auto_fs); break;
                case 6u: (void)audio_engine_rescan_tcxo(); break;
                default: break;
            }
            break;

        default:
            break;
    }

    g_oled_dirty = true;
}

/* ============================================================================
 * Encoder & UART Handlers
 * ============================================================================ */
static void handle_encoder_event(rotary_event_t ev) {
    if (ev == ENC_EVENT_NONE) {
        return;
    }

    if (g_state == MENU_STATE_IDLE) {
        if (ev == ENC_EVENT_CW) g_home_page = (uint8_t)((g_home_page + 1u) % 3u);
        else if (ev == ENC_EVENT_CCW) g_home_page = (g_home_page == 0u) ? 2u : (uint8_t)(g_home_page - 1u);
        else if (ev == ENC_EVENT_PRESS_SHORT) enter_menu(MENU_STATE_MAIN);
        else if (ev == ENC_EVENT_PRESS_LONG) {
            audio_engine_status_t st;
            audio_engine_get_status(&st);
            audio_engine_set_mute(!st.muted);
        }
        g_oled_dirty = true;
        return;
    }

    if (g_state == MENU_STATE_PINOUT || g_state == MENU_STATE_TARGET_PINOUT) {
        if (ev == ENC_EVENT_CW) g_pinout_page = (uint8_t)((g_pinout_page + 1u) % 5u);
        else if (ev == ENC_EVENT_CCW) g_pinout_page = (g_pinout_page == 0u) ? 4u : (uint8_t)(g_pinout_page - 1u);
        else enter_menu((g_state == MENU_STATE_TARGET_PINOUT) ? MENU_STATE_TARGET : MENU_STATE_SYSTEM);
        g_oled_dirty = true;
        return;
    }

    if (g_state == MENU_STATE_EVENTS) {
        const uint32_t n = event_log_count();
        if (ev == ENC_EVENT_CW && (g_scroll + OLED_VISIBLE_ROWS) < n) g_scroll++;
        else if (ev == ENC_EVENT_CCW && g_scroll > 0u) g_scroll--;
        else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) enter_menu(MENU_STATE_SYSTEM);
        g_oled_dirty = true;
        return;
    }

    if (g_vol_edit_mode) {
        if (ev == ENC_EVENT_CW) audio_engine_adjust_volume(1);
        else if (ev == ENC_EVENT_CCW) audio_engine_adjust_volume(-1);
        else g_vol_edit_mode = false;
        g_oled_dirty = true;
        return;
    }

    if (g_siggen_edit_mode != 0u) {
        siggen_config_t sg;
        audio_engine_get_siggen_config(&sg);
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            const float dir = (ev == ENC_EVENT_CW) ? 1.0f : -1.0f;
            if (g_siggen_edit_mode == 1u) {
                const float step = (sg.freq_hz < 200.0f) ? 10.0f : (sg.freq_hz < 1000.0f) ? 50.0f : 500.0f;
                float nf = sg.freq_hz + dir * step;
                if (nf < 20.0f) nf = 20.0f;
                if (nf > 20000.0f) nf = 20000.0f;
                audio_engine_set_siggen_freq(nf);
            } else {
                float nl = sg.level_dbfs + dir * 1.0f;
                if (nl < -90.0f) nl = -90.0f;
                if (nl > 0.0f) nl = 0.0f;
                audio_engine_set_siggen_level_db(nl);
            }
        } else {
            g_siggen_edit_mode = 0u;
        }
        g_oled_dirty = true;
        return;
    }

    const uint8_t count = menu_item_count(g_state);
    if (ev == ENC_EVENT_CW && count > 0u) {
        g_cursor = (uint8_t)((g_cursor + 1u) % count);
    } else if (ev == ENC_EVENT_CCW && count > 0u) {
        g_cursor = (uint8_t)((g_cursor + count - 1u) % count);
    } else if (ev == ENC_EVENT_PRESS_SHORT) {
        activate_item(g_cursor);
    } else if (ev == ENC_EVENT_PRESS_LONG) {
        activate_item((uint8_t)(count - 1u));
    }
    g_oled_dirty = true;
}

static void handle_uart_cmd(const uart_cmd_t *cmd) {
    switch (cmd->id) {
        case UART_CMD_HELP:           uart_parser_print_help(); break;
        case UART_CMD_MENU:           enter_menu(MENU_STATE_MAIN); print_uart_menu(); break;
        case UART_CMD_BACK:           if (g_state != MENU_STATE_IDLE) { activate_item((uint8_t)(menu_item_count(g_state) - 1u)); print_uart_menu(); } break;
        case UART_CMD_EXIT:           enter_menu(MENU_STATE_IDLE); break;
        case UART_CMD_STATUS:         print_uart_status(); break;
        case UART_CMD_PINOUT:         print_uart_pinout(); break;
        case UART_CMD_PERF:           perf_diag_print_uart(); break;
        case UART_CMD_PERF_RESET:     perf_diag_reset(); printf("Perf counters reset.\n"); break;
        case UART_CMD_LOG:
            if (cmd->arg.flag) { event_log_clear_all(); printf("Event log cleared.\n"); }
            else { event_log_clear_alert(); event_log_print_uart(); }
            break;
        case UART_CMD_SAVE_CFG:       do_save_config(); break;
        case UART_CMD_FACTORY_RESET:  do_factory_reset(); break;
        case UART_CMD_MENU_DIGIT:
            if (g_state != MENU_STATE_IDLE && menu_item_count(g_state) > 0u) {
                const uint8_t count = menu_item_count(g_state);
                const uint8_t idx = (cmd->arg.digit == 0u) ? (uint8_t)(count - 1u) : (uint8_t)(cmd->arg.digit - 1u);
                if (idx < count) { g_cursor = idx; activate_item(idx); print_uart_menu(); }
            }
            break;
        case UART_CMD_TARGET_LIST:
            for (uint32_t i = 0u; i < DFUNI_DAC_COUNT; ++i) {
                const dfuni_dac_desc_t *d = &g_dfuni_dacs[i];
                if (cmd->arg.u8_val != 0xFFu && d->vendor != cmd->arg.u8_val) continue;
                printf("  %-10s %-14s -%udB %s%s\n", d->cli_name, g_dfuni_vendor_names[d->vendor],
                       (unsigned)d->thdn_neg_db,
                       (d->cap_flags & DFUNI_CCAP_I2C) ? "I2C " : "",
                       (d->cap_flags & DFUNI_CCAP_SPI) ? "SPI"  : "");
            }
            break;
        case UART_CMD_TARGET_SET_CHIP: (void)audio_engine_set_target_dac(cmd->arg.target_id); print_uart_status(); break;
        case UART_CMD_SET_CTRL_BUS:    (void)audio_engine_set_ctrl_bus(cmd->arg.ctrl_bus); print_uart_status(); break;
        case UART_CMD_SET_AUDIO_FMT:   (void)audio_engine_set_audio_fmt(cmd->arg.audio_fmt); print_uart_status(); break;
        case UART_CMD_SET_CHIP_MODE:   (void)audio_engine_set_chip_mode(cmd->arg.chip_mode); print_uart_status(); break;
        case UART_CMD_SET_INT_FILTER:  (void)audio_engine_set_internal_filter(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_DPLL:        audio_engine_set_dpll_bw(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_SC:          audio_engine_set_sound_color(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_THD:         audio_engine_set_thd_comp(cmd->arg.thd.c2, cmd->arg.thd.c3); print_uart_status(); break;
        case UART_CMD_SET_PHASE:       audio_engine_set_phase_invert(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_DEEMP:       audio_engine_set_deemphasis(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_DAC_PWRDN:   audio_engine_set_dac_power_down(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_I2C_ADDR:    audio_engine_set_i2c_addr(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_TI_OS:       audio_engine_set_ti_os_rate(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_TI_ATS:      audio_engine_set_ti_ats_rate(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_TI_INZD:     audio_engine_set_ti_inzd_mute(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_TI_DFMS:     audio_engine_set_ti_dfms_stereo(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_TI_PCMZ:     audio_engine_set_ti_pcmz_en(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_TI_DZ:       audio_engine_set_ti_dz_mode(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_AD_MCLK:     audio_engine_set_ad1955_mclk_mode(cmd->arg.u8_val); print_uart_status(); break;
        case UART_CMD_SET_AD_ZFLAG:    audio_engine_set_ad1955_zflag_low(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_AD_SACD: {
            dfuni_runtime_config_t cur;
            audio_engine_get_config(&cur);
            const uint8_t next = (uint8_t)((cur.ad1955_sacd_cfg & ~cmd->arg.sacd.mask) |
                                           (cmd->arg.sacd.val & cmd->arg.sacd.mask));
            audio_engine_set_ad1955_sacd_cfg(next);
            print_uart_status();
            break;
        }
        case UART_CMD_SOFT_RESET_DAC:  (void)audio_engine_soft_reset_dac(); print_uart_status(); break;
        case UART_CMD_PROBE_DAC:       (void)audio_engine_probe_dac(); print_uart_status(); break;
        case UART_CMD_APPLY_DAC:       (void)audio_engine_reapply_dac(); print_uart_status(); break;
        case UART_CMD_I2C_SCAN:        dfuni_ctrl_i2c_scan_uart(); break;
        case UART_CMD_SET_INPUT:       audio_engine_set_input(cmd->arg.input_src); print_uart_status(); break;
        case UART_CMD_SET_FILTER:      audio_engine_set_filter(cmd->arg.filter_mode); print_uart_status(); break;
        case UART_CMD_SET_OSR:         if (!audio_engine_set_osr(cmd->arg.osr)) printf("ERR: OSR unsupported\n"); else print_uart_status(); break;
        case UART_CMD_SET_BITS:        (void)audio_engine_set_output_bits(cmd->arg.bits); print_uart_status(); break;
        case UART_CMD_SET_DITHER:      audio_engine_set_dither(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_SHAPER:      audio_engine_set_shaper_order(cmd->arg.shaper); print_uart_status(); break;
        case UART_CMD_SET_SLEW:        audio_engine_set_slew_limit(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_FS:          audio_engine_set_sample_rate(cmd->arg.fs_hz); print_uart_status(); break;
        case UART_CMD_SET_AUTO_FS:     audio_engine_set_auto_fs(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_CLK_MODE:    audio_engine_set_clk_mode(cmd->arg.clk_mode); print_uart_status(); break;
        case UART_CMD_SET_CLK_SOURCE:  audio_engine_set_clk_source(cmd->arg.clk_source); print_uart_status(); break;
        case UART_CMD_SET_VCXO_BW:     audio_engine_set_vcxo_bw(cmd->arg.vcxo_bw); print_uart_status(); break;
        case UART_CMD_SET_MCLK_OUT:    audio_engine_set_mclk_out(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_FIFO_TARGET: (void)audio_engine_set_fifo_target(cmd->arg.fifo_frames); print_uart_status(); break;
        case UART_CMD_TCXO_RESCAN:     (void)audio_engine_rescan_tcxo(); print_uart_status(); break;
        case UART_CMD_SET_VOL_STEP:    audio_engine_set_volume_step(cmd->arg.vol_step); break;
        case UART_CMD_SET_VOL_DB:      audio_engine_set_volume_db(cmd->arg.fval); break;
        case UART_CMD_SET_VOL_CURVE:   audio_engine_set_vol_curve(cmd->arg.vol_curve); break;
        case UART_CMD_SET_VOL_POT:     audio_engine_set_vol_pot_enabled(cmd->arg.flag); if (g_vol_pot) volume_pot_set_enabled(g_vol_pot, cmd->arg.flag); break;
        case UART_CMD_SET_VOL_FILTER:  audio_engine_set_vol_pot_filter(cmd->arg.pot_filter); if (g_vol_pot) volume_pot_set_filter_mode(g_vol_pot, (uint8_t)cmd->arg.pot_filter); break;
        case UART_CMD_SET_VOL_RAMP:    (void)audio_engine_set_vol_ramp_ms(cmd->arg.vol_ramp_ms); break;
        case UART_CMD_SET_HW_VOL_SYNC: audio_engine_set_hw_vol_sync(cmd->arg.flag); print_uart_status(); break;
        case UART_CMD_SET_MUTE:        audio_engine_set_mute(cmd->arg.flag); break;
        case UART_CMD_SET_DIAG:        g_diag_enabled = cmd->arg.flag; printf("Diag: %s\n", g_diag_enabled ? "ON" : "OFF"); break;
        case UART_CMD_GEN_WAVE:        if (cmd->arg.gen_wave != SIGGEN_WAVE_OFF) g_siggen_last_wave = cmd->arg.gen_wave; audio_engine_set_siggen_wave(cmd->arg.gen_wave); break;
        case UART_CMD_GEN_FREQ:        audio_engine_set_siggen_freq(cmd->arg.fval); break;
        case UART_CMD_GEN_LEVEL:       audio_engine_set_siggen_level_db(cmd->arg.fval); break;
        case UART_CMD_GEN_CH:          audio_engine_set_siggen_channel(cmd->arg.gen_ch); break;
        case UART_CMD_POT_CAL:
            if (!g_vol_pot) break;
            if (cmd->arg.pot_op == 0u) {
                volume_pot_cal_t cal;
                volume_pot_get_cal(g_vol_pot, &cal);
                printf("Pot: min=%.0f max=%.0f gamma=%.2f step=%u%%\n",
                       (double)cal.min_raw, (double)cal.max_raw, (double)cal.gamma,
                       (unsigned)volume_pot_get_step(g_vol_pot));
            } else if (cmd->arg.pot_op == 1u) printf("Cal min: %s\n", volume_pot_cal_min(g_vol_pot) ? "OK" : "ERR");
            else if (cmd->arg.pot_op == 2u) printf("Cal max: %s\n", volume_pot_cal_max(g_vol_pot) ? "OK" : "ERR");
            else if (cmd->arg.pot_op == 3u) printf("Cal mid: %s\n", volume_pot_cal_mid(g_vol_pot) ? "OK" : "ERR");
            else { volume_pot_cal_reset(g_vol_pot); printf("Cal reset OK\n"); }
            break;
        case UART_CMD_UNKNOWN:
            printf("Unknown command '%s'. Type 'help'.\n", cmd->raw_line);
            break;
        default:
            break;
    }
    g_oled_dirty = true;
}

void ui_menu_init(ssd1309_t *oled, rotary_encoder_t *enc,
                  volume_pot_t *vol_pot, uart_parser_t *uart) {
    g_oled              = oled;
    g_enc               = enc;
    g_vol_pot           = vol_pot;
    g_uart              = uart;
    g_state             = MENU_STATE_IDLE;
    g_oled_dirty        = true;
    g_ui_initialized    = true;
    g_next_oled_refresh = make_timeout_time_ms(200);
    g_next_uart_diag    = make_timeout_time_ms(1000);
    render_oled();
}

void ui_menu_poll(void) {
    if (!g_ui_initialized) {
        return;
    }

    if (g_enc) {
        handle_encoder_event(rotary_encoder_poll(g_enc));
    }

    if (g_vol_pot) {
        uint8_t step = 0u;
        if (volume_pot_poll(g_vol_pot, &step)) {
            audio_engine_set_volume_step(step);
            g_oled_dirty = true;
        }
    }

    if (g_uart) {
        uart_cmd_t cmd;
        if (uart_parser_poll(g_uart, &cmd)) {
            handle_uart_cmd(&cmd);
        }
    }

    if (g_oled_dirty || time_reached(g_next_oled_refresh)) {
        g_next_oled_refresh = make_timeout_time_ms(200);
        render_oled();
    }

    if (g_diag_enabled && time_reached(g_next_uart_diag)) {
        g_next_uart_diag = make_timeout_time_ms(1000);
        audio_engine_status_t st;
        audio_engine_get_status(&st);
        printf("[DIAG] FIFO=%lu/%u UR=%lu OR=%lu VCXO=%+.1fppm CPU=%u%% REL=%s\n",
               (unsigned long)st.dma_rx_level, (unsigned)st.dma_rx_capacity,
               (unsigned long)st.dma_rx_underruns, (unsigned long)st.dma_rx_overruns,
               (double)st.vcxo_trim_ppm, (unsigned)st.cpu_load_pct,
               st.relay_on ? "ON" : "OFF");
    }
}
