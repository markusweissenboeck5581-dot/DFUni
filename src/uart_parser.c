/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "uart_parser.h"
#include "filter_profiles.h"
#include "dfuni_dac_catalog.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "pico/stdlib.h"

void uart_parser_init(uart_parser_t *parser) {
    if (!parser) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
}

void uart_parser_print_help(void) {
    printf("\n=== DFUni CLI (115200 8N1) ===\n");
    printf("  General : help | menu | back | exit | 0..9 | status | perf [reset] | pinout\n");
    printf("  System  : log [clear] | save | factory | diag <on|off>\n");
    printf("  Target  : list [vendor] | target <chip> | ctrl <i2c|spi> | audio <i2s|lj|rj|dsd>\n");
    printf("            mode <stereo|mono|dfb|nos|flt> | intflt <idx> | dpll <0..15> | sc <0..3>\n");
    printf("            thd <c2> <c3> | phase <norm|inv> | deemp <on|off> | probe | apply | scan\n");
    printf("  PCM179x : osrate <64|128|32> | ats <1|2|4|8> | inzd <on|off> | dfms <on|off>\n");
    printf("            pcmz <on|off> | dz <off|even|96h> | pwrdn <on|off> | i2caddr <hex> | softreset\n");
    printf("  AD1955  : mclkmode <256|512|768> | zflag <hi|lo> | pwrdn <on|off> | softreset\n");
    printf("            sacd <rate 64|128 | mode norm|phase | ph 0..3 | inv on|off | clk rise|fall | role slave|mst>\n");
    printf("  Source  : input <i2s|spdif|siggen> | fs <44100..192000 | auto on|off>\n");
    printf("  DSP     : filter <sharp|slow|apodizing|min_sharp|min_slow|low_disp|super_slow>\n");
    printf("            osr <1|2|4|8> | bits <16|18|20|24> | dither <on|off> | shaper <0|1|2>\n");
    printf("            slew <off|lim>\n");
    printf("  Clock   : clk <async|sync | src auto|int|ext | bw slow|normal|fast | mclk on|off>\n");
    printf("            clk <fifo 64|128|256|1024|2048 | rescan>\n");
    printf("  Volume  : vol <0..100|max|dim|mute|-XXdB | curve perc|log|lin | pot on|off>\n");
    printf("            vol <filter steep|med|off | ramp 12|25|50 | hw on|off> | mute <on|off>\n");
    printf("            pot <status|cal min|max|mid|reset>\n");
    printf("  SigGen  : gen <off|sine|sweep|white|impulse|square|imd|jtest>\n");
    printf("            gen <freq Hz | level dBFS | ch both|left|right|invert>\n\n");
}

static bool parse_on_off(const char *s, bool *out) {
    if (!s) return false;
    if (strcmp(s, "on") == 0 || strcmp(s, "1") == 0 || strcmp(s, "true") == 0) {
        *out = true;
        return true;
    }
    if (strcmp(s, "off") == 0 || strcmp(s, "0") == 0 || strcmp(s, "false") == 0) {
        *out = false;
        return true;
    }
    return false;
}

static bool parse_line(char *raw, uart_cmd_t *cmd) {
    memset(cmd, 0, sizeof(*cmd));
    snprintf(cmd->raw_line, sizeof(cmd->raw_line), "%s", raw);
    for (char *p = raw; *p != '\0'; ++p) {
        *p = (char)tolower((unsigned char)*p);
    }

    char *t1 = strtok(raw, " \t");
    char *t2 = strtok(NULL, " \t");
    char *t3 = strtok(NULL, " \t");
    if (!t1) {
        return false;
    }

    /* Interactive menu digit */
    if (strlen(t1) == 1u && t1[0] >= '0' && t1[0] <= '9' && !t2) {
        cmd->id = UART_CMD_MENU_DIGIT;
        cmd->arg.digit = (uint8_t)(t1[0] - '0');
        return true;
    }

    if (strcmp(t1, "help") == 0 || strcmp(t1, "?") == 0) { cmd->id = UART_CMD_HELP; return true; }
    if (strcmp(t1, "menu") == 0) { cmd->id = UART_CMD_MENU; return true; }
    if (strcmp(t1, "back") == 0) { cmd->id = UART_CMD_BACK; return true; }
    if (strcmp(t1, "exit") == 0 || strcmp(t1, "quit") == 0) { cmd->id = UART_CMD_EXIT; return true; }
    if (strcmp(t1, "status") == 0) { cmd->id = UART_CMD_STATUS; return true; }
    if (strcmp(t1, "pinout") == 0 || strcmp(t1, "pins") == 0 || strcmp(t1, "gpio") == 0) {
        cmd->id = UART_CMD_PINOUT;
        return true;
    }
    if (strcmp(t1, "perf") == 0) {
        cmd->id = (t2 && strcmp(t2, "reset") == 0) ? UART_CMD_PERF_RESET : UART_CMD_PERF;
        return true;
    }
    if (strcmp(t1, "log") == 0 || strcmp(t1, "events") == 0) {
        cmd->id = UART_CMD_LOG;
        cmd->arg.flag = (t2 && strcmp(t2, "clear") == 0);
        return true;
    }
    if (strcmp(t1, "save") == 0) { cmd->id = UART_CMD_SAVE_CFG; return true; }
    if (strcmp(t1, "factory") == 0) { cmd->id = UART_CMD_FACTORY_RESET; return true; }
    if (strcmp(t1, "probe") == 0) { cmd->id = UART_CMD_PROBE_DAC; return true; }
    if (strcmp(t1, "apply") == 0) { cmd->id = UART_CMD_APPLY_DAC; return true; }
    if (strcmp(t1, "scan") == 0) { cmd->id = UART_CMD_I2C_SCAN; return true; }

    if (strcmp(t1, "list") == 0) {
        cmd->id = UART_CMD_TARGET_LIST;
        cmd->arg.u8_val = 0xFFu;
        if (t2) {
            if (strstr(t2, "cirrus") || strstr(t2, "crystal")) cmd->arg.u8_val = DFUNI_VENDOR_CIRRUS_CRYSTAL;
            else if (strstr(t2, "akm"))      cmd->arg.u8_val = DFUNI_VENDOR_AKM;
            else if (strstr(t2, "ess"))      cmd->arg.u8_val = DFUNI_VENDOR_ESS;
            else if (strstr(t2, "ti") || strstr(t2, "bb") || strstr(t2, "burr")) cmd->arg.u8_val = DFUNI_VENDOR_TI_BB;
            else if (strstr(t2, "analog") || strcmp(t2, "ad") == 0) cmd->arg.u8_val = DFUNI_VENDOR_ANALOG_DEV;
            else if (strstr(t2, "wolfson"))  cmd->arg.u8_val = DFUNI_VENDOR_WOLFSON;
            else if (strstr(t2, "rohm"))     cmd->arg.u8_val = DFUNI_VENDOR_ROHM;
        }
        return true;
    }

    if (strcmp(t1, "target") == 0 && t2) {
        if (strcmp(t2, "list") == 0) {
            cmd->id = UART_CMD_TARGET_LIST;
            cmd->arg.u8_val = 0xFFu;
            return true;
        }
        const dfuni_dac_desc_t *d = dfuni_dac_find_by_cli(t2);
        if (d) {
            cmd->id = UART_CMD_TARGET_SET_CHIP;
            cmd->arg.target_id = d->id;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "ctrl") == 0 && t2) {
        cmd->id = UART_CMD_SET_CTRL_BUS;
        if (strcmp(t2, "i2c") == 0 || strcmp(t2, "i2c1") == 0) cmd->arg.ctrl_bus = DFUNI_CTRL_I2C;
        else if (strcmp(t2, "spi") == 0 || strcmp(t2, "spi1") == 0) cmd->arg.ctrl_bus = DFUNI_CTRL_SPI;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "audio") == 0 && t2) {
        cmd->id = UART_CMD_SET_AUDIO_FMT;
        if (strcmp(t2, "i2s") == 0) cmd->arg.audio_fmt = DFUNI_AUDIO_I2S;
        else if (strcmp(t2, "lj") == 0) cmd->arg.audio_fmt = DFUNI_AUDIO_LJ;
        else if (strcmp(t2, "rj") == 0) cmd->arg.audio_fmt = DFUNI_AUDIO_RJ;
        else if (strcmp(t2, "dsd") == 0) cmd->arg.audio_fmt = DFUNI_AUDIO_DSD;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "mode") == 0 && t2) {
        cmd->id = UART_CMD_SET_CHIP_MODE;
        if (strcmp(t2, "stereo") == 0) cmd->arg.chip_mode = DFUNI_MODE_STEREO;
        else if (strcmp(t2, "mono") == 0 || strcmp(t2, "dual") == 0) cmd->arg.chip_mode = DFUNI_MODE_DUAL_MONO;
        else if (strcmp(t2, "dfb") == 0) cmd->arg.chip_mode = DFUNI_MODE_DF_BYPASS;
        else if (strcmp(t2, "nos") == 0) cmd->arg.chip_mode = DFUNI_MODE_DIRECT_NOS;
        else if (strcmp(t2, "flt") == 0) cmd->arg.chip_mode = DFUNI_MODE_HW_FILTER;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "intflt") == 0 && t2) {
        long v = strtol(t2, NULL, 10);
        if (v < 0) v = 0;
        if (v > 15) v = 15;
        cmd->id = UART_CMD_SET_INT_FILTER;
        cmd->arg.u8_val = (uint8_t)v;
        return true;
    }

    if (strcmp(t1, "dpll") == 0 && t2) {
        long v = strtol(t2, NULL, 10);
        if (v < 0) v = 0;
        if (v > 15) v = 15;
        cmd->id = UART_CMD_SET_DPLL;
        cmd->arg.u8_val = (uint8_t)v;
        return true;
    }

    if (strcmp(t1, "sc") == 0 && t2) {
        long v = strtol(t2, NULL, 10);
        if (v < 0) v = 0;
        if (v > 3) v = 3;
        cmd->id = UART_CMD_SET_SC;
        cmd->arg.u8_val = (uint8_t)v;
        return true;
    }

    if (strcmp(t1, "thd") == 0 && t2 && t3) {
        cmd->id = UART_CMD_SET_THD;
        cmd->arg.thd.c2 = (int16_t)strtol(t2, NULL, 10);
        cmd->arg.thd.c3 = (int16_t)strtol(t3, NULL, 10);
        return true;
    }

    if (strcmp(t1, "phase") == 0 && t2) {
        cmd->id = UART_CMD_SET_PHASE;
        cmd->arg.flag = (strcmp(t2, "inv") == 0 || strcmp(t2, "1") == 0);
        return true;
    }

    if (strcmp(t1, "deemp") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_DEEMP;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "softreset") == 0) {
        cmd->id = UART_CMD_SOFT_RESET_DAC;
        return true;
    }

    if (strcmp(t1, "pwrdn") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_DAC_PWRDN;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "i2caddr") == 0 && t2) {
        long addr = strtol(t2, NULL, 16);
        if (addr >= 0x08L && addr <= 0x77L) {
            cmd->id = UART_CMD_SET_I2C_ADDR;
            cmd->arg.u8_val = (uint8_t)addr;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "osrate") == 0 && t2) {
        cmd->id = UART_CMD_SET_TI_OS;
        if (strcmp(t2, "64") == 0) cmd->arg.u8_val = 0u;
        else if (strcmp(t2, "128") == 0) cmd->arg.u8_val = 1u;
        else if (strcmp(t2, "32") == 0) cmd->arg.u8_val = 2u;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "ats") == 0 && t2) {
        cmd->id = UART_CMD_SET_TI_ATS;
        if (strcmp(t2, "1") == 0) cmd->arg.u8_val = 0u;
        else if (strcmp(t2, "2") == 0) cmd->arg.u8_val = 1u;
        else if (strcmp(t2, "4") == 0) cmd->arg.u8_val = 2u;
        else if (strcmp(t2, "8") == 0) cmd->arg.u8_val = 3u;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "inzd") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) { cmd->id = UART_CMD_SET_TI_INZD; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "dfms") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) { cmd->id = UART_CMD_SET_TI_DFMS; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "pcmz") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) { cmd->id = UART_CMD_SET_TI_PCMZ; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "dz") == 0 && t2) {
        cmd->id = UART_CMD_SET_TI_DZ;
        if (strcmp(t2, "off") == 0 || strcmp(t2, "0") == 0) cmd->arg.u8_val = 0u;
        else if (strcmp(t2, "even") == 0 || strcmp(t2, "1") == 0) cmd->arg.u8_val = 1u;
        else if (strcmp(t2, "96h") == 0 || strcmp(t2, "2") == 0) cmd->arg.u8_val = 2u;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "mclkmode") == 0 && t2) {
        cmd->id = UART_CMD_SET_AD_MCLK;
        if (strcmp(t2, "256") == 0) cmd->arg.u8_val = 0u;
        else if (strcmp(t2, "512") == 0) cmd->arg.u8_val = 1u;
        else if (strcmp(t2, "768") == 0) cmd->arg.u8_val = 2u;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "zflag") == 0 && t2) {
        cmd->id = UART_CMD_SET_AD_ZFLAG;
        if (strcmp(t2, "hi") == 0 || strcmp(t2, "high") == 0) cmd->arg.flag = false;
        else if (strcmp(t2, "lo") == 0 || strcmp(t2, "low") == 0) cmd->arg.flag = true;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "sacd") == 0 && t2 && t3) {
        cmd->id = UART_CMD_SET_AD_SACD;
        if (strcmp(t2, "rate") == 0) {
            cmd->arg.sacd.mask = 0x20u; /* Reg1 bit 7 */
            if (strcmp(t3, "64") == 0) cmd->arg.sacd.val = 0x00u;
            else if (strcmp(t3, "128") == 0) cmd->arg.sacd.val = 0x20u;
            else cmd->id = UART_CMD_UNKNOWN;
        } else if (strcmp(t2, "mode") == 0) {
            cmd->arg.sacd.mask = 0x10u; /* Reg1 bit 6 */
            if (strcmp(t3, "norm") == 0) cmd->arg.sacd.val = 0x00u;
            else if (strcmp(t3, "phase") == 0) cmd->arg.sacd.val = 0x10u;
            else cmd->id = UART_CMD_UNKNOWN;
        } else if (strcmp(t2, "ph") == 0) {
            long p = strtol(t3, NULL, 10);
            if (p >= 0 && p <= 3) {
                cmd->arg.sacd.mask = 0x0Cu; /* Reg1 bits[5:4] */
                cmd->arg.sacd.val  = (uint8_t)((uint32_t)p << 2);
            } else {
                cmd->id = UART_CMD_UNKNOWN;
            }
        } else if (strcmp(t2, "inv") == 0) {
            bool on = false;
            if (parse_on_off(t3, &on)) {
                cmd->arg.sacd.mask = 0x02u; /* Reg1 bit 3 */
                cmd->arg.sacd.val  = on ? 0x02u : 0x00u;
            } else {
                cmd->id = UART_CMD_UNKNOWN;
            }
        } else if (strcmp(t2, "clk") == 0) {
            cmd->arg.sacd.mask = 0x01u; /* Reg1 bit 2 */
            if (strcmp(t3, "rise") == 0) cmd->arg.sacd.val = 0x00u;
            else if (strcmp(t3, "fall") == 0) cmd->arg.sacd.val = 0x01u;
            else cmd->id = UART_CMD_UNKNOWN;
        } else if (strcmp(t2, "role") == 0) {
            cmd->arg.sacd.mask = 0x40u; /* Reg0 bits[13:12] slave/master */
            if (strcmp(t3, "slave") == 0) cmd->arg.sacd.val = 0x00u;
            else if (strcmp(t3, "mst") == 0 || strcmp(t3, "master") == 0) cmd->arg.sacd.val = 0x40u;
            else cmd->id = UART_CMD_UNKNOWN;
        } else {
            cmd->id = UART_CMD_UNKNOWN;
        }
        return true;
    }

    if ((strcmp(t1, "input") == 0 || strcmp(t1, "source") == 0) && t2) {
        cmd->id = UART_CMD_SET_INPUT;
        if (strcmp(t2, "i2s") == 0) cmd->arg.input_src = DFUNI_SRC_I2S_SLAVE;
        else if (strcmp(t2, "spdif") == 0) cmd->arg.input_src = DFUNI_SRC_SPDIF;
        else if (strcmp(t2, "siggen") == 0 || strcmp(t2, "gen") == 0) cmd->arg.input_src = DFUNI_SRC_SIGGEN;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "filter") == 0 && t2) {
        /* Accept either DFUni numeric internal filter index OR DSPMax FIR profile name */
        if (t2[0] >= '0' && t2[0] <= '9') {
            long v = strtol(t2, NULL, 10);
            if (v < 0) v = 0;
            if (v > 15) v = 15;
            cmd->id = UART_CMD_SET_INT_FILTER;
            cmd->arg.u8_val = (uint8_t)v;
            return true;
        }
        for (size_t i = 0u; i < FILTER_PROFILE_COUNT; ++i) {
            if (strcmp(t2, filter_profiles[i].command) == 0) {
                cmd->id = UART_CMD_SET_FILTER;
                cmd->arg.filter_mode = filter_profiles[i].id;
                return true;
            }
        }
        if (strcmp(t2, "apod") == 0)     { cmd->id = UART_CMD_SET_FILTER; cmd->arg.filter_mode = DSPMAX_FILTER_APODIZING;  return true; }
        if (strcmp(t2, "sd_sharp") == 0) { cmd->id = UART_CMD_SET_FILTER; cmd->arg.filter_mode = DSPMAX_FILTER_MIN_SHARP;  return true; }
        if (strcmp(t2, "sd_slow") == 0)  { cmd->id = UART_CMD_SET_FILTER; cmd->arg.filter_mode = DSPMAX_FILTER_MIN_SLOW;   return true; }
        if (strcmp(t2, "ld") == 0)       { cmd->id = UART_CMD_SET_FILTER; cmd->arg.filter_mode = DSPMAX_FILTER_LOW_DISP;   return true; }
        if (strcmp(t2, "sslow") == 0)    { cmd->id = UART_CMD_SET_FILTER; cmd->arg.filter_mode = DSPMAX_FILTER_SUPER_SLOW; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "osr") == 0 && t2) {
        if (strcmp(t2, "nos") == 0) {
            cmd->id = UART_CMD_SET_OSR;
            cmd->arg.osr = 1u;
            return true;
        }
        const long v = strtol(t2, NULL, 10);
        if (v == 1 || v == 2 || v == 4 || v == 8) {
            cmd->id = UART_CMD_SET_OSR;
            cmd->arg.osr = (uint8_t)v;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "bits") == 0 && t2) {
        const long v = strtol(t2, NULL, 10);
        if (v == 16 || v == 18 || v == 20 || v == 24) {
            cmd->id = UART_CMD_SET_BITS;
            cmd->arg.bits = (uint8_t)v;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "dither") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) { cmd->id = UART_CMD_SET_DITHER; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "shaper") == 0 && t2) {
        const long v = strtol(t2, NULL, 10);
        if (v >= 0 && v <= 2) { cmd->id = UART_CMD_SET_SHAPER; cmd->arg.shaper = (uint8_t)v; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "slew") == 0 && t2) {
        if (strcmp(t2, "lim") == 0 || strcmp(t2, "on") == 0) { cmd->id = UART_CMD_SET_SLEW; cmd->arg.flag = true; return true; }
        if (strcmp(t2, "off") == 0) { cmd->id = UART_CMD_SET_SLEW; cmd->arg.flag = false; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "fs") == 0 && t2) {
        if (strcmp(t2, "auto") == 0 && t3 && parse_on_off(t3, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_AUTO_FS;
            return true;
        }
        const uint32_t r = (uint32_t)strtoul(t2, NULL, 10);
        if (r == 44100u || r == 48000u || r == 88200u || r == 96000u || r == 176400u || r == 192000u) {
            cmd->id = UART_CMD_SET_FS;
            cmd->arg.fs_hz = r;
            return true;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "clk") == 0 && t2) {
        if (strcmp(t2, "async") == 0) { cmd->id = UART_CMD_SET_CLK_MODE; cmd->arg.clk_mode = DSPMAX_CLK_ASYNC_VCXO; return true; }
        if (strcmp(t2, "sync") == 0)  { cmd->id = UART_CMD_SET_CLK_MODE; cmd->arg.clk_mode = DSPMAX_CLK_SYNC_SLAVE; return true; }
        if (strcmp(t2, "rescan") == 0) { cmd->id = UART_CMD_TCXO_RESCAN; return true; }
        if (strcmp(t2, "src") == 0 && t3) {
            cmd->id = UART_CMD_SET_CLK_SOURCE;
            if (strcmp(t3, "auto") == 0) cmd->arg.clk_source = DSPMAX_CLK_SRC_AUTO;
            else if (strcmp(t3, "int") == 0) cmd->arg.clk_source = DSPMAX_CLK_SRC_INTERNAL;
            else if (strcmp(t3, "ext") == 0) cmd->arg.clk_source = DSPMAX_CLK_SRC_EXT_TCXO;
            else cmd->id = UART_CMD_UNKNOWN;
            return true;
        }
        if (strcmp(t2, "bw") == 0 && t3) {
            cmd->id = UART_CMD_SET_VCXO_BW;
            if (strcmp(t3, "slow") == 0) cmd->arg.vcxo_bw = DSPMAX_VCXO_BW_SLOW;
            else if (strcmp(t3, "normal") == 0) cmd->arg.vcxo_bw = DSPMAX_VCXO_BW_NORMAL;
            else if (strcmp(t3, "fast") == 0) cmd->arg.vcxo_bw = DSPMAX_VCXO_BW_FAST;
            else cmd->id = UART_CMD_UNKNOWN;
            return true;
        }
        if (strcmp(t2, "mclk") == 0 && t3 && parse_on_off(t3, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_MCLK_OUT;
            return true;
        }
        if (strcmp(t2, "fifo") == 0 && t3) {
            const uint32_t f = (uint32_t)strtoul(t3, NULL, 10);
            if (f == 64u || f == 128u || f == 256u || f == 1024u || f == 2048u) {
                cmd->id = UART_CMD_SET_FIFO_TARGET;
                cmd->arg.fifo_frames = (uint16_t)f;
                return true;
            }
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "vol") == 0 && t2) {
        if (strcmp(t2, "max") == 0)  { cmd->id = UART_CMD_SET_VOL_STEP; cmd->arg.vol_step = 100u; return true; }
        if (strcmp(t2, "dim") == 0)  { cmd->id = UART_CMD_SET_VOL_STEP; cmd->arg.vol_step = DSPMAX_VOL_DIM_STEP; return true; }
        if (strcmp(t2, "mute") == 0) { cmd->id = UART_CMD_SET_VOL_STEP; cmd->arg.vol_step = 0u; return true; }
        if (strcmp(t2, "curve") == 0 && t3) {
            cmd->id = UART_CMD_SET_VOL_CURVE;
            if (strcmp(t3, "perc") == 0) cmd->arg.vol_curve = DSPMAX_VOL_CURVE_PERC;
            else if (strcmp(t3, "log") == 0) cmd->arg.vol_curve = DSPMAX_VOL_CURVE_LOG;
            else if (strcmp(t3, "lin") == 0) cmd->arg.vol_curve = DSPMAX_VOL_CURVE_LIN;
            else cmd->id = UART_CMD_UNKNOWN;
            return true;
        }
        if (strcmp(t2, "pot") == 0 && t3 && parse_on_off(t3, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_VOL_POT;
            return true;
        }
        if (strcmp(t2, "hw") == 0 && t3 && parse_on_off(t3, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_HW_VOL_SYNC;
            return true;
        }
        if (strcmp(t2, "filter") == 0 && t3) {
            cmd->id = UART_CMD_SET_VOL_FILTER;
            if (strcmp(t3, "off") == 0) cmd->arg.pot_filter = DSPMAX_POT_FLT_OFF;
            else if (strcmp(t3, "med") == 0) cmd->arg.pot_filter = DSPMAX_POT_FLT_MED;
            else if (strcmp(t3, "steep") == 0) cmd->arg.pot_filter = DSPMAX_POT_FLT_STEEP;
            else cmd->id = UART_CMD_UNKNOWN;
            return true;
        }
        if (strcmp(t2, "ramp") == 0 && t3) {
            const long r = strtol(t3, NULL, 10);
            if (r == 12 || r == 25 || r == 50) {
                cmd->id = UART_CMD_SET_VOL_RAMP;
                cmd->arg.vol_ramp_ms = (uint8_t)r;
                return true;
            }
            cmd->id = UART_CMD_UNKNOWN;
            return true;
        }
        if (t2[0] == '-' || strstr(t2, "db") != NULL) {
            cmd->id = UART_CMD_SET_VOL_DB;
            cmd->arg.fval = strtof(t2, NULL);
            return true;
        }
        long v = strtol(t2, NULL, 10);
        if (v < 0) v = 0;
        if (v > 100) v = 100;
        cmd->id = UART_CMD_SET_VOL_STEP;
        cmd->arg.vol_step = (uint8_t)v;
        return true;
    }

    if (strcmp(t1, "pot") == 0 && t2) {
        cmd->id = UART_CMD_POT_CAL;
        if (strcmp(t2, "status") == 0) { cmd->arg.pot_op = 0u; return true; }
        if (strcmp(t2, "cal") == 0 && t3) {
            if (strcmp(t3, "min") == 0) { cmd->arg.pot_op = 1u; return true; }
            if (strcmp(t3, "max") == 0) { cmd->arg.pot_op = 2u; return true; }
            if (strcmp(t3, "mid") == 0) { cmd->arg.pot_op = 3u; return true; }
            if (strcmp(t3, "reset") == 0) { cmd->arg.pot_op = 4u; return true; }
        }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "mute") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) { cmd->id = UART_CMD_SET_MUTE; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "diag") == 0 && t2) {
        if (parse_on_off(t2, &cmd->arg.flag)) { cmd->id = UART_CMD_SET_DIAG; return true; }
        cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    if (strcmp(t1, "gen") == 0 && t2) {
        if (strcmp(t2, "freq") == 0 && t3) {
            cmd->id = UART_CMD_GEN_FREQ;
            cmd->arg.fval = strtof(t3, NULL);
            return true;
        }
        if (strcmp(t2, "level") == 0 && t3) {
            cmd->id = UART_CMD_GEN_LEVEL;
            cmd->arg.fval = strtof(t3, NULL);
            return true;
        }
        if (strcmp(t2, "ch") == 0 && t3) {
            cmd->id = UART_CMD_GEN_CH;
            if (strcmp(t3, "both") == 0 || strcmp(t3, "lr") == 0) cmd->arg.gen_ch = SIGGEN_CH_BOTH;
            else if (strcmp(t3, "left") == 0 || strcmp(t3, "l") == 0) cmd->arg.gen_ch = SIGGEN_CH_LEFT;
            else if (strcmp(t3, "right") == 0 || strcmp(t3, "r") == 0) cmd->arg.gen_ch = SIGGEN_CH_RIGHT;
            else if (strcmp(t3, "invert") == 0 || strcmp(t3, "inv") == 0) cmd->arg.gen_ch = SIGGEN_CH_INVERT;
            else cmd->id = UART_CMD_UNKNOWN;
            return true;
        }
        cmd->id = UART_CMD_GEN_WAVE;
        if (strcmp(t2, "off") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_OFF;
        else if (strcmp(t2, "sine") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_SINE;
        else if (strcmp(t2, "sweep") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_SWEEP;
        else if (strcmp(t2, "white") == 0 || strcmp(t2, "noise") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_WHITE;
        else if (strcmp(t2, "impulse") == 0 || strcmp(t2, "dirac") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_IMPULSE;
        else if (strcmp(t2, "square") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_SQUARE;
        else if (strcmp(t2, "imd") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_IMD;
        else if (strcmp(t2, "jtest") == 0) cmd->arg.gen_wave = SIGGEN_WAVE_JTEST;
        else cmd->id = UART_CMD_UNKNOWN;
        return true;
    }

    cmd->id = UART_CMD_UNKNOWN;
    return true;
}

bool uart_parser_poll(uart_parser_t *parser, uart_cmd_t *out_cmd) {
    if (!parser || !out_cmd) {
        return false;
    }
    int ch;
    while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (ch == '\r' || ch == '\n') {
            if (parser->line_len > 0u) {
                parser->line_buf[parser->line_len] = '\0';
                putchar('\n');
                const bool ok = parse_line(parser->line_buf, out_cmd);
                parser->line_len = 0u;
                if (ok) {
                    return true;
                }
            }
        } else if (ch == 0x08 || ch == 0x7F) {
            if (parser->line_len > 0u) {
                parser->line_len--;
                printf("\b \b");
            }
        } else if (ch >= 32 && ch < 127 && parser->line_len < (UART_LINE_BUF_SIZE - 1u)) {
            parser->line_buf[parser->line_len++] = (char)ch;
            putchar(ch);
        }
    }
    return false;
}
