/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni - Universal Modern Delta-Sigma DAC Controller (RP2350 / Pico 2)
 *
 * Foundation scaffold featuring:
 *   - 381 MHz @ 1.25 V, Flash /5 = 76.2 MHz (307.2 MHz @ 1.20 V fallback)
 *   - Isolated hardware I2C1 (GP10/11) & SPI1 (GP26/27 + CS_L GP22 / CS_R GP7)
 *   - 56-chip |THD+N| >= 100 dB catalog (Cirrus/Crystal, AKM, ESS, TI/BB, AD, Wolfson, ROHM, NPC)
 *   - OLED + Rotary Encoder Source / Target / Control Interface / Mode browser
 *   - UART0 CLI: help, status, list, target, ctrl, audio, mode, scan, pinout
 * ============================================================================ */

#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "hardware/sync.h"
#include "hardware/structs/qmi.h"
#include "hardware/regs/addressmap.h"

#include "dfuni_config.h"
#include "dfuni_dac_catalog.h"
#include "dfuni_ctrl_bus.h"
#include "ssd1309.h"
#include "rotary_encoder.h"
#include "event_log.h"
#include "tcxo_ctrl.h"

#define DFUNI_BOOT_MAGIC_381 0x44465531u
#define DFUNI_BOOT_MAGIC_FB  0x44465530u

static ssd1309_t              g_oled;
static rotary_encoder_t       g_enc;
static dfuni_runtime_config_t g_cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
static uint8_t                g_page = 0u; /* 0=Home, 1=Vendor/Target, 2=Control/Mode, 3=Pinout */
static bool                   g_dirty = true;
static char                   g_line[64];
static uint32_t               g_line_len = 0u;

static void __no_inline_not_in_flash_func(set_flash_clkdiv_safe)(uint32_t clkdiv) {
    const uint32_t save = save_and_disable_interrupts();
    hw_write_masked(&qmi_hw->m[0].timing,
                    clkdiv << QMI_M0_TIMING_CLKDIV_LSB,
                    QMI_M0_TIMING_CLKDIV_BITS);
    __dsb();
    (void)*(const volatile uint32_t *)XIP_NOCACHE_NOALLOC_BASE;
    __dsb();
    __isb();
    restore_interrupts(save);
}

static void system_hardware_init(bool use_fallback) {
    if (use_fallback) {
        vreg_set_voltage(DFUNI_FB_VREG);
        sleep_ms(10);
        set_flash_clkdiv_safe(DFUNI_FB_FLASH_CLKDIV);
        set_sys_clock_pll(DFUNI_FB_PLL_VCO_HZ, DFUNI_FB_PLL_POSTDIV1, DFUNI_FB_PLL_POSTDIV2);
    } else {
        vreg_set_voltage(DFUNI_VREG);
        sleep_ms(10);
        set_flash_clkdiv_safe(DFUNI_FLASH_CLKDIV);
        set_sys_clock_pll(DFUNI_PLL_VCO_HZ, DFUNI_PLL_POSTDIV1, DFUNI_PLL_POSTDIV2);
    }
    stdio_uart_init_full(uart0, 115200u, DSPMAX_UART_TX_PIN, DSPMAX_UART_RX_PIN);
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
}

static void render_oled(void) {
    if (!g_oled.present) return;
    g_dirty = false;
    const dfuni_dac_desc_t *d = dfuni_dac_find(g_cfg.target_dac_id);
    char buf[32];
    ssd1309_clear(&g_oled);
    if (g_page == 0u) {
        ssd1309_draw_str(&g_oled, 0, 1, "DFUni 1/4", false);
        ssd1309_draw_hline(&g_oled, 0, 10, 128, true);
        snprintf(buf, sizeof(buf), "Src: %s",
                 g_cfg.source == DFUNI_SRC_SPDIF ? "S/PDIF" :
                 g_cfg.source == DFUNI_SRC_SIGGEN ? "SigGen" : "I2S");
        ssd1309_draw_str(&g_oled, 0, 14, buf, false);
        snprintf(buf, sizeof(buf), "-> %s", d->oled_name);
        ssd1309_draw_str(&g_oled, 0, 26, buf, false);
        snprintf(buf, sizeof(buf), "Ctrl:%s Audio:%s",
                 dfuni_ctrl_name(g_cfg.ctrl_bus), dfuni_audio_name(g_cfg.audio_fmt));
        ssd1309_draw_str(&g_oled, 0, 38, buf, false);
        snprintf(buf, sizeof(buf), "Mode: %s (-%udB)",
                 dfuni_mode_name(g_cfg.chip_mode), (unsigned)d->thdn_neg_db);
        ssd1309_draw_str(&g_oled, 0, 50, buf, false);
    } else if (g_page == 1u) {
        ssd1309_draw_str(&g_oled, 0, 1, "DFUni 2/4 TARGET", false);
        ssd1309_draw_hline(&g_oled, 0, 10, 128, true);
        snprintf(buf, sizeof(buf), "Vendor: %s", g_dfuni_vendor_names[d->vendor]);
        ssd1309_draw_str(&g_oled, 0, 14, buf, false);
        snprintf(buf, sizeof(buf), "Chip: %s", d->oled_name);
        ssd1309_draw_str(&g_oled, 0, 26, buf, false);
        snprintf(buf, sizeof(buf), "Max Fs: %lu kHz", (unsigned long)(d->max_fs_hz / 1000u));
        ssd1309_draw_str(&g_oled, 0, 38, buf, false);
        snprintf(buf, sizeof(buf), "I2C:0x%02X SPI:%uM",
                 (unsigned)d->i2c_addr_7bit, (unsigned)d->max_spi_mhz);
        ssd1309_draw_str(&g_oled, 0, 50, buf, false);
    } else if (g_page == 2u) {
        ssd1309_draw_str(&g_oled, 0, 1, "DFUni 3/4 BUS", false);
        ssd1309_draw_hline(&g_oled, 0, 10, 128, true);
        ssd1309_draw_str(&g_oled, 0, 14, "OLED : I2C0 GP8/9", false);
        ssd1309_draw_str(&g_oled, 0, 26, "DAC  : I2C1 GP10/11", false);
        ssd1309_draw_str(&g_oled, 0, 38, "DAC  : SPI1 GP26/27", false);
        ssd1309_draw_str(&g_oled, 0, 50, "CS_L:GP22 CS_R:GP7", false);
    } else {
        ssd1309_draw_str(&g_oled, 0, 1, "DFUni 4/4 SYS", false);
        ssd1309_draw_hline(&g_oled, 0, 10, 128, true);
        snprintf(buf, sizeof(buf), "CPU: %lu MHz", (unsigned long)(clock_get_hz(clk_sys) / 1000000u));
        ssd1309_draw_str(&g_oled, 0, 14, buf, false);
        snprintf(buf, sizeof(buf), "Targets: %u chips", (unsigned)DFUNI_DAC_COUNT);
        ssd1309_draw_str(&g_oled, 0, 26, buf, false);
        ssd1309_draw_str(&g_oled, 0, 38, "Relay: MUTE (scaffold)", false);
        snprintf(buf, sizeof(buf), "Up: %lus", (unsigned long)(to_ms_since_boot(get_absolute_time()) / 1000u));
        ssd1309_draw_str(&g_oled, 0, 50, buf, false);
    }
    ssd1309_flush(&g_oled);
}

static void print_status(void) {
    const dfuni_dac_desc_t *d = dfuni_dac_find(g_cfg.target_dac_id);
    printf("\n=== DFUni Status (%lu MHz) ===\n", (unsigned long)(clock_get_hz(clk_sys) / 1000000u));
    printf("  Target : %s (%s, THD+N -%u dB, max %lu kHz)\n",
           d->oled_name, g_dfuni_vendor_names[d->vendor],
           (unsigned)d->thdn_neg_db, (unsigned long)(d->max_fs_hz / 1000u));
    printf("  Ctrl   : %s (I2C addr 0x%02X | SPI max %u MHz)\n",
           dfuni_ctrl_name(g_cfg.ctrl_bus), (unsigned)g_cfg.i2c_addr_7bit, (unsigned)d->max_spi_mhz);
    printf("  Audio  : %s | Mode: %s | IntFilters: %u\n",
           dfuni_audio_name(g_cfg.audio_fmt), dfuni_mode_name(g_cfg.chip_mode),
           (unsigned)d->int_filter_cnt);
}

static void handle_cmd(char *line) {
    for (char *p = line; *p; ++p) *p = (char)tolower((unsigned char)*p);
    char *t1 = strtok(line, " \t");
    char *t2 = strtok(NULL, " \t");
    if (!t1) return;

    if (strcmp(t1, "help") == 0 || strcmp(t1, "?") == 0) {
        printf("DFUni CLI: status | list | target <chip> | ctrl <i2c|spi|hw> | mode <stereo|mono|dfb|nos|flt> | scan | pinout\n");
    } else if (strcmp(t1, "status") == 0) {
        print_status();
    } else if (strcmp(t1, "list") == 0) {
        for (uint32_t i = 0; i < DFUNI_DAC_COUNT; ++i) {
            const dfuni_dac_desc_t *d = &g_dfuni_dacs[i];
            printf("  %-10s %-14s -%udB %s%s%s\n", d->cli_name, g_dfuni_vendor_names[d->vendor],
                   (unsigned)d->thdn_neg_db,
                   (d->cap_flags & DFUNI_CCAP_I2C) ? "I2C " : "",
                   (d->cap_flags & DFUNI_CCAP_SPI) ? "SPI " : "",
                   (d->cap_flags & DFUNI_CCAP_HW)  ? "HW"   : "");
        }
    } else if (strcmp(t1, "target") == 0 && t2) {
        const dfuni_dac_desc_t *d = dfuni_dac_find_by_cli(t2);
        if (!d) printf("ERR: unknown chip '%s'\n", t2);
        else { dfuni_apply_target_defaults(&g_cfg, d->id); print_status(); g_dirty = true; }
    } else if (strcmp(t1, "ctrl") == 0 && t2) {
        dfuni_ctrl_bus_t b = (strcmp(t2, "spi") == 0) ? DFUNI_CTRL_SPI :
                             (strcmp(t2, "hw") == 0)  ? DFUNI_CTRL_HW  : DFUNI_CTRL_I2C;
        if (!dfuni_ctrl_allowed(dfuni_dac_find(g_cfg.target_dac_id), b))
            printf("ERR: %s unsupported for active DAC.\n", dfuni_ctrl_name(b));
        else { g_cfg.ctrl_bus = b; print_status(); g_dirty = true; }
    } else if (strcmp(t1, "mode") == 0 && t2) {
        dfuni_chip_mode_t m = DFUNI_MODE_STEREO;
        if (strcmp(t2, "mono") == 0) m = DFUNI_MODE_DUAL_MONO;
        else if (strcmp(t2, "dfb") == 0) m = DFUNI_MODE_DF_BYPASS;
        else if (strcmp(t2, "nos") == 0) m = DFUNI_MODE_DIRECT_NOS;
        else if (strcmp(t2, "flt") == 0) m = DFUNI_MODE_HW_FILTER;
        if (!dfuni_mode_allowed(dfuni_dac_find(g_cfg.target_dac_id), m))
            printf("ERR: mode %s unsupported for active DAC.\n", dfuni_mode_name(m));
        else { g_cfg.chip_mode = m; print_status(); g_dirty = true; }
    } else if (strcmp(t1, "scan") == 0) {
        dfuni_ctrl_i2c_scan_uart();
    } else if (strcmp(t1, "pinout") == 0) {
        printf("DFUni Pinout: OLED=I2C0(GP8/9) | DAC_I2C1=GP10/11 | DAC_SPI1=GP26/27 CS_L=GP22 CS_R=GP7 | Audio=GP6/14/15\n");
    } else {
        printf("Unknown command ('help')\n");
    }
}

int main(void) {
    const bool use_fallback = (watchdog_caused_reboot() &&
                               watchdog_hw->scratch[0] == DFUNI_BOOT_MAGIC_381);
    watchdog_hw->scratch[0] = use_fallback ? DFUNI_BOOT_MAGIC_FB : DFUNI_BOOT_MAGIC_381;
    system_hardware_init(use_fallback);

    event_log_init();
    tcxo_ctrl_init();
    tcxo_ctrl_disable_all();
    dfuni_ctrl_bus_init();
    i2c_init(DSPMAX_I2C_PORT, DSPMAX_I2C_BAUD_HZ);
    gpio_set_function(DSPMAX_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DSPMAX_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(DSPMAX_I2C_SDA_PIN);
    gpio_pull_up(DSPMAX_I2C_SCL_PIN);
    gpio_set_drive_strength(DSPMAX_I2C_SDA_PIN, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_drive_strength(DSPMAX_I2C_SCL_PIN, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(DSPMAX_I2C_SDA_PIN, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(DSPMAX_I2C_SCL_PIN, GPIO_SLEW_RATE_FAST);
    rotary_encoder_init(&g_enc, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_ENC_BTN_PIN);
    const bool oled_ok = ssd1309_init(&g_oled, DSPMAX_I2C_PORT, DSPMAX_OLED_I2C_ADDR);
    dfuni_apply_target_defaults(&g_cfg, 6u); /* Default: CS4398 (I2C1/SPI1) */
    watchdog_enable(4000u, true);

    printf("\n=== DFUni (Modern Delta-Sigma DAC Controller) RP2350 ===\n");
    printf("sys_clk: %lu Hz | OLED: %s | Catalog: %u DACs (|THD+N| >= 100 dB)\n",
           (unsigned long)clock_get_hz(clk_sys), oled_ok ? "OK" : "missing", (unsigned)DFUNI_DAC_COUNT);
    print_status();
    render_oled();

    bool boot_ok = false;
    absolute_time_t next_refresh = make_timeout_time_ms(500);
    while (true) {
        watchdog_update();
        if (!boot_ok && to_ms_since_boot(get_absolute_time()) >= 5000u) {
            watchdog_hw->scratch[0] = 0u;
            boot_ok = true;
        }
        const rotary_event_t ev = rotary_encoder_poll(&g_enc);
        if (ev == ENC_EVENT_CW)       { g_page = (uint8_t)((g_page + 1u) % 4u); g_dirty = true; }
        else if (ev == ENC_EVENT_CCW) { g_page = (g_page == 0u) ? 3u : (uint8_t)(g_page - 1u); g_dirty = true; }
        else if (ev == ENC_EVENT_PRESS_SHORT) {
            dfuni_apply_target_defaults(&g_cfg, (uint16_t)((g_cfg.target_dac_id + 1u) % DFUNI_DAC_COUNT));
            g_dirty = true;
        }

        int ch;
        while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
            if (ch == '\r' || ch == '\n') {
                if (g_line_len > 0u) {
                    g_line[g_line_len] = '\0';
                    putchar('\n');
                    handle_cmd(g_line);
                    g_line_len = 0u;
                }
            } else if (ch >= 32 && ch < 127 && g_line_len < sizeof(g_line) - 1u) {
                g_line[g_line_len++] = (char)ch;
                putchar(ch);
            }
        }
        if (g_dirty || time_reached(next_refresh)) {
            next_refresh = make_timeout_time_ms(500);
            render_oled();
        }
        tight_loop_contents();
    }
}
