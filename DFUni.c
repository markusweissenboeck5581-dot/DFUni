/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni - Universal Modern Delta-Sigma DAC Controller (RP2350 / Pico 2)
 *
 * Full DSPMax/DFMax feature parity:
 *   - 381 MHz @ 1.25 V, Flash /5 = 76.2 MHz (307.2 MHz @ 1.20 V fallback)
 *   - Dual-core Q3.29 / Q2.30 3-stage FIR oversampler + 64-bit volume + Shaper
 *   - Isolated I2C1 (GP10/11) & SPI1 (GP26/27 + CS_L GP22 / CS_R GP7)
 *   - 56-chip |THD+N| >= 100 dB catalog & 8 vendor family register drivers
 *   - Trouble-Free-Setup: CRC32 Flash config, 3 s boot reset, POST, Event Log,
 *     Watchdog, Mute Relay Supervisor, CPU-load LED, ADC2 Volume Pot
 *   - Source -> Target (DAC) -> DSP & Audio -> System OLED GUI + USART CLI
 * ============================================================================ */

#include <stdio.h>
#include "pico.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "hardware/structs/qmi.h"
#include "hardware/structs/watchdog.h"

#include "src/dfuni_config.h"
#include "src/dfuni_dac_catalog.h"
#include "src/dfuni_ctrl_bus.h"
#include "src/audio_engine.h"
#include "src/ssd1309.h"
#include "src/rotary_encoder.h"
#include "src/volume_pot.h"
#include "src/uart_parser.h"
#include "src/ui_menu.h"
#include "src/event_log.h"
#include "src/config_store.h"

#define DFUNI_WDT_BOOT_MS      8000u
#define DFUNI_WDT_RUN_MS       4000u
#define DFUNI_FACTORY_HOLD_MS  3000u
#define DFUNI_BOOT_MAGIC_381   0x44465531u
#define DFUNI_BOOT_MAGIC_FB    0x44465530u

static ssd1309_t        g_oled;
static rotary_encoder_t g_encoder;
static volume_pot_t     g_vol_pot;
static uart_parser_t    g_uart_parser;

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
    stdio_init_all();

    i2c_init(DSPMAX_I2C_PORT, DSPMAX_I2C_BAUD_HZ);
    gpio_set_function(DSPMAX_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DSPMAX_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(DSPMAX_I2C_SDA_PIN);
    gpio_pull_up(DSPMAX_I2C_SCL_PIN);
    gpio_set_slew_rate(DSPMAX_I2C_SDA_PIN, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(DSPMAX_I2C_SCL_PIN, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(DSPMAX_I2C_SDA_PIN, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_drive_strength(DSPMAX_I2C_SCL_PIN, GPIO_DRIVE_STRENGTH_12MA);
}

static void mute_relay_init_off(void) {
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
}

static void status_led_init(void) {
#ifdef PICO_DEFAULT_LED_PIN
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_put(PICO_DEFAULT_LED_PIN, false);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    gpio_set_slew_rate(PICO_DEFAULT_LED_PIN, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(PICO_DEFAULT_LED_PIN, GPIO_DRIVE_STRENGTH_2MA);
#endif
}

static void status_led_poll(uint8_t cpu_load_pct) {
#ifdef PICO_DEFAULT_LED_PIN
    static uint32_t s_cycle_start_ms = 0u;
    static bool     s_led_on         = false;

    const uint32_t period_ms  = (cpu_load_pct <= 10u) ? 2000u :
                                (cpu_load_pct <  50u) ? 1000u : 333u;
    const uint32_t now_ms     = to_ms_since_boot(get_absolute_time());
    uint32_t       elapsed_ms = now_ms - s_cycle_start_ms;
    if (elapsed_ms >= period_ms) {
        s_cycle_start_ms = now_ms;
        elapsed_ms       = 0u;
    }
    const bool want_on = (elapsed_ms < 100u);
    if (want_on != s_led_on) {
        gpio_put(PICO_DEFAULT_LED_PIN, want_on);
        s_led_on = want_on;
    }
#else
    (void)cpu_load_pct;
#endif
}

static void oled_message(bool oled_ok, const char *l1, const char *l2) {
    if (!oled_ok) {
        return;
    }
    ssd1309_clear(&g_oled);
    ssd1309_draw_str(&g_oled, 2u, 16u, l1, false);
    ssd1309_draw_str(&g_oled, 2u, 32u, l2, false);
    (void)ssd1309_flush(&g_oled);
}

static bool factory_reset_requested(bool oled_ok) {
    sleep_ms(20);
    if (gpio_get(DSPMAX_ENC_BTN_PIN)) {
        return false;
    }
    printf("Factory Reset: hold button for %u s ...\n", (unsigned)(DFUNI_FACTORY_HOLD_MS / 1000u));
    oled_message(oled_ok, "FACTORY RESET?", "Hold button 3s");
    const uint32_t start = to_ms_since_boot(get_absolute_time());
    while (!gpio_get(DSPMAX_ENC_BTN_PIN)) {
        watchdog_update();
        if ((to_ms_since_boot(get_absolute_time()) - start) >= DFUNI_FACTORY_HOLD_MS) {
            oled_message(oled_ok, "FACTORY RESET", "Erasing Flash...");
            return true;
        }
        sleep_ms(20);
    }
    return false;
}

int main(void) {
    mute_relay_init_off();
    status_led_init();

    const bool wdt_reboot   = watchdog_caused_reboot();
    const bool use_fallback = (wdt_reboot && watchdog_hw->scratch[0] == DFUNI_BOOT_MAGIC_381);
    watchdog_hw->scratch[0] = use_fallback ? DFUNI_BOOT_MAGIC_FB : DFUNI_BOOT_MAGIC_381;

    system_hardware_init(use_fallback);
    watchdog_enable(DFUNI_WDT_BOOT_MS, true);

    event_log_init();
    if (wdt_reboot) {
        event_log_push(EVT_WARN, EVT_WDT_REBOOT, use_fallback ? 2u : 1u);
    }

    dfuni_ctrl_bus_init();
    rotary_encoder_init(&g_encoder, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_ENC_BTN_PIN);
    volume_pot_init(&g_vol_pot, DSPMAX_VOL_POT_PIN, DSPMAX_VOL_POT_ADC_CH);
    uart_parser_init(&g_uart_parser);

    const bool oled_ok = ssd1309_init(&g_oled, DSPMAX_I2C_PORT, DSPMAX_OLED_I2C_ADDR);
    if (!oled_ok) {
        event_log_push(EVT_WARN, EVT_POST_OLED_MISSING, DSPMAX_OLED_I2C_ADDR);
    }

    if (factory_reset_requested(oled_ok)) {
        (void)config_store_factory_reset();
        event_log_push(EVT_INFO, EVT_CFG_RESET, 1u);
    }

    dfuni_runtime_config_t cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
    volume_pot_cal_t       pot_cal;
    if (config_store_load(&cfg, &pot_cal)) {
        volume_pot_set_cal(&g_vol_pot, &pot_cal);
        event_log_push(EVT_INFO, EVT_CFG_LOADED, 1u);
    } else {
        const dfuni_dac_desc_t *def = dfuni_dac_find_by_cli("cs4398");
        dfuni_apply_target_defaults(&cfg, def ? def->id : 0u); /* Default: CS4398 (I2C1/SPI1) */
        event_log_push(EVT_INFO, EVT_CFG_DEFAULT, 0u);
    }
    (void)dfuni_enforce_spec(&cfg);
    volume_pot_set_enabled(&g_vol_pot, cfg.vol_pot_enabled);
    volume_pot_set_filter_mode(&g_vol_pot, (uint8_t)cfg.vol_pot_filter);

    watchdog_update();
    audio_engine_init(&cfg);
    watchdog_update();

    /* POST: Potentiometer & DAC probe */
    uint16_t spread = 0u;
    if (cfg.vol_pot_enabled && !volume_pot_self_test(&g_vol_pot, &spread)) {
        event_log_push(EVT_WARN, EVT_POST_POT_RANGE, spread);
    }
    dfuni_driver_status_t drv;
    audio_engine_get_driver_status(&drv);
    if (drv.chip_present) {
        event_log_push(EVT_INFO, EVT_POST_DAC_OK, drv.chip_id_raw);
    }
    event_log_push(EVT_INFO, EVT_BOOT_OK, 0u);

    ui_menu_init(&g_oled, &g_encoder, &g_vol_pot, &g_uart_parser);
    watchdog_enable(DFUNI_WDT_RUN_MS, true);

    printf("\n=== DFUni (Universal Delta-Sigma DAC + DSPMax Engine) RP2350 ===\n");
    printf("sys_clk: %lu Hz | OLED: %s | Catalog: %u DACs | Type 'help' or 'menu'\n",
           (unsigned long)clock_get_hz(clk_sys),
           oled_ok ? "OK" : "missing",
           (unsigned)DFUNI_DAC_COUNT);

    bool boot_ok = false;
    while (true) {
        watchdog_update();
        if (!boot_ok && to_ms_since_boot(get_absolute_time()) >= 5000u) {
            watchdog_hw->scratch[0] = 0u;
            boot_ok = true;
        }
        (void)audio_engine_poll_control();
        audio_engine_poll_supervisor();
        ui_menu_poll();
        status_led_poll(audio_engine_get_cpu_load_pct());
        tight_loop_contents();
    }
}
