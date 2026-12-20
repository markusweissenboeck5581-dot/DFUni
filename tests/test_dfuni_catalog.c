/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dfuni_dac_catalog.h"

int main(void) {
    assert(DFUNI_VENDOR_COUNT == 7);
    assert(DFUNI_DAC_COUNT == 55);

    for (uint32_t i = 0; i < DFUNI_DAC_COUNT; ++i) {
        const dfuni_dac_desc_t *d = &g_dfuni_dacs[i];
        assert(d->id == i);
        assert(d->vendor < DFUNI_VENDOR_COUNT);
        assert(d->cli_name != NULL && strlen(d->cli_name) > 0);
        assert(d->oled_name != NULL && strlen(d->oled_name) > 0 && strlen(d->oled_name) <= 15);
        assert(dfuni_dac_find_by_cli(d->cli_name) == d);

        /* Serial control interface (I2C and/or SPI) mandatory; HW-only rejected */
        assert((d->cap_flags & (DFUNI_CCAP_I2C | DFUNI_CCAP_SPI)) != 0u);
        assert(d->default_ctrl == DFUNI_CTRL_I2C || d->default_ctrl == DFUNI_CTRL_SPI);
        assert(!dfuni_ctrl_allowed(d, DFUNI_CTRL_HW));
        assert(dfuni_ctrl_allowed(d, (dfuni_ctrl_bus_t)d->default_ctrl));
        assert(dfuni_audio_allowed(d, (dfuni_audio_fmt_t)d->default_audio));
        assert(dfuni_mode_allowed(d, (dfuni_chip_mode_t)d->default_mode));
        if (d->default_ctrl == DFUNI_CTRL_I2C) assert(d->i2c_addr_7bit != 0u);
        if (d->default_ctrl == DFUNI_CTRL_SPI) assert(d->max_spi_mhz > 0u);

        for (uint32_t j = i + 1; j < DFUNI_DAC_COUNT; ++j) {
            assert(strcmp(d->cli_name, g_dfuni_dacs[j].cli_name) != 0);
        }

        dfuni_runtime_config_t cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
        cfg.sample_rate_hz = 384000u;
        dfuni_apply_target_defaults(&cfg, d->id);
        assert(cfg.sample_rate_hz <= d->max_fs_hz);
        assert(dfuni_ctrl_allowed(d, cfg.ctrl_bus));
        assert(dfuni_audio_allowed(d, cfg.audio_fmt));
        assert(dfuni_mode_allowed(d, cfg.chip_mode));

        /* Passing DFUNI_CTRL_HW must be rejected and coerced back to default serial bus */
        cfg.ctrl_bus = DFUNI_CTRL_HW;
        assert((dfuni_enforce_spec(&cfg) & 2u) != 0u);
        assert(cfg.ctrl_bus == (dfuni_ctrl_bus_t)d->default_ctrl);
    }

    /* HW-only / pin-strapped DACs must NOT be present */
    static const char *const k_removed_hw[] = {
        "cs4329", "cs4390", "pcm1793", "pcm1794", "pcm1794a", "pcm1798",
        "ad1853", "ad1854", "sm5861", "sm5864", "sm5865",
        "pcm5100a", "pcm5101a", "pcm5102a"
    };
    for (size_t k = 0; k < (sizeof(k_removed_hw) / sizeof(k_removed_hw[0])); ++k) {
        assert(dfuni_dac_find_by_cli(k_removed_hw[k]) == NULL);
    }

    /* Specific checks: CS4398 allows I2C & SPI; ES9038PRO is I2C-only */
    {
        dfuni_runtime_config_t cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
        const dfuni_dac_desc_t *es = dfuni_dac_find_by_cli("es9038pro");
        assert(es != NULL);
        dfuni_apply_target_defaults(&cfg, es->id);
        cfg.ctrl_bus = DFUNI_CTRL_SPI;
        assert((dfuni_enforce_spec(&cfg) & 2u) != 0u);
        assert(cfg.ctrl_bus == DFUNI_CTRL_I2C);

        const dfuni_dac_desc_t *cs = dfuni_dac_find_by_cli("cs4398");
        assert(cs != NULL && dfuni_ctrl_allowed(cs, DFUNI_CTRL_I2C) && dfuni_ctrl_allowed(cs, DFUNI_CTRL_SPI));

        /* Dual-bus TI PCM1791x / PCM179x: prefer I2C, allow SPI fallback, DF-Bypass, Dual-Mono, NO HW vol */
        static const char *const k_pcm179x[] = {
            "pcm1791", "pcm1791a", "pcm1792", "pcm1792a", "pcm1795", "pcm1796"
        };
        for (size_t k = 0; k < (sizeof(k_pcm179x) / sizeof(k_pcm179x[0])); ++k) {
            const dfuni_dac_desc_t *p = dfuni_dac_find_by_cli(k_pcm179x[k]);
            assert(p != NULL);
            assert(p->default_ctrl == DFUNI_CTRL_I2C);
            assert(dfuni_ctrl_allowed(p, DFUNI_CTRL_I2C) && dfuni_ctrl_allowed(p, DFUNI_CTRL_SPI));
            assert(dfuni_mode_allowed(p, DFUNI_MODE_DF_BYPASS));
            assert(dfuni_mode_allowed(p, DFUNI_MODE_DUAL_MONO));
            assert(p->i2c_addr_7bit == 0x4Cu);
            assert(p->max_spi_mhz == 10u);
            assert(!dfuni_hw_vol_allowed(p));
            dfuni_apply_target_defaults(&cfg, p->id);
            cfg.hw_vol_sync = true;
            (void)dfuni_enforce_spec(&cfg);
            assert(!cfg.hw_vol_sync);
        }

        /* TI PCM5xxx DirectPath series: I2C/SPI, 384 kHz, 4 ROM filters, Dual-Mono, HW volume allowed */
        static const char *const k_pcm5xxx[] = {
            "pcm5121", "pcm5122", "pcm5141", "pcm5142", "pcm5242", "pcm5252"
        };
        for (size_t k = 0; k < (sizeof(k_pcm5xxx) / sizeof(k_pcm5xxx[0])); ++k) {
            const dfuni_dac_desc_t *p = dfuni_dac_find_by_cli(k_pcm5xxx[k]);
            assert(p != NULL);
            assert(p->default_ctrl == DFUNI_CTRL_I2C);
            assert(dfuni_ctrl_allowed(p, DFUNI_CTRL_I2C) && dfuni_ctrl_allowed(p, DFUNI_CTRL_SPI));
            assert(dfuni_mode_allowed(p, DFUNI_MODE_DUAL_MONO));
            assert(p->i2c_addr_7bit == 0x4Cu);
            assert(p->max_spi_mhz == 10u);
            assert(p->max_fs_hz == 384000u);
            assert(p->int_filter_cnt == 4u);
            assert(dfuni_hw_vol_allowed(p));
        }

        /* Analog Devices AD1955: 16-bit SPI, Dual-Mono & DF-Bypass, 1 fixed internal filter, NO HW vol */
        const dfuni_dac_desc_t *ad = dfuni_dac_find_by_cli("ad1955");
        assert(ad != NULL);
        assert(ad->default_ctrl == DFUNI_CTRL_SPI);
        assert(dfuni_ctrl_allowed(ad, DFUNI_CTRL_SPI));
        assert(dfuni_mode_allowed(ad, DFUNI_MODE_DUAL_MONO));
        assert(dfuni_mode_allowed(ad, DFUNI_MODE_DF_BYPASS));
        assert(ad->int_filter_cnt == 1u);
        assert(!dfuni_hw_vol_allowed(ad));
        dfuni_apply_target_defaults(&cfg, ad->id);
        cfg.hw_vol_sync = true;
        (void)dfuni_enforce_spec(&cfg);
        assert(!cfg.hw_vol_sync);
    }

    puts("PASS: 55 serial-controlled (I2C/SPI) Delta-Sigma DAC catalog entries & spec enforcement");
    return 0;
}
