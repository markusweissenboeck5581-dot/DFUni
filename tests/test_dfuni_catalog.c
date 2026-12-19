/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "dfuni_dac_catalog.h"

int main(void) {
    assert(DFUNI_DAC_COUNT == 56);

    for (uint32_t i = 0; i < DFUNI_DAC_COUNT; ++i) {
        const dfuni_dac_desc_t *d = &g_dfuni_dacs[i];
        assert(d->id == i);
        assert(d->vendor < DFUNI_VENDOR_COUNT);
        assert(d->cli_name != NULL && strlen(d->cli_name) > 0);
        assert(d->oled_name != NULL && strlen(d->oled_name) > 0 && strlen(d->oled_name) <= 15);
        assert(dfuni_dac_find_by_cli(d->cli_name) == d);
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
    }

    /* Specific checks: CS4398 allows I2C & SPI; ES9038PRO is I2C-only; PCM1794A is HW-only */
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

        const dfuni_dac_desc_t *ti = dfuni_dac_find_by_cli("pcm1794a");
        assert(ti != NULL && dfuni_ctrl_allowed(ti, DFUNI_CTRL_HW) && !dfuni_ctrl_allowed(ti, DFUNI_CTRL_SPI));
    }

    puts("PASS: 56 modern Delta-Sigma DAC catalog entries, control bus & mode spec enforcement");
    return 0;
}
