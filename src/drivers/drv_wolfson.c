/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: Wolfson Family (4 targets)
 *   - WM8741 / WM8742 (I2C1 0x1A/0x1B & SPI1)
 *   - WM8716 / WM8740 (SPI1 & HW-strapped fallback)
 *   Classic Wolfson 16-bit framing: 7-bit register address + 9-bit value:
 *     byte[0] = (reg << 1) | ((val >> 8) & 1), byte[1] = val & 0xFF
 * ============================================================================ */

#include "dfuni_drivers_internal.h"

static const char *const g_wolfson_filters[5] = {
    "Half-Band", "Brickwall", "Min-Phase", "Apodizing", "Soft-Knee"
};

static bool wolfson_write9(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           bool right,
                           uint8_t reg,
                           uint16_t val9,
                           dfuni_driver_status_t *st) {
    const uint8_t frame[2] = {
        (uint8_t)(((reg & 0x7Fu) << 1) | ((val9 >> 8) & 0x01u)),
        (uint8_t)(val9 & 0xFFu)
    };
    bool ok;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w8(bus, addr, frame[0], frame[1]);
    }
    return dfuni_rec_write(ok, st);
}

static uint16_t wolfson_fmt_reg5(dfuni_audio_fmt_t fmt, bool deemph) {
    /* 24-bit IWL=0x08 (bits 3:2 = 10) + FMT (bits 1:0) */
    uint16_t f = 0x02u; /* I2S */
    if (fmt == DFUNI_AUDIO_LJ) f = 0x01u;
    if (fmt == DFUNI_AUDIO_RJ) f = 0x00u;
    return (uint16_t)(0x08u | f | (deemph ? 0x10u : 0x00u));
}

static bool wolfson_apply_chip(const dfuni_bus_ops_t *bus,
                               const dfuni_dac_desc_t *d,
                               const dfuni_runtime_config_t *cfg,
                               bool right,
                               dfuni_driver_status_t *st) {
    const uint16_t vol = (uint16_t)(dfuni_vol_step_to_akm_att(cfg->volume_step));
    bool ok = true;

    /* Reg 0x09: Reset */
    ok &= wolfson_write9(bus, d, cfg, right, 0x09u, 0x000u, st);
    /* Reg 0x04: Soft mute ON during setup */
    ok &= wolfson_write9(bus, d, cfg, right, 0x04u, 0x008u, st);
    /* Reg 0x05: Audio format / IWL / De-emphasis */
    ok &= wolfson_write9(bus, d, cfg, right, 0x05u,
                         wolfson_fmt_reg5(cfg->audio_fmt, cfg->deemphasis_en), st);
    /* Reg 0x06: FIRSEL[2:0] (0..4) */
    ok &= wolfson_write9(bus, d, cfg, right, 0x06u,
                         (uint16_t)(cfg->internal_filter_idx % 5u), st);
    /* Reg 0x07: MODE8X (DF_BYPASS bit 6) & DSD (bit 4) */
    uint16_t reg7 = 0x000u;
    if (cfg->chip_mode == DFUNI_MODE_DF_BYPASS) reg7 |= 0x040u;
    if (cfg->audio_fmt == DFUNI_AUDIO_DSD)      reg7 |= 0x010u;
    ok &= wolfson_write9(bus, d, cfg, right, 0x07u, reg7, st);
    /* Reg 0x08: Dual-Mono DIFF_HW & phase invert */
    uint16_t reg8 = 0x000u;
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        reg8 |= right ? 0x003u : 0x001u;
    }
    if (cfg->phase_invert) reg8 |= 0x00Cu;
    ok &= wolfson_write9(bus, d, cfg, right, 0x08u, reg8, st);
    /* Reg 0x00..0x03: Volume + update bit 0x100 (LSB + MSB pair) */
    ok &= wolfson_write9(bus, d, cfg, right, 0x00u, (uint16_t)(vol | 0x100u), st);
    ok &= wolfson_write9(bus, d, cfg, right, 0x01u, (uint16_t)(vol | 0x100u), st);
    ok &= wolfson_write9(bus, d, cfg, right, 0x02u, (uint16_t)(vol | 0x100u), st);
    ok &= wolfson_write9(bus, d, cfg, right, 0x03u, (uint16_t)(vol | 0x100u), st);
    /* Reg 0x04: Release mute if unmuted */
    ok &= wolfson_write9(bus, d, cfg, right, 0x04u, cfg->muted ? 0x008u : 0x000u, st);
    return ok;
}

static bool wolfson_apply(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "wolfson_hw");
        return true;
    }
    bool ok = wolfson_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= wolfson_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool wolfson_set_volume(const dfuni_bus_ops_t *bus,
                               const dfuni_dac_desc_t *d,
                               const dfuni_runtime_config_t *cfg,
                               uint8_t vol_step,
                               dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "wolfson_hw");
        return true;
    }
    const uint16_t vol = (uint16_t)dfuni_vol_step_to_akm_att(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= wolfson_write9(bus, d, cfg, right, 0x00u, (uint16_t)(vol | 0x100u), st);
        ok &= wolfson_write9(bus, d, cfg, right, 0x01u, (uint16_t)(vol | 0x100u), st);
        ok &= wolfson_write9(bus, d, cfg, right, 0x02u, (uint16_t)(vol | 0x100u), st);
        ok &= wolfson_write9(bus, d, cfg, right, 0x03u, (uint16_t)(vol | 0x100u), st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool wolfson_set_mute(const dfuni_bus_ops_t *bus,
                             const dfuni_dac_desc_t *d,
                             const dfuni_runtime_config_t *cfg,
                             bool muted,
                             dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "wolfson_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= wolfson_write9(bus, d, cfg, (side == 1), 0x04u, muted ? 0x008u : 0x000u, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool wolfson_set_filter(const dfuni_bus_ops_t *bus,
                               const dfuni_dac_desc_t *d,
                               const dfuni_runtime_config_t *cfg,
                               uint8_t filter_idx,
                               dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "wolfson_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= wolfson_write9(bus, d, cfg, (side == 1), 0x06u, (uint16_t)(filter_idx % 5u), st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool wolfson_probe(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_driver_status_t *st) {
    (void)bus;
    (void)d;
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "wolfson_hw");
        return true;
    }
    /* Wolfson WM874x is write-only on I2C/SPI; report reachable */
    if (st) { st->chip_present = true; st->bus_ok = true; }
    return true;
}

static const char *wolfson_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return (filter_idx < 5u) ? g_wolfson_filters[filter_idx] : g_wolfson_filters[0];
}

const dfuni_vendor_driver_t g_drv_wolfson = {
    .name        = "wolfson",
    .apply       = wolfson_apply,
    .set_volume  = wolfson_set_volume,
    .set_mute    = wolfson_set_mute,
    .set_filter  = wolfson_set_filter,
    .probe       = wolfson_probe,
    .filter_name = wolfson_filter_name
};
