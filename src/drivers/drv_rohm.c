/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: ROHM MUS-IC Family (2 targets)
 *   - BD34301EKV / BD34352EKV (I2C1 0x1C/0x1D & 16-bit SPI1 [reg&0x7F, val])
 * ============================================================================ */

#include "dfuni_drivers_internal.h"

static const char *const g_rohm_filters[2] = { "Sharp", "Slow" };

static bool rohm_write_reg(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           bool right,
                           uint8_t reg,
                           uint8_t val,
                           dfuni_driver_status_t *st) {
    bool ok;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        const uint8_t frame[2] = { (uint8_t)(reg & 0x7Fu), val };
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w8(bus, addr, reg, val);
    }
    return dfuni_rec_write(ok, st);
}

static bool rohm_apply_chip(const dfuni_bus_ops_t *bus,
                            const dfuni_dac_desc_t *d,
                            const dfuni_runtime_config_t *cfg,
                            bool right,
                            dfuni_driver_status_t *st) {
    /* BD343xx volume: 0x00 = 0 dB .. 0xFF = mute */
    const uint8_t att = dfuni_vol_step_to_atten_05db(cfg->volume_step);
    bool ok = true;

    /* Reg 0x00: Software reset -> 2 ms settle -> normal */
    ok &= rohm_write_reg(bus, d, cfg, right, 0x00u, 0x00u, st);
    dfuni_bus_delay(bus, 2u);
    /* Reg 0x2A: Soft mute ON during config */
    ok &= rohm_write_reg(bus, d, cfg, right, 0x2Au, 0x03u, st);
    /* Reg 0x02: PCM/DSD + Dual-Mono */
    uint8_t reg02 = (cfg->audio_fmt == DFUNI_AUDIO_DSD) ? 0x80u : 0x00u;
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        reg02 |= right ? 0x03u : 0x01u;
    }
    ok &= rohm_write_reg(bus, d, cfg, right, 0x02u, reg02, st);
    /* Reg 0x04: I2S / LJ */
    ok &= rohm_write_reg(bus, d, cfg, right, 0x04u,
                         (cfg->audio_fmt == DFUNI_AUDIO_LJ) ? 0x01u : 0x00u, st);
    /* Reg 0x06: Sample rate / OSR */
    const uint8_t fs_code = (cfg->sample_rate_hz > 192000u) ? 0x02u :
                            (cfg->sample_rate_hz > 96000u)  ? 0x01u : 0x00u;
    ok &= rohm_write_reg(bus, d, cfg, right, 0x06u, fs_code, st);
    /* Reg 0x10: Sharp/Slow filter + FIR tuning (sound_color[1:0]) */
    const uint8_t reg10 = (uint8_t)((cfg->internal_filter_idx & 0x01u) |
                                    ((cfg->sound_color & 0x03u) << 2));
    ok &= rohm_write_reg(bus, d, cfg, right, 0x10u, reg10, st);
    /* Reg 0x20 / 0x21: L/R attenuation */
    ok &= rohm_write_reg(bus, d, cfg, right, 0x20u, att, st);
    ok &= rohm_write_reg(bus, d, cfg, right, 0x21u, att, st);
    /* Release reset & apply requested mute state */
    ok &= rohm_write_reg(bus, d, cfg, right, 0x00u, 0x01u, st);
    ok &= rohm_write_reg(bus, d, cfg, right, 0x2Au, cfg->muted ? 0x03u : 0x00u, st);
    return ok;
}

static bool rohm_apply(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       const dfuni_runtime_config_t *cfg,
                       dfuni_driver_status_t *st) {
    bool ok = rohm_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= rohm_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool rohm_set_volume(const dfuni_bus_ops_t *bus,
                            const dfuni_dac_desc_t *d,
                            const dfuni_runtime_config_t *cfg,
                            uint8_t vol_step,
                            dfuni_driver_status_t *st) {
    const uint8_t att = dfuni_vol_step_to_atten_05db(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= rohm_write_reg(bus, d, cfg, right, 0x20u, att, st);
        ok &= rohm_write_reg(bus, d, cfg, right, 0x21u, att, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool rohm_set_mute(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool muted,
                          dfuni_driver_status_t *st) {
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= rohm_write_reg(bus, d, cfg, (side == 1), 0x2Au, muted ? 0x03u : 0x00u, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool rohm_set_filter(const dfuni_bus_ops_t *bus,
                            const dfuni_dac_desc_t *d,
                            const dfuni_runtime_config_t *cfg,
                            uint8_t filter_idx,
                            dfuni_driver_status_t *st) {
    const uint8_t reg10 = (uint8_t)((filter_idx & 0x01u) |
                                    ((cfg->sound_color & 0x03u) << 2));
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= rohm_write_reg(bus, d, cfg, (side == 1), 0x10u, reg10, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool rohm_probe(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       const dfuni_runtime_config_t *cfg,
                       dfuni_driver_status_t *st) {
    (void)d;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        if (st) { st->chip_present = true; st->bus_ok = true; }
        return true;
    }
    uint8_t val = 0u;
    const bool ok = dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, 0x01u, &val);
    if (st) {
        st->bus_ok       = ok;
        st->chip_present = ok;
        st->chip_id_raw  = val;
        st->locked       = ok;
    }
    return ok;
}

static const char *rohm_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return g_rohm_filters[filter_idx & 0x01u];
}

const dfuni_vendor_driver_t g_drv_rohm = {
    .name        = "rohm_music",
    .apply       = rohm_apply,
    .set_volume  = rohm_set_volume,
    .set_mute    = rohm_set_mute,
    .set_filter  = rohm_set_filter,
    .probe       = rohm_probe,
    .filter_name = rohm_filter_name
};
