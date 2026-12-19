/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: TI / Burr-Brown Delta-Sigma Family (8 targets)
 *   - HW-strapped: PCM1794A, PCM1798 (zero bus writes)
 *   - I2C1 / SPI1: PCM1791A, PCM1792A, PCM1795, PCM1796
 *   - SPI1-only:   PCM1730, PCM1738
 * ============================================================================ */

#include "dfuni_drivers_internal.h"

static const char *const g_ti_filters[2] = { "Sharp", "Slow" };

static bool ti_write_reg(const dfuni_bus_ops_t *bus,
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

static uint8_t ti_fmt_bits(dfuni_audio_fmt_t fmt) {
    switch (fmt) {
        case DFUNI_AUDIO_LJ:  return 0x03u; /* 24-bit LJ */
        case DFUNI_AUDIO_RJ:  return 0x02u; /* 24-bit RJ */
        case DFUNI_AUDIO_I2S:
        case DFUNI_AUDIO_DSD:
        default:              return 0x05u; /* 24-bit I2S */
    }
}

static bool ti_apply_chip(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool right,
                          dfuni_driver_status_t *st) {
    /* PCM179x / 173x attenuation: 0xFF = 0 dB .. 0x00 = mute */
    const uint8_t att = dfuni_vol_step_to_akm_att(cfg->volume_step);
    const uint8_t fmt = ti_fmt_bits(cfg->audio_fmt);
    bool ok = true;

    /* Reg 0x10 / 0x11: Left / Right digital attenuation */
    ok &= ti_write_reg(bus, d, cfg, right, 0x10u, att, st);
    ok &= ti_write_reg(bus, d, cfg, right, 0x11u, att, st);

    /* Reg 0x12: ATLD=1 (bit 7), FMT[2:0] (bits 6:4), DME (bit 1), MUTE (bit 0) */
    const uint8_t reg12_base = (uint8_t)(0x80u | (uint8_t)(fmt << 4) |
                                         (cfg->deemphasis_en ? 0x02u : 0x00u));
    ok &= ti_write_reg(bus, d, cfg, right, 0x12u, (uint8_t)(reg12_base | 0x01u), st);

    /* Reg 0x13: REV (bit 7), FLT (bit 1: 0=Sharp, 1=Slow) */
    const uint8_t reg13 = (uint8_t)((cfg->phase_invert ? 0x80u : 0x00u) |
                                    ((cfg->internal_filter_idx & 0x01u) ? 0x02u : 0x00u));
    ok &= ti_write_reg(bus, d, cfg, right, 0x13u, reg13, st);

    /* Reg 0x14: DSD (bit 5), DFTH (bit 4), MONO (bit 3), CHSL (bit 2: 0=L, 1=R) */
    uint8_t reg14 = 0x00u;
    if (cfg->audio_fmt == DFUNI_AUDIO_DSD)     reg14 |= 0x20u;
    if (cfg->chip_mode == DFUNI_MODE_DF_BYPASS) reg14 |= 0x10u;
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        reg14 |= 0x08u;
        if (right) reg14 |= 0x04u;
    }
    ok &= ti_write_reg(bus, d, cfg, right, 0x14u, reg14, st);

    /* Release mute if unmuted */
    ok &= ti_write_reg(bus, d, cfg, right, 0x12u,
                       (uint8_t)(reg12_base | (cfg->muted ? 0x01u : 0x00u)), st);
    return ok;
}

static bool ti_apply(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        return true;
    }
    bool ok = ti_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= ti_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ti_set_volume(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t vol_step,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        return true;
    }
    const uint8_t att = dfuni_vol_step_to_akm_att(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= ti_write_reg(bus, d, cfg, right, 0x10u, att, st);
        ok &= ti_write_reg(bus, d, cfg, right, 0x11u, att, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ti_set_mute(const dfuni_bus_ops_t *bus,
                        const dfuni_dac_desc_t *d,
                        const dfuni_runtime_config_t *cfg,
                        bool muted,
                        dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        return true;
    }
    const uint8_t fmt = ti_fmt_bits(cfg->audio_fmt);
    const uint8_t reg12 = (uint8_t)(0x80u | (uint8_t)(fmt << 4) |
                                    (cfg->deemphasis_en ? 0x02u : 0x00u) |
                                    (muted ? 0x01u : 0x00u));
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= ti_write_reg(bus, d, cfg, (side == 1), 0x12u, reg12, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ti_set_filter(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        return true;
    }
    const uint8_t reg13 = (uint8_t)((cfg->phase_invert ? 0x80u : 0x00u) |
                                    ((filter_idx & 0x01u) ? 0x02u : 0x00u));
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= ti_write_reg(bus, d, cfg, (side == 1), 0x13u, reg13, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ti_probe(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    (void)d;
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        return true;
    }
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        if (st) { st->chip_present = true; st->bus_ok = true; }
        return true;
    }
    uint8_t val = 0u;
    const bool ok = dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, 0x17u, &val);
    if (st) {
        st->bus_ok       = ok;
        st->chip_present = ok;
        st->chip_id_raw  = val;
        st->locked       = ok;
    }
    return ok;
}

static const char *ti_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return g_ti_filters[filter_idx & 0x01u];
}

const dfuni_vendor_driver_t g_drv_ti_bb = {
    .name        = "ti_burrbrown",
    .apply       = ti_apply,
    .set_volume  = ti_set_volume,
    .set_mute    = ti_set_mute,
    .set_filter  = ti_set_filter,
    .probe       = ti_probe,
    .filter_name = ti_filter_name
};
