/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: ESS Sabre Family (9 targets)
 *   - ES9039PRO / ES9039Q2M (HyperStream IV, I2C1 + 3-byte SPI1)
 *   - ES9026PRO / ES9028PRO / ES9038PRO / ES9038Q2M / ES9068AS (I2C1)
 *   - ES9018S / ES9018K2M (I2C1)
 * ============================================================================ */

#include "dfuni_drivers_internal.h"
#include <string.h>

static const char *const g_ess_filters[8] = {
    "Lin Fast", "Lin Slow", "Min Fast", "Min Slow",
    "Apodizing", "Corr Min", "Brickwall", "Hybrid/NOS"
};

static bool ess_is_9039(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "es9039pro") == 0 ||
            strcmp(d->cli_name, "es9039q2m") == 0);
}

static bool ess_is_9018(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "es9018s") == 0 ||
            strcmp(d->cli_name, "es9018k2m") == 0);
}

static bool ess_write_reg(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool right,
                          uint8_t reg,
                          uint8_t val,
                          dfuni_driver_status_t *st) {
    bool ok;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        /* ESS 9039 3-byte SPI write: [CMD=0x01 write, REG, VAL] */
        const uint8_t frame[3] = { 0x01u, reg, val };
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w8(bus, addr, reg, val);
    }
    return dfuni_rec_write(ok, st);
}

static uint8_t ess_fmt_code(dfuni_audio_fmt_t fmt) {
    switch (fmt) {
        case DFUNI_AUDIO_LJ:  return 1u;
        case DFUNI_AUDIO_RJ:  return 2u;
        case DFUNI_AUDIO_DSD: return 3u;
        case DFUNI_AUDIO_I2S:
        default:              return 0u;
    }
}

static bool ess_apply_chip(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           bool right,
                           dfuni_driver_status_t *st) {
    const uint8_t att = dfuni_vol_step_to_atten_05db(cfg->volume_step);
    const uint8_t flt = (uint8_t)(cfg->internal_filter_idx & 0x07u);
    const uint8_t c2_lo = (uint8_t)((uint16_t)cfg->thd_comp_c2 & 0xFFu);
    const uint8_t c2_hi = (uint8_t)(((uint16_t)cfg->thd_comp_c2 >> 8) & 0xFFu);
    const uint8_t c3_lo = (uint8_t)((uint16_t)cfg->thd_comp_c3 & 0xFFu);
    const uint8_t c3_hi = (uint8_t)(((uint16_t)cfg->thd_comp_c3 >> 8) & 0xFFu);
    bool ok = true;

    if (ess_is_9039(d)) {
        /* Soft reset & enable DAC core */
        ok &= ess_write_reg(bus, d, cfg, right, 0x00u, 0x80u, st);
        dfuni_bus_delay(bus, 2u);
        ok &= ess_write_reg(bus, d, cfg, right, 0x00u, 0x02u, st);
        /* Mute during reconfiguration */
        ok &= ess_write_reg(bus, d, cfg, right, 0x56u, 0xFFu, st);
        /* Reg 0x39: TDM/Input format [1:0] + 32-bit word length */
        ok &= ess_write_reg(bus, d, cfg, right, 0x39u,
                            (uint8_t)(0x80u | ess_fmt_code(cfg->audio_fmt)), st);
        /* Reg 0x58: Filter preset [2:0], bit 3 = OSF bypass on DF_BYPASS */
        const uint8_t reg58 = (uint8_t)(flt | ((cfg->chip_mode == DFUNI_MODE_DF_BYPASS) ? 0x08u : 0x00u));
        ok &= ess_write_reg(bus, d, cfg, right, 0x58u, reg58, st);
        /* Reg 0x4A..0x51: Volume across 8 DAC channels */
        for (uint8_t ch = 0u; ch < 8u; ++ch) {
            ok &= ess_write_reg(bus, d, cfg, right, (uint8_t)(0x4Au + ch), att, st);
        }
        /* Reg 0x5B..0x5E: THD C2/C3 compensation */
        ok &= ess_write_reg(bus, d, cfg, right, 0x5Bu, c2_lo, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x5Cu, c2_hi, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x5Du, c3_lo, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x5Eu, c3_hi, st);
        /* Release mute if not muted */
        ok &= ess_write_reg(bus, d, cfg, right, 0x56u, cfg->muted ? 0xFFu : 0x00u, st);
        return ok;
    }

    if (ess_is_9018(d)) {
        ok &= ess_write_reg(bus, d, cfg, right, 0x00u, 0x01u, st); /* Soft reset */
        dfuni_bus_delay(bus, 2u);
        ok &= ess_write_reg(bus, d, cfg, right, 0x00u, 0x00u, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x01u,
                            (uint8_t)(0x80u | ess_fmt_code(cfg->audio_fmt)), st);
        const uint8_t reg07 = (uint8_t)((uint8_t)(flt << 5) | 0x01u); /* Muted during setup */
        ok &= ess_write_reg(bus, d, cfg, right, 0x07u, reg07, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x0Cu, (uint8_t)((cfg->dpll_bandwidth & 0x0Fu) << 4), st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x0Fu, att, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x10u, att, st);
        ok &= ess_write_reg(bus, d, cfg, right, 0x07u,
                            (uint8_t)((uint8_t)(flt << 5) | (cfg->muted ? 0x01u : 0x00u)), st);
        return ok;
    }

    /* ES9026PRO / ES9028PRO / ES9038PRO / ES9038Q2M / ES9068AS */
    ok &= ess_write_reg(bus, d, cfg, right, 0x00u, 0x01u, st); /* Soft reset */
    dfuni_bus_delay(bus, 2u);
    ok &= ess_write_reg(bus, d, cfg, right, 0x00u, 0x00u, st);
    /* Reg 0x01: Input selection (auto-detect PCM/DSD + format) */
    const uint8_t reg01 = (cfg->audio_fmt == DFUNI_AUDIO_DSD)
                              ? 0x03u
                              : (uint8_t)(0x80u | (uint8_t)((ess_fmt_code(cfg->audio_fmt) & 0x03u) << 4));
    ok &= ess_write_reg(bus, d, cfg, right, 0x01u, reg01, st);
    /* Reg 0x07: Filter [7:5] + mute bit 0 */
    ok &= ess_write_reg(bus, d, cfg, right, 0x07u, (uint8_t)((uint8_t)(flt << 5) | 0x01u), st);
    /* Reg 0x0A: Slave mode (BCK/LRCK supplied externally) */
    ok &= ess_write_reg(bus, d, cfg, right, 0x0Au, 0x00u, st);
    /* Reg 0x0C: DPLL bandwidth (PCM [7:4]) */
    ok &= ess_write_reg(bus, d, cfg, right, 0x0Cu, (uint8_t)((cfg->dpll_bandwidth & 0x0Fu) << 4), st);
    /* Reg 0x0F: Master volume (0x00 = 0 dB .. 0xFF = -127.5 dB) */
    ok &= ess_write_reg(bus, d, cfg, right, 0x0Fu, att, st);
    /* Reg 0x16..0x19: THD C2/C3 compensation */
    ok &= ess_write_reg(bus, d, cfg, right, 0x16u, c2_lo, st);
    ok &= ess_write_reg(bus, d, cfg, right, 0x17u, c2_hi, st);
    ok &= ess_write_reg(bus, d, cfg, right, 0x18u, c3_lo, st);
    ok &= ess_write_reg(bus, d, cfg, right, 0x19u, c3_hi, st);
    /* Reg 0x24: Dual-Mono channel map (0x00 = L, 0xFF = R) */
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= ess_write_reg(bus, d, cfg, right, 0x24u, right ? 0xFFu : 0x00u, st);
    }
    /* Reg 0x25: OSF bypass (bit 7) on DF_BYPASS */
    ok &= ess_write_reg(bus, d, cfg, right, 0x25u,
                        (cfg->chip_mode == DFUNI_MODE_DF_BYPASS) ? 0x80u : 0x00u, st);
    /* Restore requested mute state */
    ok &= ess_write_reg(bus, d, cfg, right, 0x07u,
                        (uint8_t)((uint8_t)(flt << 5) | (cfg->muted ? 0x01u : 0x00u)), st);
    return ok;
}

static bool ess_apply(const dfuni_bus_ops_t *bus,
                      const dfuni_dac_desc_t *d,
                      const dfuni_runtime_config_t *cfg,
                      dfuni_driver_status_t *st) {
    bool ok = ess_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= ess_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ess_set_volume(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           uint8_t vol_step,
                           dfuni_driver_status_t *st) {
    const uint8_t att = dfuni_vol_step_to_atten_05db(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ess_is_9039(d)) {
            for (uint8_t ch = 0u; ch < 8u; ++ch) {
                ok &= ess_write_reg(bus, d, cfg, right, (uint8_t)(0x4Au + ch), att, st);
            }
        } else if (ess_is_9018(d)) {
            ok &= ess_write_reg(bus, d, cfg, right, 0x0Fu, att, st);
            ok &= ess_write_reg(bus, d, cfg, right, 0x10u, att, st);
        } else {
            ok &= ess_write_reg(bus, d, cfg, right, 0x0Fu, att, st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ess_set_mute(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         bool muted,
                         dfuni_driver_status_t *st) {
    const uint8_t flt = (uint8_t)(cfg->internal_filter_idx & 0x07u);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ess_is_9039(d)) {
            ok &= ess_write_reg(bus, d, cfg, right, 0x56u, muted ? 0xFFu : 0x00u, st);
        } else {
            ok &= ess_write_reg(bus, d, cfg, right, 0x07u,
                                (uint8_t)((uint8_t)(flt << 5) | (muted ? 0x01u : 0x00u)), st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ess_set_filter(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           uint8_t filter_idx,
                           dfuni_driver_status_t *st) {
    const uint8_t flt = (uint8_t)(filter_idx & 0x07u);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ess_is_9039(d)) {
            const uint8_t reg58 = (uint8_t)(flt | ((cfg->chip_mode == DFUNI_MODE_DF_BYPASS) ? 0x08u : 0x00u));
            ok &= ess_write_reg(bus, d, cfg, right, 0x58u, reg58, st);
        } else {
            ok &= ess_write_reg(bus, d, cfg, right, 0x07u,
                                (uint8_t)((uint8_t)(flt << 5) | (cfg->muted ? 0x01u : 0x00u)), st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ess_probe(const dfuni_bus_ops_t *bus,
                      const dfuni_dac_desc_t *d,
                      const dfuni_runtime_config_t *cfg,
                      dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        /* Write-only SPI path in current HAL; assume reachable if not failing */
        if (st) { st->chip_present = true; st->bus_ok = true; }
        return true;
    }
    const uint8_t reg = ess_is_9039(d) ? 0xE1u : 0x40u;
    uint8_t val = 0u;
    const bool ok = dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, reg, &val);
    if (st) {
        st->bus_ok       = ok;
        st->chip_present = ok;
        st->chip_id_raw  = val;
        st->locked       = ok && ((val & 0x01u) != 0u);
    }
    return ok;
}

static const char *ess_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return g_ess_filters[filter_idx & 0x07u];
}

const dfuni_vendor_driver_t g_drv_ess = {
    .name        = "ess_sabre",
    .apply       = ess_apply,
    .set_volume  = ess_set_volume,
    .set_mute    = ess_set_mute,
    .set_filter  = ess_set_filter,
    .probe       = ess_probe,
    .filter_name = ess_filter_name
};
