/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: Cirrus Logic / Crystal Semiconductor Family (11 targets)
 *   - HW-strapped: CS4329, CS4390 (zero bus writes)
 *   - Classic 8-bit: CS4391A, CS4392, CS4396, CS4397, CS4398, CS43122
 *     (I2C1 [reg, val] & 3-byte SPI1 [(addr<<1), reg, val])
 *   - MasterHIFI 16-bit paged: CS4399, CS43131, CS43198
 *     (I2C1 [reg_hi, reg_lo, val] & 4-byte SPI1 [0x00, reg_hi, reg_lo, val])
 * ============================================================================ */

#include "dfuni_drivers_internal.h"
#include <string.h>

static const char *const g_cirrus_filters[5] = {
    "Fast Linear", "Slow Linear", "Fast MinPh", "Slow MinPh", "NOS"
};

static bool cirrus_is_masterhifi(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "cs4399") == 0 ||
            strcmp(d->cli_name, "cs43131") == 0 ||
            strcmp(d->cli_name, "cs43198") == 0);
}

static bool cirrus_write8(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool right,
                          uint8_t reg,
                          uint8_t val,
                          dfuni_driver_status_t *st) {
    bool ok;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        const uint8_t chip_addr = right ? (uint8_t)(d->i2c_addr_7bit + 1u) : d->i2c_addr_7bit;
        const uint8_t frame[3] = { (uint8_t)((chip_addr << 1) & 0xFEu), reg, val };
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w8(bus, addr, reg, val);
    }
    return dfuni_rec_write(ok, st);
}

static bool cirrus_write16(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           bool right,
                           uint16_t reg16,
                           uint8_t val,
                           dfuni_driver_status_t *st) {
    bool ok;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        const uint8_t frame[4] = {
            0x00u,
            (uint8_t)((reg16 >> 8) & 0xFFu),
            (uint8_t)(reg16 & 0xFFu),
            val
        };
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w16(bus, addr, reg16, val);
    }
    return dfuni_rec_write(ok, st);
}

static uint8_t cirrus_classic_dif(dfuni_audio_fmt_t fmt) {
    switch (fmt) {
        case DFUNI_AUDIO_LJ:  return 0x00u;
        case DFUNI_AUDIO_RJ:  return 0x02u;
        case DFUNI_AUDIO_I2S:
        case DFUNI_AUDIO_DSD:
        default:              return 0x01u;
    }
}

static uint8_t cirrus_classic_fm(uint32_t fs_hz) {
    if (fs_hz > 100000u) return 0x02u; /* Quad speed */
    if (fs_hz > 50000u)  return 0x01u; /* Double speed */
    return 0x00u;                      /* Single speed */
}

static bool cirrus_apply_chip(const dfuni_bus_ops_t *bus,
                              const dfuni_dac_desc_t *d,
                              const dfuni_runtime_config_t *cfg,
                              bool right,
                              dfuni_driver_status_t *st) {
    const uint8_t att = dfuni_vol_step_to_atten_05db(cfg->volume_step);
    bool ok = true;

    if (cirrus_is_masterhifi(d)) {
        /* MasterHIFI 16-bit paged: power down -> configure -> power up */
        ok &= cirrus_write16(bus, d, cfg, right, 0x1000u, 0x01u, st); /* PDN=1 */
        const uint8_t rate_code = (cfg->sample_rate_hz > 192000u) ? 0x04u :
                                  (cfg->sample_rate_hz > 96000u)  ? 0x02u : 0x00u;
        ok &= cirrus_write16(bus, d, cfg, right, 0x2000u, rate_code, st);
        const uint8_t fmt_code = (cfg->audio_fmt == DFUNI_AUDIO_DSD) ? 0x03u :
                                 (cfg->audio_fmt == DFUNI_AUDIO_LJ)  ? 0x00u : 0x01u;
        ok &= cirrus_write16(bus, d, cfg, right, 0x2001u, fmt_code, st);
        const uint8_t flt = (cfg->chip_mode == DFUNI_MODE_DIRECT_NOS)
                                ? 4u
                                : (uint8_t)(cfg->internal_filter_idx % 5u);
        ok &= cirrus_write16(bus, d, cfg, right, 0x2005u, flt, st);
        ok &= cirrus_write16(bus, d, cfg, right, 0x2006u, att, st);
        ok &= cirrus_write16(bus, d, cfg, right, 0x2007u, att, st);
        const uint8_t mute_inv = (uint8_t)((cfg->muted ? 0x03u : 0x00u) |
                                           (cfg->phase_invert ? 0x0Cu : 0x00u));
        ok &= cirrus_write16(bus, d, cfg, right, 0x2008u, mute_inv, st);
        ok &= cirrus_write16(bus, d, cfg, right, 0x1000u, 0x00u, st); /* PDN=0 */
        return ok;
    }

    /* Classic CS4398 / CS439x 8-bit register map */
    ok &= cirrus_write8(bus, d, cfg, right, 0x08u, 0xC0u, st); /* CPEN=1, PDN=1 */
    const uint8_t reg02 = (uint8_t)((uint8_t)(cirrus_classic_dif(cfg->audio_fmt) << 4) |
                                    cirrus_classic_fm(cfg->sample_rate_hz) |
                                    (cfg->deemphasis_en ? 0x08u : 0x00u));
    ok &= cirrus_write8(bus, d, cfg, right, 0x02u, reg02, st);
    const uint8_t atapi = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO)
                              ? (right ? 0x06u : 0x09u)
                              : 0x09u;
    ok &= cirrus_write8(bus, d, cfg, right, 0x03u, atapi, st);
    ok &= cirrus_write8(bus, d, cfg, right, 0x04u, cfg->muted ? 0xC0u : 0x00u, st);
    ok &= cirrus_write8(bus, d, cfg, right, 0x05u, att, st);
    ok &= cirrus_write8(bus, d, cfg, right, 0x06u, att, st);
    const uint8_t reg07 = (uint8_t)(((cfg->internal_filter_idx & 0x01u) << 2) |
                                    (cfg->phase_invert ? 0xC0u : 0x00u));
    ok &= cirrus_write8(bus, d, cfg, right, 0x07u, reg07, st);
    ok &= cirrus_write8(bus, d, cfg, right, 0x08u, 0x80u, st); /* CPEN=1, PDN=0 */
    return ok;
}

static bool cirrus_apply(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "cirrus_hw");
        return true;
    }
    bool ok = cirrus_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= cirrus_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool cirrus_set_volume(const dfuni_bus_ops_t *bus,
                              const dfuni_dac_desc_t *d,
                              const dfuni_runtime_config_t *cfg,
                              uint8_t vol_step,
                              dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "cirrus_hw");
        return true;
    }
    const uint8_t att = dfuni_vol_step_to_atten_05db(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (cirrus_is_masterhifi(d)) {
            ok &= cirrus_write16(bus, d, cfg, right, 0x2006u, att, st);
            ok &= cirrus_write16(bus, d, cfg, right, 0x2007u, att, st);
        } else {
            ok &= cirrus_write8(bus, d, cfg, right, 0x05u, att, st);
            ok &= cirrus_write8(bus, d, cfg, right, 0x06u, att, st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool cirrus_set_mute(const dfuni_bus_ops_t *bus,
                            const dfuni_dac_desc_t *d,
                            const dfuni_runtime_config_t *cfg,
                            bool muted,
                            dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "cirrus_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (cirrus_is_masterhifi(d)) {
            const uint8_t val = (uint8_t)((muted ? 0x03u : 0x00u) |
                                          (cfg->phase_invert ? 0x0Cu : 0x00u));
            ok &= cirrus_write16(bus, d, cfg, right, 0x2008u, val, st);
        } else {
            ok &= cirrus_write8(bus, d, cfg, right, 0x04u, muted ? 0xC0u : 0x00u, st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool cirrus_set_filter(const dfuni_bus_ops_t *bus,
                              const dfuni_dac_desc_t *d,
                              const dfuni_runtime_config_t *cfg,
                              uint8_t filter_idx,
                              dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "cirrus_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (cirrus_is_masterhifi(d)) {
            ok &= cirrus_write16(bus, d, cfg, right, 0x2005u, (uint8_t)(filter_idx % 5u), st);
        } else {
            const uint8_t val = (uint8_t)(((filter_idx & 0x01u) << 2) |
                                          (cfg->phase_invert ? 0xC0u : 0x00u));
            ok &= cirrus_write8(bus, d, cfg, right, 0x07u, val, st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool cirrus_probe(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "cirrus_hw");
        return true;
    }
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        if (st) { st->chip_present = true; st->bus_ok = true; }
        return true;
    }
    uint8_t val = 0u;
    const bool ok = cirrus_is_masterhifi(d)
                        ? dfuni_bus_i2c_r16(bus, cfg->i2c_addr_7bit, 0x0001u, &val)
                        : dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, 0x01u, &val);
    if (st) {
        st->bus_ok       = ok;
        st->chip_present = ok;
        st->chip_id_raw  = val;
        st->locked       = ok;
    }
    return ok;
}

static const char *cirrus_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return (filter_idx < 5u) ? g_cirrus_filters[filter_idx] : g_cirrus_filters[0];
}

const dfuni_vendor_driver_t g_drv_cirrus = {
    .name        = "cirrus_crystal",
    .apply       = cirrus_apply,
    .set_volume  = cirrus_set_volume,
    .set_mute    = cirrus_set_mute,
    .set_filter  = cirrus_set_filter,
    .probe       = cirrus_probe,
    .filter_name = cirrus_filter_name
};
