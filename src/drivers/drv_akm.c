/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: AKM Velvet Sound & AK439x Family (14 targets)
 *   - AK4414 / 4452 / 4458 / 4490EQ / 4493S / 4495S / 4497EQ / 4499EQ
 *     (I2C1 [reg, val] & 16-bit SPI1 [(chip<<6)|0x20|(reg&0x1F), val])
 *   - AK4393 / 4394 / 4395 / 4396 / 4397 / 4399 (SPI1 16-bit; AK4393 HW ok)
 * ============================================================================ */

#include "dfuni_drivers_internal.h"
#include <string.h>

static const char *const g_akm_filters[6] = {
    "Sharp Roll", "Slow Roll", "SD Sharp", "SD Slow", "SuperSlow NOS", "Low Disp"
};

static bool akm_is_439x(const dfuni_dac_desc_t *d) {
    return (strncmp(d->cli_name, "ak43", 4) == 0);
}

static bool akm_has_sound_color(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "ak4493") == 0 ||
            strcmp(d->cli_name, "ak4497") == 0 ||
            strcmp(d->cli_name, "ak4499") == 0);
}

static bool akm_write_reg(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool right,
                          uint8_t reg,
                          uint8_t val,
                          dfuni_driver_status_t *st) {
    bool ok;
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        const uint8_t chip_addr = right ? 0x01u : 0x00u;
        const uint8_t cmd = (uint8_t)((uint8_t)(chip_addr << 6) | 0x20u | (reg & 0x1Fu));
        const uint8_t frame[2] = { cmd, val };
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w8(bus, addr, reg, val);
    }
    return dfuni_rec_write(ok, st);
}

static uint8_t akm_dif_bits(dfuni_audio_fmt_t fmt) {
    switch (fmt) {
        case DFUNI_AUDIO_LJ:  return 0x02u; /* 24-bit LJ */
        case DFUNI_AUDIO_RJ:  return 0x01u; /* 24-bit RJ */
        case DFUNI_AUDIO_I2S:
        case DFUNI_AUDIO_DSD:
        default:              return 0x03u; /* 24/32-bit I2S */
    }
}

static uint8_t akm_dfs_bits(uint32_t fs_hz) {
    if (fs_hz > 192000u) return 0x02u; /* Quad speed (352.8/384k) */
    if (fs_hz > 96000u)  return 0x01u; /* Double/Quad speed */
    return 0x00u;
}

static bool akm_apply_chip(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           bool right,
                           dfuni_driver_status_t *st) {
    const uint8_t att = dfuni_vol_step_to_akm_att(cfg->volume_step);
    const uint8_t flt = cfg->internal_filter_idx;
    const uint8_t dif = akm_dif_bits(cfg->audio_fmt);
    bool ok = true;

    if (akm_is_439x(d)) {
        /* AK4393..4399: Reg 0x00 (RSTN=0), 0x01 (SMUTE/DEM/SLOW), 0x02 (DFS), 0x03/04 (ATT) */
        const uint8_t reg00_rst = (uint8_t)((uint8_t)(dif << 1) | 0x00u);
        const uint8_t reg00_run = (uint8_t)(reg00_rst | 0x01u);
        const uint8_t slow = ((flt & 0x01u) != 0u) ? 0x20u : 0x00u;
        const uint8_t dem  = cfg->deemphasis_en ? 0x00u : 0x02u; /* 01 = OFF */
        ok &= akm_write_reg(bus, d, cfg, right, 0x00u, reg00_rst, st);
        ok &= akm_write_reg(bus, d, cfg, right, 0x01u, (uint8_t)(0x01u | slow | dem), st); /* SMUTE=1 */
        ok &= akm_write_reg(bus, d, cfg, right, 0x02u, akm_dfs_bits(cfg->sample_rate_hz), st);
        ok &= akm_write_reg(bus, d, cfg, right, 0x03u, att, st);
        ok &= akm_write_reg(bus, d, cfg, right, 0x04u, att, st);
        ok &= akm_write_reg(bus, d, cfg, right, 0x00u, reg00_run, st);
        ok &= akm_write_reg(bus, d, cfg, right, 0x01u,
                            (uint8_t)((cfg->muted ? 0x01u : 0x00u) | slow | dem), st);
        return ok;
    }

    /* AK44xx Velvet Sound sequence: RSTN=0 -> configure -> RSTN=1 -> unmute */
    const uint8_t reg00_base = (uint8_t)(0x80u | (uint8_t)(dif << 1)); /* ACKS=1 */
    ok &= akm_write_reg(bus, d, cfg, right, 0x00u, reg00_base, st); /* RSTN=0 */

    /* Reg 0x01: bit0=SMUTE, bit2:1=DEM (01=OFF), bit5=SD, bit0(slow) -> bit0=SLOW on AK4490 */
    const uint8_t sd_bit   = (flt == 2u || flt == 3u) ? 0x20u : 0x00u;
    const uint8_t slow_bit = (flt == 1u || flt == 3u) ? 0x01u : 0x00u;
    const uint8_t dem_bits = cfg->deemphasis_en ? 0x00u : 0x02u;
    ok &= akm_write_reg(bus, d, cfg, right, 0x01u,
                        (uint8_t)(0x01u | sd_bit | dem_bits | slow_bit), st);

    /* Reg 0x02: DP (DSD), MONO (bit 3), SELLR (bit 1) */
    uint8_t reg02 = 0x00u;
    if (cfg->audio_fmt == DFUNI_AUDIO_DSD) reg02 |= 0x80u;
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        reg02 |= 0x08u; /* MONO */
        if (right) reg02 |= 0x02u; /* SELLR=1 (Right) */
    }
    ok &= akm_write_reg(bus, d, cfg, right, 0x02u, reg02, st);

    /* Reg 0x03 / 0x04: Lch / Rch ATT (0xFF = 0 dB .. 0x00 = mute) */
    ok &= akm_write_reg(bus, d, cfg, right, 0x03u, att, st);
    ok &= akm_write_reg(bus, d, cfg, right, 0x04u, att, st);

    /* Reg 0x05: SSLOW (NOS, bit 0), INVL/INVR (bits 6/7), DFS2 (bit 1) */
    const uint8_t sslow = (flt == 4u || cfg->chip_mode == DFUNI_MODE_DIRECT_NOS) ? 0x01u : 0x00u;
    const uint8_t inv   = cfg->phase_invert ? 0xC0u : 0x00u;
    const uint8_t dfs2  = (cfg->sample_rate_hz > 192000u) ? 0x02u : 0x00u;
    ok &= akm_write_reg(bus, d, cfg, right, 0x05u, (uint8_t)(sslow | inv | dfs2), st);

    /* Reg 0x07: SYNCE (bit 0) for Dual-Mono sync */
    ok &= akm_write_reg(bus, d, cfg, right, 0x07u,
                        (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) ? 0x01u : 0x00u, st);

    /* Reg 0x08: Sound Color SC[1:0] on AK4493S / AK4497EQ / AK4499EQ */
    if (akm_has_sound_color(d)) {
        ok &= akm_write_reg(bus, d, cfg, right, 0x08u, (uint8_t)(cfg->sound_color & 0x03u), st);
    }

    /* Release reset RSTN=1 and apply requested mute state */
    ok &= akm_write_reg(bus, d, cfg, right, 0x00u, (uint8_t)(reg00_base | 0x01u), st);
    ok &= akm_write_reg(bus, d, cfg, right, 0x01u,
                        (uint8_t)((cfg->muted ? 0x01u : 0x00u) | sd_bit | dem_bits), st);
    return ok;
}

static bool akm_apply(const dfuni_bus_ops_t *bus,
                      const dfuni_dac_desc_t *d,
                      const dfuni_runtime_config_t *cfg,
                      dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "akm_hw");
        return true;
    }
    bool ok = akm_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= akm_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool akm_set_volume(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           uint8_t vol_step,
                           dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "akm_hw");
        return true;
    }
    const uint8_t att = dfuni_vol_step_to_akm_att(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= akm_write_reg(bus, d, cfg, right, 0x03u, att, st);
        ok &= akm_write_reg(bus, d, cfg, right, 0x04u, att, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool akm_set_mute(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         bool muted,
                         dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "akm_hw");
        return true;
    }
    const uint8_t flt = cfg->internal_filter_idx;
    const uint8_t sd_bit   = (flt == 2u || flt == 3u) ? 0x20u : 0x00u;
    const uint8_t dem_bits = cfg->deemphasis_en ? 0x00u : 0x02u;
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        ok &= akm_write_reg(bus, d, cfg, (side == 1), 0x01u,
                            (uint8_t)((muted ? 0x01u : 0x00u) | sd_bit | dem_bits), st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool akm_set_filter(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           uint8_t filter_idx,
                           dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "akm_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    const uint8_t sd_bit = (filter_idx == 2u || filter_idx == 3u) ? 0x20u : 0x00u;
    const uint8_t dem_bits = cfg->deemphasis_en ? 0x00u : 0x02u;
    const uint8_t sslow = (filter_idx == 4u || cfg->chip_mode == DFUNI_MODE_DIRECT_NOS) ? 0x01u : 0x00u;
    const uint8_t inv   = cfg->phase_invert ? 0xC0u : 0x00u;
    const uint8_t dfs2  = (cfg->sample_rate_hz > 192000u) ? 0x02u : 0x00u;
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= akm_write_reg(bus, d, cfg, right, 0x01u,
                            (uint8_t)((cfg->muted ? 0x01u : 0x00u) | sd_bit | dem_bits), st);
        if (!akm_is_439x(d)) {
            ok &= akm_write_reg(bus, d, cfg, right, 0x05u, (uint8_t)(sslow | inv | dfs2), st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool akm_probe(const dfuni_bus_ops_t *bus,
                      const dfuni_dac_desc_t *d,
                      const dfuni_runtime_config_t *cfg,
                      dfuni_driver_status_t *st) {
    (void)d;
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "akm_hw");
        return true;
    }
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        if (st) { st->chip_present = true; st->bus_ok = true; }
        return true;
    }
    uint8_t val = 0u;
    const bool ok = dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, 0x00u, &val);
    if (st) {
        st->bus_ok       = ok;
        st->chip_present = ok;
        st->chip_id_raw  = val;
        st->locked       = ok && ((val & 0x01u) != 0u);
    }
    return ok;
}

static const char *akm_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return (filter_idx < 6u) ? g_akm_filters[filter_idx] : g_akm_filters[0];
}

const dfuni_vendor_driver_t g_drv_akm = {
    .name        = "akm_velvet",
    .apply       = akm_apply,
    .set_volume  = akm_set_volume,
    .set_mute    = akm_set_mute,
    .set_filter  = akm_set_filter,
    .probe       = akm_probe,
    .filter_name = akm_filter_name
};
