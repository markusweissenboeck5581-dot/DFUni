/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: Analog Devices Delta-Sigma Family (5 targets)
 *   - HW-strapped: AD1853, AD1854 (zero bus writes)
 *   - SPI1 16-bit: AD1955 (bits[15:14] reg 0..3, 14-bit linear volume)
 *   - SPI1 16-bit: AD1852, AD1855 (14-bit linear volume + control word)
 * ============================================================================ */

#include "dfuni_drivers_internal.h"
#include <string.h>

static const char *const g_ad_filters[2] = { "Sharp", "Slow" };

static bool ad_is_1955(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "ad1955") == 0);
}

static bool ad_write16(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       bool right,
                       uint16_t word,
                       dfuni_driver_status_t *st) {
    const uint8_t frame[2] = {
        (uint8_t)((word >> 8) & 0xFFu),
        (uint8_t)(word & 0xFFu)
    };
    const bool ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                                    dfuni_spi_baud_for_dac(d), 0u);
    return dfuni_rec_write(ok, st);
}

static uint16_t ad1955_reg0(const dfuni_runtime_config_t *cfg, bool muted) {
    uint16_t r = 0x0000u; /* bits[15:14] = 00 => Reg 0 */
    if (cfg->sample_rate_hz > 100000u)      r |= (uint16_t)(2u << 12); /* 192k */
    else if (cfg->sample_rate_hz > 50000u)  r |= (uint16_t)(1u << 12); /* 96k */
    if (cfg->audio_fmt == DFUNI_AUDIO_DSD)      r |= (uint16_t)(1u << 10);
    else if (cfg->audio_fmt == DFUNI_AUDIO_LJ)  r |= (uint16_t)(1u << 8);
    else if (cfg->audio_fmt == DFUNI_AUDIO_RJ)  r |= (uint16_t)(2u << 8);
    if (cfg->chip_mode == DFUNI_MODE_DF_BYPASS) r |= (1u << 6); /* External DF bypass */
    if (muted)                                  r |= (1u << 5); /* Mute */
    if (cfg->deemphasis_en)                     r |= (1u << 3);
    return r;
}

static uint16_t ad1955_reg1(const dfuni_runtime_config_t *cfg, bool right, uint8_t filter_idx) {
    uint16_t r = 0x4000u; /* bits[15:14] = 01 => Reg 1 */
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        r |= (1u << 10); /* Mono enable */
        if (right) r |= (1u << 9); /* Right channel select */
    }
    if (cfg->phase_invert)        r |= (1u << 8);
    if ((filter_idx & 0x01u) != 0u) r |= (1u << 6); /* Slow roll-off */
    return r;
}

static bool ad_apply_chip(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool right,
                          dfuni_driver_status_t *st) {
    const uint16_t vol14 = dfuni_vol_step_to_linear14(cfg->volume_step);
    bool ok = true;

    if (ad_is_1955(d)) {
        /* Mute during setup, write regs, restore mute */
        ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, true), st);
        ok &= ad_write16(bus, d, right, ad1955_reg1(cfg, right, cfg->internal_filter_idx), st);
        ok &= ad_write16(bus, d, right, (uint16_t)(0x8000u | (vol14 & 0x3FFFu)), st); /* Reg 2: L vol */
        ok &= ad_write16(bus, d, right, (uint16_t)(0xC000u | (vol14 & 0x3FFFu)), st); /* Reg 3: R vol */
        ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, cfg->muted), st);
        return ok;
    }

    /* AD1852 / AD1855: [15:14]=00 Control, 10 L-vol, 11 R-vol */
    uint16_t ctrl = 0x0000u;
    if (cfg->audio_fmt == DFUNI_AUDIO_LJ) ctrl |= (1u << 4);
    if (cfg->audio_fmt == DFUNI_AUDIO_RJ) ctrl |= (2u << 4);
    if (cfg->deemphasis_en)               ctrl |= (1u << 2);
    if ((cfg->internal_filter_idx & 0x01u) != 0u) ctrl |= (1u << 1);
    ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | 0x01u), st); /* Muted */
    ok &= ad_write16(bus, d, right, (uint16_t)(0x8000u | (vol14 & 0x3FFFu)), st);
    ok &= ad_write16(bus, d, right, (uint16_t)(0xC000u | (vol14 & 0x3FFFu)), st);
    ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | (cfg->muted ? 0x01u : 0x00u)), st);
    return ok;
}

static bool ad_apply(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        return true;
    }
    bool ok = ad_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= ad_apply_chip(bus, d, cfg, true, st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ad_set_volume(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t vol_step,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        return true;
    }
    const uint16_t vol14 = dfuni_vol_step_to_linear14(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= ad_write16(bus, d, right, (uint16_t)(0x8000u | (vol14 & 0x3FFFu)), st);
        ok &= ad_write16(bus, d, right, (uint16_t)(0xC000u | (vol14 & 0x3FFFu)), st);
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ad_set_mute(const dfuni_bus_ops_t *bus,
                        const dfuni_dac_desc_t *d,
                        const dfuni_runtime_config_t *cfg,
                        bool muted,
                        dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ad_is_1955(d)) {
            ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, muted), st);
        } else {
            uint16_t ctrl = 0x0000u;
            if (cfg->audio_fmt == DFUNI_AUDIO_LJ) ctrl |= (1u << 4);
            if (cfg->audio_fmt == DFUNI_AUDIO_RJ) ctrl |= (2u << 4);
            if (cfg->deemphasis_en)               ctrl |= (1u << 2);
            if ((cfg->internal_filter_idx & 0x01u) != 0u) ctrl |= (1u << 1);
            ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | (muted ? 0x01u : 0x00u)), st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ad_set_filter(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ad_is_1955(d)) {
            ok &= ad_write16(bus, d, right, ad1955_reg1(cfg, right, filter_idx), st);
        } else {
            uint16_t ctrl = 0x0000u;
            if (cfg->audio_fmt == DFUNI_AUDIO_LJ) ctrl |= (1u << 4);
            if (cfg->audio_fmt == DFUNI_AUDIO_RJ) ctrl |= (2u << 4);
            if (cfg->deemphasis_en)               ctrl |= (1u << 2);
            if ((filter_idx & 0x01u) != 0u)       ctrl |= (1u << 1);
            ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | (cfg->muted ? 0x01u : 0x00u)), st);
        }
    }
    if (st) st->chip_present = ok;
    return ok;
}

static bool ad_probe(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    (void)bus;
    (void)d;
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        return true;
    }
    if (st) { st->chip_present = true; st->bus_ok = true; }
    return true;
}

static const char *ad_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    return g_ad_filters[filter_idx & 0x01u];
}

const dfuni_vendor_driver_t g_drv_analog_dev = {
    .name        = "analog_dev",
    .apply       = ad_apply,
    .set_volume  = ad_set_volume,
    .set_mute    = ad_set_mute,
    .set_filter  = ad_set_filter,
    .probe       = ad_probe,
    .filter_name = ad_filter_name
};
