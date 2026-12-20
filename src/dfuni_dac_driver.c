/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "dfuni_dac_driver.h"
#include "drivers/dfuni_drivers_internal.h"
#include <string.h>

static const dfuni_vendor_driver_t *const g_vendor_drivers[DFUNI_VENDOR_COUNT] = {
    [DFUNI_VENDOR_CIRRUS_CRYSTAL] = &g_drv_cirrus,
    [DFUNI_VENDOR_AKM]            = &g_drv_akm,
    [DFUNI_VENDOR_ESS]            = &g_drv_ess,
    [DFUNI_VENDOR_TI_BB]          = &g_drv_ti_bb,
    [DFUNI_VENDOR_ANALOG_DEV]     = &g_drv_analog_dev,
    [DFUNI_VENDOR_WOLFSON]        = &g_drv_wolfson,
    [DFUNI_VENDOR_ROHM]           = &g_drv_rohm
};

uint8_t dfuni_vol_step_to_atten_05db(uint8_t vol_step) {
    if (vol_step >= 100u) return 0u;
    if (vol_step == 0u)   return 255u;
    const uint32_t inv = (uint32_t)(100u - vol_step);
    return (uint8_t)((inv * 255u + 50u) / 100u);
}

uint8_t dfuni_vol_step_to_akm_att(uint8_t vol_step) {
    if (vol_step >= 100u) return 0xFFu;
    if (vol_step == 0u)   return 0x00u;
    return (uint8_t)(((uint32_t)vol_step * 255u + 50u) / 100u);
}

uint16_t dfuni_vol_step_to_linear14(uint8_t vol_step) {
    if (vol_step >= 100u) return 0x3FFFu;
    if (vol_step == 0u)   return 0x0000u;
    const uint32_t v = (uint32_t)vol_step;
    return (uint16_t)((v * v * 16383u + 5000u) / 10000u);
}

uint8_t dfuni_resolve_right_i2c_addr(const dfuni_runtime_config_t *cfg,
                                     const dfuni_dac_desc_t *d) {
    if (cfg && cfg->i2c_addr_right_7bit != 0u && cfg->i2c_addr_right_7bit <= 0x77u) {
        return cfg->i2c_addr_right_7bit;
    }
    const uint8_t base = (cfg && cfg->i2c_addr_7bit != 0u)
                             ? cfg->i2c_addr_7bit
                             : (d ? d->i2c_addr_7bit : 0u);
    if (base == 0u) return 0u;
    const uint8_t next = (uint8_t)(base + 1u);
    return (next <= 0x77u) ? next : base;
}

static void prepare_safe_cfg(const dfuni_runtime_config_t *in,
                             dfuni_runtime_config_t *out,
                             const dfuni_dac_desc_t **out_desc,
                             const dfuni_vendor_driver_t **out_drv) {
    *out = *in;
    (void)dfuni_enforce_spec(out);
    if (out->dpll_bandwidth > 15u) out->dpll_bandwidth = 15u;
    if (out->sound_color > 3u)     out->sound_color = 3u;
    if (out->volume_step > 100u)   out->volume_step = 100u;

    const dfuni_dac_desc_t *d = dfuni_dac_find(out->target_dac_id);
    *out_desc = d;
    *out_drv  = g_vendor_drivers[d->vendor];
}

static void reset_status(dfuni_driver_status_t *st,
                         const dfuni_vendor_driver_t *drv,
                         dfuni_ctrl_bus_t bus_mode) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->bus_ok          = true;
    st->driver_name     = drv ? drv->name : "none";
    st->active_ctrl_bus = bus_mode;
    st->fallback_used   = false;
}

bool dfuni_drv_init_and_apply(const dfuni_bus_ops_t *bus,
                              const dfuni_runtime_config_t *cfg,
                              dfuni_driver_status_t *out_status) {
    if (!cfg) return false;
    dfuni_runtime_config_t safe;
    const dfuni_dac_desc_t *d = NULL;
    const dfuni_vendor_driver_t *drv = NULL;
    prepare_safe_cfg(cfg, &safe, &d, &drv);
    reset_status(out_status, drv, safe.ctrl_bus);
    if (!drv || !drv->apply) return false;
    if (safe.ctrl_bus != DFUNI_CTRL_HW && !bus) {
        if (out_status) out_status->bus_ok = false;
        return false;
    }
    return drv->apply(bus, d, &safe, out_status);
}

bool dfuni_drv_set_volume(const dfuni_bus_ops_t *bus,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t vol_step,
                          dfuni_driver_status_t *out_status) {
    if (!cfg) return false;
    dfuni_runtime_config_t safe;
    const dfuni_dac_desc_t *d = NULL;
    const dfuni_vendor_driver_t *drv = NULL;
    prepare_safe_cfg(cfg, &safe, &d, &drv);
    safe.volume_step = (vol_step > 100u) ? 100u : vol_step;
    reset_status(out_status, drv, safe.ctrl_bus);
    if (!drv || !drv->set_volume) return false;
    if (safe.ctrl_bus != DFUNI_CTRL_HW && !bus) {
        if (out_status) out_status->bus_ok = false;
        return false;
    }
    return drv->set_volume(bus, d, &safe, safe.volume_step, out_status);
}

bool dfuni_drv_set_mute(const dfuni_bus_ops_t *bus,
                        const dfuni_runtime_config_t *cfg,
                        bool muted,
                        dfuni_driver_status_t *out_status) {
    if (!cfg) return false;
    dfuni_runtime_config_t safe;
    const dfuni_dac_desc_t *d = NULL;
    const dfuni_vendor_driver_t *drv = NULL;
    prepare_safe_cfg(cfg, &safe, &d, &drv);
    safe.muted = muted;
    reset_status(out_status, drv, safe.ctrl_bus);
    if (!drv || !drv->set_mute) return false;
    if (safe.ctrl_bus != DFUNI_CTRL_HW && !bus) {
        if (out_status) out_status->bus_ok = false;
        return false;
    }
    return drv->set_mute(bus, d, &safe, muted, out_status);
}

bool dfuni_drv_set_filter(const dfuni_bus_ops_t *bus,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *out_status) {
    if (!cfg) return false;
    dfuni_runtime_config_t safe;
    const dfuni_dac_desc_t *d = NULL;
    const dfuni_vendor_driver_t *drv = NULL;
    prepare_safe_cfg(cfg, &safe, &d, &drv);
    if (d->int_filter_cnt > 0u && filter_idx < d->int_filter_cnt) {
        safe.internal_filter_idx = filter_idx;
    } else {
        safe.internal_filter_idx = 0u;
    }
    reset_status(out_status, drv, safe.ctrl_bus);
    if (!drv || !drv->set_filter) return false;
    if (safe.ctrl_bus != DFUNI_CTRL_HW && !bus) {
        if (out_status) out_status->bus_ok = false;
        return false;
    }
    return drv->set_filter(bus, d, &safe, safe.internal_filter_idx, out_status);
}

bool dfuni_drv_probe(const dfuni_bus_ops_t *bus,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *out_status) {
    if (!cfg) return false;
    dfuni_runtime_config_t safe;
    const dfuni_dac_desc_t *d = NULL;
    const dfuni_vendor_driver_t *drv = NULL;
    prepare_safe_cfg(cfg, &safe, &d, &drv);
    reset_status(out_status, drv, safe.ctrl_bus);
    if (!drv || !drv->probe) return false;
    if (safe.ctrl_bus != DFUNI_CTRL_HW && !bus) {
        if (out_status) out_status->bus_ok = false;
        return false;
    }
    return drv->probe(bus, d, &safe, out_status);
}

bool dfuni_drv_soft_reset(const dfuni_bus_ops_t *bus,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_driver_status_t *out_status) {
    if (!cfg) return false;
    dfuni_runtime_config_t safe;
    const dfuni_dac_desc_t *d = NULL;
    const dfuni_vendor_driver_t *drv = NULL;
    prepare_safe_cfg(cfg, &safe, &d, &drv);
    reset_status(out_status, drv, safe.ctrl_bus);
    if (!drv) return false;
    if (safe.ctrl_bus != DFUNI_CTRL_HW && !bus) {
        if (out_status) out_status->bus_ok = false;
        return false;
    }
    if (drv->soft_reset) {
        return drv->soft_reset(bus, d, &safe, out_status);
    }
    return drv->apply ? drv->apply(bus, d, &safe, out_status) : false;
}

const char *dfuni_drv_filter_name(uint16_t dac_id, uint8_t filter_idx) {
    const dfuni_dac_desc_t *d = dfuni_dac_find(dac_id);
    const dfuni_vendor_driver_t *drv = g_vendor_drivers[d->vendor];
    if (!drv || !drv->filter_name) return "Default";
    const char *name = drv->filter_name(d, filter_idx);
    return name ? name : "Default";
}
