/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: Nippon Precision Circuits (NPC) Family (3 targets)
 *   - SM5861AP / SM5864AP / SM5865CM (hardware-strapped DF-Bypass modulators)
 * ============================================================================ */

#include "dfuni_drivers_internal.h"

static bool npc_hw_ok(const dfuni_bus_ops_t *bus,
                      const dfuni_dac_desc_t *d,
                      const dfuni_runtime_config_t *cfg,
                      dfuni_driver_status_t *st) {
    (void)bus;
    (void)d;
    (void)cfg;
    dfuni_st_hw_ok(st, "npc_hw");
    return true;
}

static bool npc_set_volume(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           uint8_t vol_step,
                           dfuni_driver_status_t *st) {
    (void)vol_step;
    return npc_hw_ok(bus, d, cfg, st);
}

static bool npc_set_mute(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         bool muted,
                         dfuni_driver_status_t *st) {
    (void)muted;
    return npc_hw_ok(bus, d, cfg, st);
}

static bool npc_set_filter(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           uint8_t filter_idx,
                           dfuni_driver_status_t *st) {
    (void)filter_idx;
    return npc_hw_ok(bus, d, cfg, st);
}

static const char *npc_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    (void)d;
    (void)filter_idx;
    return "External DF";
}

const dfuni_vendor_driver_t g_drv_npc = {
    .name        = "npc_hw",
    .apply       = npc_hw_ok,
    .set_volume  = npc_set_volume,
    .set_mute    = npc_set_mute,
    .set_filter  = npc_set_filter,
    .probe       = npc_hw_ok,
    .filter_name = npc_filter_name
};
