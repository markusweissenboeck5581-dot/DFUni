/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_DAC_DRIVER_H
#define DFUNI_DAC_DRIVER_H

/* ============================================================================
 * DFUni - Unified Modern Delta-Sigma DAC Driver Framework
 *
 * Dispatches register configuration, volume, mute, internal filter preset,
 * and ID/lock probing across all 8 vendor families (56 catalog targets).
 * Uses portable dfuni_bus_ops_t for hardware/host-UBSan test parity.
 * ============================================================================ */

#include <stdbool.h>
#include <stdint.h>
#include "dfuni_bus.h"
#include "dfuni_config.h"
#include "dfuni_dac_catalog.h"

typedef struct {
    bool             bus_ok;
    bool             chip_present;
    bool             locked;
    uint8_t          chip_id_raw;
    uint16_t         writes_ok;
    uint16_t         writes_fail;
    const char      *driver_name;
    dfuni_ctrl_bus_t active_ctrl_bus;
    bool             fallback_used;
} dfuni_driver_status_t;

/* Pure integer, monotonic volume conversion helpers */
uint8_t  dfuni_vol_step_to_atten_05db(uint8_t vol_step); /* 100->0 (0 dB), 0->255 (mute) */
uint8_t  dfuni_vol_step_to_akm_att(uint8_t vol_step);    /* 100->0xFF (0 dB), 0->0x00 (mute) */
uint16_t dfuni_vol_step_to_linear14(uint8_t vol_step);   /* 100->0x3FFF (0 dB), 0->0x0000 (mute) */

/* Resolve right-channel 7-bit I2C address for Dual-Mono setups */
uint8_t dfuni_resolve_right_i2c_addr(const dfuni_runtime_config_t *cfg,
                                     const dfuni_dac_desc_t *d);

/* Unified driver API (sanitizes cfg via dfuni_enforce_spec before dispatch) */
bool dfuni_drv_init_and_apply(const dfuni_bus_ops_t *bus,
                              const dfuni_runtime_config_t *cfg,
                              dfuni_driver_status_t *out_status);

bool dfuni_drv_set_volume(const dfuni_bus_ops_t *bus,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t vol_step,
                          dfuni_driver_status_t *out_status);

bool dfuni_drv_set_mute(const dfuni_bus_ops_t *bus,
                        const dfuni_runtime_config_t *cfg,
                        bool muted,
                        dfuni_driver_status_t *out_status);

bool dfuni_drv_set_filter(const dfuni_bus_ops_t *bus,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *out_status);

bool dfuni_drv_probe(const dfuni_bus_ops_t *bus,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *out_status);

bool dfuni_drv_soft_reset(const dfuni_bus_ops_t *bus,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_driver_status_t *out_status);

const char *dfuni_drv_filter_name(uint16_t dac_id, uint8_t filter_idx);

#endif /* DFUNI_DAC_DRIVER_H */
