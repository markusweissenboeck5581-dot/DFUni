/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_DRIVERS_INTERNAL_H
#define DFUNI_DRIVERS_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>
#include "dfuni_dac_driver.h"

typedef struct {
    const char *name;
    bool (*apply)(const dfuni_bus_ops_t *bus,
                  const dfuni_dac_desc_t *d,
                  const dfuni_runtime_config_t *cfg,
                  dfuni_driver_status_t *st);
    bool (*set_volume)(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       const dfuni_runtime_config_t *cfg,
                       uint8_t vol_step,
                       dfuni_driver_status_t *st);
    bool (*set_mute)(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     bool muted,
                     dfuni_driver_status_t *st);
    bool (*set_filter)(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       const dfuni_runtime_config_t *cfg,
                       uint8_t filter_idx,
                       dfuni_driver_status_t *st);
    bool (*probe)(const dfuni_bus_ops_t *bus,
                  const dfuni_dac_desc_t *d,
                  const dfuni_runtime_config_t *cfg,
                  dfuni_driver_status_t *st);
    bool (*soft_reset)(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       const dfuni_runtime_config_t *cfg,
                       dfuni_driver_status_t *st);
    const char *(*filter_name)(const dfuni_dac_desc_t *d, uint8_t filter_idx);
} dfuni_vendor_driver_t;

static inline bool dfuni_rec_write(bool ok, dfuni_driver_status_t *st) {
    if (st) {
        if (ok) {
            if (st->writes_ok < 0xFFFFu) st->writes_ok++;
        } else {
            if (st->writes_fail < 0xFFFFu) st->writes_fail++;
            st->bus_ok = false;
        }
    }
    return ok;
}

static inline uint32_t dfuni_spi_baud_for_dac(const dfuni_dac_desc_t *d) {
    if (!d || d->max_spi_mhz == 0u) return DFUNI_CTRL_SPI_BAUD_HZ;
    const uint32_t chip_max = (uint32_t)d->max_spi_mhz * 1000000u;
    return (chip_max < DFUNI_CTRL_SPI_BAUD_HZ) ? chip_max : DFUNI_CTRL_SPI_BAUD_HZ;
}

static inline void dfuni_st_hw_ok(dfuni_driver_status_t *st, const char *name) {
    if (st) {
        st->bus_ok       = true;
        st->chip_present = true;
        st->locked       = true;
        st->driver_name  = name;
    }
}

extern const dfuni_vendor_driver_t g_drv_cirrus;
extern const dfuni_vendor_driver_t g_drv_akm;
extern const dfuni_vendor_driver_t g_drv_ess;
extern const dfuni_vendor_driver_t g_drv_ti_bb;
extern const dfuni_vendor_driver_t g_drv_analog_dev;
extern const dfuni_vendor_driver_t g_drv_wolfson;
extern const dfuni_vendor_driver_t g_drv_rohm;

#endif /* DFUNI_DRIVERS_INTERNAL_H */
