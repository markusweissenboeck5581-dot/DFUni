/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_CONFIG_STORE_H
#define DFUNI_CONFIG_STORE_H

#include <stdbool.h>
#include "dfuni_config.h"
#include "volume_pot.h"

/* Persistent CRC32 Flash config store (last 4 KB sector) for DFUni.
 * Always bracket runtime writes with audio_engine_flash_guard(true/false). */
bool config_store_load(dfuni_runtime_config_t *cfg, volume_pot_cal_t *pot_cal);
bool config_store_save(const dfuni_runtime_config_t *cfg, const volume_pot_cal_t *pot_cal);
bool config_store_factory_reset(void);

#endif /* DFUNI_CONFIG_STORE_H */
