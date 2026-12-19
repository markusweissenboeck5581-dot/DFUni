/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_CONFIG_H
#define DSPMAX_CONFIG_H

/* Compatibility shim allowing DSPMax/DFMax DSP modules (fir_filter, soft_vcxo,
 * siggen, rx_ring, perf_diag, audio_dma) to build unmodified inside DFUni. */
#include "dfuni_config.h"

typedef dfuni_runtime_config_t dspmax_runtime_config_t;
typedef dfuni_source_t         dspmax_input_source_t;

#define DSPMAX_INPUT_I2S_SLAVE        DFUNI_SRC_I2S_SLAVE
#define DSPMAX_INPUT_SPDIF            DFUNI_SRC_SPDIF
#define DSPMAX_INPUT_SIGGEN           DFUNI_SRC_SIGGEN
#define DSPMAX_RUNTIME_CONFIG_DEFAULT DFUNI_RUNTIME_CONFIG_DEFAULT

#endif /* DSPMAX_CONFIG_H */
