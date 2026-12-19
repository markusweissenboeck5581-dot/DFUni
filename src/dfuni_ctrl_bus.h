/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_CTRL_BUS_H
#define DFUNI_CTRL_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "dfuni_bus.h"

/* Dedicated isolated control buses for modern Delta-Sigma DACs:
 *   - I2C1: GP10 (SDA), GP11 (SCL) — completely isolated from OLED I2C0 (GP8/9)
 *   - SPI1: GP26 (SCK), GP27 (MOSI), GP22 (CS_L), GP7 (CS_R / Dual-Mono) */

void dfuni_ctrl_bus_init(void);
bool dfuni_ctrl_i2c_probe(uint8_t addr_7bit);
bool dfuni_ctrl_i2c_write_reg(uint8_t addr_7bit, uint8_t reg, uint8_t val);
bool dfuni_ctrl_i2c_write_buf(uint8_t addr_7bit, const uint8_t *buf, size_t len);
bool dfuni_ctrl_i2c_write_read(uint8_t addr_7bit,
                               const uint8_t *tx, size_t tx_len,
                               uint8_t *rx, size_t rx_len);
bool dfuni_ctrl_spi_write(bool select_right, const uint8_t *data, size_t len, uint32_t baud_hz);
bool dfuni_ctrl_spi_write_mode(bool select_right,
                               const uint8_t *data, size_t len,
                               uint32_t baud_hz, uint8_t spi_mode);
void dfuni_ctrl_i2c_scan_uart(void);

/* Returns the live RP2350 bus HAL vtable for dfuni_dac_driver APIs. */
const dfuni_bus_ops_t *dfuni_ctrl_bus_ops(void);

#endif /* DFUNI_CTRL_BUS_H */
