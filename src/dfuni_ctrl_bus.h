/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_CTRL_BUS_H
#define DFUNI_CTRL_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Dedicated isolated control buses for modern Delta-Sigma DACs:
 *   - I2C1: GP10 (SDA), GP11 (SCL) — completely isolated from OLED I2C0 (GP8/9)
 *   - SPI1: GP26 (SCK), GP27 (MOSI), GP22 (CS_L), GP7 (CS_R / Dual-Mono) */

void dfuni_ctrl_bus_init(void);
bool dfuni_ctrl_i2c_probe(uint8_t addr_7bit);
bool dfuni_ctrl_i2c_write_reg(uint8_t addr_7bit, uint8_t reg, uint8_t val);
bool dfuni_ctrl_spi_write(bool select_right, const uint8_t *data, size_t len, uint32_t baud_hz);
void dfuni_ctrl_i2c_scan_uart(void);

#endif /* DFUNI_CTRL_BUS_H */
