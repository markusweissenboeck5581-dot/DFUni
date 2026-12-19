/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_BUS_H
#define DFUNI_BUS_H

/* ============================================================================
 * DFUni - Portable Control Bus HAL (zero Pico SDK dependencies)
 *
 * Allows every DAC register driver to run identically on RP2350 hardware
 * (I2C1 / SPI1) and under host UBSan tests with mock transaction recorders.
 * ============================================================================ */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    void *ctx;
    bool (*i2c_write)(void *ctx, uint8_t addr_7bit, const uint8_t *buf, size_t len);
    bool (*i2c_read)(void *ctx, uint8_t addr_7bit,
                     const uint8_t *tx, size_t tx_len,
                     uint8_t *rx, size_t rx_len);
    bool (*spi_write)(void *ctx, bool select_right,
                      const uint8_t *buf, size_t len,
                      uint32_t baud_hz, uint8_t spi_mode);
    void (*delay_ms)(void *ctx, uint32_t ms);
} dfuni_bus_ops_t;

static inline bool dfuni_bus_i2c_w8(const dfuni_bus_ops_t *bus,
                                    uint8_t addr_7bit,
                                    uint8_t reg,
                                    uint8_t val) {
    if (!bus || !bus->i2c_write) return false;
    const uint8_t buf[2] = { reg, val };
    return bus->i2c_write(bus->ctx, addr_7bit, buf, sizeof(buf));
}

static inline bool dfuni_bus_i2c_w16(const dfuni_bus_ops_t *bus,
                                     uint8_t addr_7bit,
                                     uint16_t reg16,
                                     uint8_t val) {
    if (!bus || !bus->i2c_write) return false;
    const uint8_t buf[3] = {
        (uint8_t)((reg16 >> 8) & 0xFFu),
        (uint8_t)(reg16 & 0xFFu),
        val
    };
    return bus->i2c_write(bus->ctx, addr_7bit, buf, sizeof(buf));
}

static inline bool dfuni_bus_i2c_r8(const dfuni_bus_ops_t *bus,
                                    uint8_t addr_7bit,
                                    uint8_t reg,
                                    uint8_t *out) {
    if (!bus || !bus->i2c_read || !out) return false;
    return bus->i2c_read(bus->ctx, addr_7bit, &reg, 1u, out, 1u);
}

static inline bool dfuni_bus_i2c_r16(const dfuni_bus_ops_t *bus,
                                     uint8_t addr_7bit,
                                     uint16_t reg16,
                                     uint8_t *out) {
    if (!bus || !bus->i2c_read || !out) return false;
    const uint8_t tx[2] = {
        (uint8_t)((reg16 >> 8) & 0xFFu),
        (uint8_t)(reg16 & 0xFFu)
    };
    return bus->i2c_read(bus->ctx, addr_7bit, tx, sizeof(tx), out, 1u);
}

static inline bool dfuni_bus_spi_w(const dfuni_bus_ops_t *bus,
                                   bool select_right,
                                   const uint8_t *buf,
                                   size_t len,
                                   uint32_t baud_hz,
                                   uint8_t spi_mode) {
    if (!bus || !bus->spi_write || !buf || len == 0u) return false;
    return bus->spi_write(bus->ctx, select_right, buf, len, baud_hz, spi_mode);
}

static inline void dfuni_bus_delay(const dfuni_bus_ops_t *bus, uint32_t ms) {
    if (bus && bus->delay_ms && ms > 0u) {
        bus->delay_ms(bus->ctx, ms);
    }
}

#endif /* DFUNI_BUS_H */
