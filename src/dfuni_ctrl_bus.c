/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "dfuni_ctrl_bus.h"
#include "dfuni_config.h"
#include <stdio.h>
#include "pico/time.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"

void dfuni_ctrl_bus_init(void) {
    /* Hardware I2C1 (strictly isolated from SSD1309 OLED on I2C0) */
    i2c_init(DFUNI_CTRL_I2C_PORT, DFUNI_CTRL_I2C_BAUD_HZ);
    gpio_set_function(DFUNI_CTRL_I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DFUNI_CTRL_I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(DFUNI_CTRL_I2C_SDA_PIN);
    gpio_pull_up(DFUNI_CTRL_I2C_SCL_PIN);

    /* Hardware SPI1 with dual active-LOW chip selects (Stereo / Dual-Mono) */
    spi_init(DFUNI_CTRL_SPI_PORT, DFUNI_CTRL_SPI_BAUD_HZ);
    gpio_set_function(DFUNI_CTRL_SPI_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(DFUNI_CTRL_SPI_MOSI_PIN, GPIO_FUNC_SPI);

    gpio_init(DFUNI_CTRL_SPI_CS_L_PIN);
    gpio_put(DFUNI_CTRL_SPI_CS_L_PIN, true);
    gpio_set_dir(DFUNI_CTRL_SPI_CS_L_PIN, GPIO_OUT);

    gpio_init(DFUNI_CTRL_SPI_CS_R_PIN);
    gpio_put(DFUNI_CTRL_SPI_CS_R_PIN, true);
    gpio_set_dir(DFUNI_CTRL_SPI_CS_R_PIN, GPIO_OUT);
}

bool dfuni_ctrl_i2c_probe(uint8_t addr_7bit) {
    uint8_t dummy = 0u;
    return (i2c_read_timeout_us(DFUNI_CTRL_I2C_PORT, addr_7bit, &dummy, 1u, false, 2000u) >= 0);
}

bool dfuni_ctrl_i2c_write_buf(uint8_t addr_7bit, const uint8_t *buf, size_t len) {
    if (!buf || len == 0u) return false;
    return (i2c_write_timeout_us(DFUNI_CTRL_I2C_PORT, addr_7bit, buf, len, false, 5000u) == (int)len);
}

bool dfuni_ctrl_i2c_write_reg(uint8_t addr_7bit, uint8_t reg, uint8_t val) {
    const uint8_t buf[2] = { reg, val };
    return dfuni_ctrl_i2c_write_buf(addr_7bit, buf, sizeof(buf));
}

bool dfuni_ctrl_i2c_write_read(uint8_t addr_7bit,
                               const uint8_t *tx, size_t tx_len,
                               uint8_t *rx, size_t rx_len) {
    if (!tx || tx_len == 0u || !rx || rx_len == 0u) return false;
    const int wn = i2c_write_timeout_us(DFUNI_CTRL_I2C_PORT, addr_7bit, tx, tx_len, true, 5000u);
    if (wn != (int)tx_len) return false;
    const int rn = i2c_read_timeout_us(DFUNI_CTRL_I2C_PORT, addr_7bit, rx, rx_len, false, 5000u);
    return (rn == (int)rx_len);
}

bool dfuni_ctrl_spi_write_mode(bool select_right,
                               const uint8_t *data, size_t len,
                               uint32_t baud_hz, uint8_t spi_mode) {
    if (!data || len == 0u) return false;
    if (baud_hz > 0u) {
        (void)spi_set_baudrate(DFUNI_CTRL_SPI_PORT, baud_hz);
    }
    const spi_cpol_t cpol = ((spi_mode & 0x02u) != 0u) ? SPI_CPOL_1 : SPI_CPOL_0;
    const spi_cpha_t cpha = ((spi_mode & 0x01u) != 0u) ? SPI_CPHA_1 : SPI_CPHA_0;
    spi_set_format(DFUNI_CTRL_SPI_PORT, 8u, cpol, cpha, SPI_MSB_FIRST);

    const uint cs = select_right ? DFUNI_CTRL_SPI_CS_R_PIN : DFUNI_CTRL_SPI_CS_L_PIN;
    gpio_put(cs, false);
    const int n = spi_write_blocking(DFUNI_CTRL_SPI_PORT, data, len);
    gpio_put(cs, true);
    return (n == (int)len);
}

bool dfuni_ctrl_spi_write(bool select_right, const uint8_t *data, size_t len, uint32_t baud_hz) {
    return dfuni_ctrl_spi_write_mode(select_right, data, len, baud_hz, 0u);
}

void dfuni_ctrl_i2c_scan_uart(void) {
    printf("\n--- DFUni I2C1 Scan (GP10 SDA / GP11 SCL) ---\n");
    uint32_t found = 0u;
    for (uint8_t addr = 0x08u; addr <= 0x77u; ++addr) {
        if (dfuni_ctrl_i2c_probe(addr)) {
            printf("  Found device at 0x%02X\n", (unsigned)addr);
            found++;
        }
    }
    if (found == 0u) printf("  No DAC detected on I2C1.\n");
}

static bool bus_i2c_write_cb(void *ctx, uint8_t addr_7bit, const uint8_t *buf, size_t len) {
    (void)ctx;
    return dfuni_ctrl_i2c_write_buf(addr_7bit, buf, len);
}

static bool bus_i2c_read_cb(void *ctx, uint8_t addr_7bit,
                            const uint8_t *tx, size_t tx_len,
                            uint8_t *rx, size_t rx_len) {
    (void)ctx;
    return dfuni_ctrl_i2c_write_read(addr_7bit, tx, tx_len, rx, rx_len);
}

static bool bus_spi_write_cb(void *ctx, bool select_right,
                             const uint8_t *buf, size_t len,
                             uint32_t baud_hz, uint8_t spi_mode) {
    (void)ctx;
    return dfuni_ctrl_spi_write_mode(select_right, buf, len, baud_hz, spi_mode);
}

static void bus_delay_ms_cb(void *ctx, uint32_t ms) {
    (void)ctx;
    sleep_ms(ms);
}

static const dfuni_bus_ops_t g_rp2350_bus_ops = {
    .ctx       = NULL,
    .i2c_write = bus_i2c_write_cb,
    .i2c_read  = bus_i2c_read_cb,
    .spi_write = bus_spi_write_cb,
    .delay_ms  = bus_delay_ms_cb
};

const dfuni_bus_ops_t *dfuni_ctrl_bus_ops(void) {
    return &g_rp2350_bus_ops;
}
