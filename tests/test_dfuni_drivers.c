/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

// TEST_SOURCES: src/dfuni_dac_driver.c src/drivers/drv_ess.c src/drivers/drv_akm.c src/drivers/drv_cirrus.c src/drivers/drv_ti_bb.c src/drivers/drv_analog_dev.c src/drivers/drv_wolfson.c src/drivers/drv_rohm.c src/drivers/drv_npc.c

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "dfuni_dac_driver.h"

#define MOCK_MAX_TXNS 256u

typedef enum {
    TXN_I2C_W = 0,
    TXN_I2C_R = 1,
    TXN_SPI_W = 2,
    TXN_DELAY = 3
} mock_txn_kind_t;

typedef struct {
    mock_txn_kind_t kind;
    uint8_t         addr;
    bool            right;
    uint8_t         spi_mode;
    uint32_t        baud_hz;
    uint32_t        delay_ms;
    size_t          len;
    uint8_t         data[8];
} mock_txn_t;

typedef struct {
    mock_txn_t txns[MOCK_MAX_TXNS];
    uint32_t   count;
    uint32_t   total_calls;
    int32_t    fail_on_call; /* -1 = never fail */
    uint8_t    read_id_val;
} mock_bus_t;

static void mock_reset(mock_bus_t *m) {
    memset(m, 0, sizeof(*m));
    m->fail_on_call = -1;
    m->read_id_val  = 0xA5u;
}

static bool mock_i2c_write(void *ctx, uint8_t addr_7bit, const uint8_t *buf, size_t len) {
    mock_bus_t *m = (mock_bus_t *)ctx;
    assert(buf != NULL && len > 0u && len <= 8u);
    const int32_t idx = (int32_t)m->total_calls++;
    if (m->fail_on_call >= 0 && idx == m->fail_on_call) return false;
    if (m->count < MOCK_MAX_TXNS) {
        mock_txn_t *t = &m->txns[m->count++];
        memset(t, 0, sizeof(*t));
        t->kind = TXN_I2C_W;
        t->addr = addr_7bit;
        t->len  = len;
        memcpy(t->data, buf, len);
    }
    return true;
}

static bool mock_i2c_read(void *ctx, uint8_t addr_7bit,
                          const uint8_t *tx, size_t tx_len,
                          uint8_t *rx, size_t rx_len) {
    mock_bus_t *m = (mock_bus_t *)ctx;
    assert(tx != NULL && tx_len > 0u && tx_len <= 8u && rx != NULL && rx_len > 0u);
    const int32_t idx = (int32_t)m->total_calls++;
    if (m->fail_on_call >= 0 && idx == m->fail_on_call) return false;
    if (m->count < MOCK_MAX_TXNS) {
        mock_txn_t *t = &m->txns[m->count++];
        memset(t, 0, sizeof(*t));
        t->kind = TXN_I2C_R;
        t->addr = addr_7bit;
        t->len  = tx_len;
        memcpy(t->data, tx, tx_len);
    }
    for (size_t i = 0; i < rx_len; ++i) rx[i] = m->read_id_val;
    return true;
}

static bool mock_spi_write(void *ctx, bool select_right,
                           const uint8_t *buf, size_t len,
                           uint32_t baud_hz, uint8_t spi_mode) {
    mock_bus_t *m = (mock_bus_t *)ctx;
    assert(buf != NULL && len > 0u && len <= 8u);
    const int32_t idx = (int32_t)m->total_calls++;
    if (m->fail_on_call >= 0 && idx == m->fail_on_call) return false;
    if (m->count < MOCK_MAX_TXNS) {
        mock_txn_t *t = &m->txns[m->count++];
        memset(t, 0, sizeof(*t));
        t->kind     = TXN_SPI_W;
        t->right    = select_right;
        t->baud_hz  = baud_hz;
        t->spi_mode = spi_mode;
        t->len      = len;
        memcpy(t->data, buf, len);
    }
    return true;
}

static void mock_delay_ms(void *ctx, uint32_t ms) {
    mock_bus_t *m = (mock_bus_t *)ctx;
    if (m->count < MOCK_MAX_TXNS) {
        mock_txn_t *t = &m->txns[m->count++];
        memset(t, 0, sizeof(*t));
        t->kind     = TXN_DELAY;
        t->delay_ms = ms;
    }
}

static dfuni_bus_ops_t make_bus(mock_bus_t *m) {
    dfuni_bus_ops_t ops = {
        .ctx       = m,
        .i2c_write = mock_i2c_write,
        .i2c_read  = mock_i2c_read,
        .spi_write = mock_spi_write,
        .delay_ms  = mock_delay_ms
    };
    return ops;
}

static bool has_i2c_w2(const mock_bus_t *m, uint8_t addr, uint8_t reg, uint8_t val) {
    for (uint32_t i = 0; i < m->count; ++i) {
        const mock_txn_t *t = &m->txns[i];
        if (t->kind == TXN_I2C_W && t->addr == addr && t->len == 2u &&
            t->data[0] == reg && t->data[1] == val) {
            return true;
        }
    }
    return false;
}

static bool has_i2c_w3(const mock_bus_t *m, uint8_t addr, uint16_t reg16, uint8_t val) {
    const uint8_t hi = (uint8_t)((reg16 >> 8) & 0xFFu);
    const uint8_t lo = (uint8_t)(reg16 & 0xFFu);
    for (uint32_t i = 0; i < m->count; ++i) {
        const mock_txn_t *t = &m->txns[i];
        if (t->kind == TXN_I2C_W && t->addr == addr && t->len == 3u &&
            t->data[0] == hi && t->data[1] == lo && t->data[2] == val) {
            return true;
        }
    }
    return false;
}

static bool has_spi_w2(const mock_bus_t *m, bool right, uint8_t b0, uint8_t b1) {
    for (uint32_t i = 0; i < m->count; ++i) {
        const mock_txn_t *t = &m->txns[i];
        if (t->kind == TXN_SPI_W && t->right == right && t->len == 2u &&
            t->data[0] == b0 && t->data[1] == b1) {
            return true;
        }
    }
    return false;
}

static bool has_spi_w3(const mock_bus_t *m, bool right, uint8_t b0, uint8_t b1, uint8_t b2) {
    for (uint32_t i = 0; i < m->count; ++i) {
        const mock_txn_t *t = &m->txns[i];
        if (t->kind == TXN_SPI_W && t->right == right && t->len == 3u &&
            t->data[0] == b0 && t->data[1] == b1 && t->data[2] == b2) {
            return true;
        }
    }
    return false;
}

static bool has_spi_w4(const mock_bus_t *m, bool right, uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3) {
    for (uint32_t i = 0; i < m->count; ++i) {
        const mock_txn_t *t = &m->txns[i];
        if (t->kind == TXN_SPI_W && t->right == right && t->len == 4u &&
            t->data[0] == b0 && t->data[1] == b1 && t->data[2] == b2 && t->data[3] == b3) {
            return true;
        }
    }
    return false;
}

static bool has_delay(const mock_bus_t *m) {
    for (uint32_t i = 0; i < m->count; ++i) {
        if (m->txns[i].kind == TXN_DELAY && m->txns[i].delay_ms > 0u) return true;
    }
    return false;
}

static void test_volume_curves(void) {
    assert(dfuni_vol_step_to_atten_05db(100u) == 0u);
    assert(dfuni_vol_step_to_atten_05db(0u) == 255u);
    assert(dfuni_vol_step_to_akm_att(100u) == 0xFFu);
    assert(dfuni_vol_step_to_akm_att(0u) == 0x00u);
    assert(dfuni_vol_step_to_linear14(100u) == 0x3FFFu);
    assert(dfuni_vol_step_to_linear14(0u) == 0x0000u);

    for (uint8_t v = 1u; v <= 100u; ++v) {
        assert(dfuni_vol_step_to_atten_05db(v) < dfuni_vol_step_to_atten_05db((uint8_t)(v - 1u)));
        assert(dfuni_vol_step_to_akm_att(v) > dfuni_vol_step_to_akm_att((uint8_t)(v - 1u)));
        assert(dfuni_vol_step_to_linear14(v) > dfuni_vol_step_to_linear14((uint8_t)(v - 1u)));
    }
}

static uint32_t test_exhaustive_matrix(void) {
    mock_bus_t mock;
    const dfuni_bus_ops_t bus = make_bus(&mock);
    uint32_t configs_tested = 0u;

    for (uint32_t id = 0; id < DFUNI_DAC_COUNT; ++id) {
        const dfuni_dac_desc_t *d = &g_dfuni_dacs[id];
        for (int b = 0; b <= 2; ++b) {
            if (!dfuni_ctrl_allowed(d, (dfuni_ctrl_bus_t)b)) continue;
            for (int f = 0; f <= 3; ++f) {
                if (!dfuni_audio_allowed(d, (dfuni_audio_fmt_t)f)) continue;
                for (int m = 0; m <= 4; ++m) {
                    if (!dfuni_mode_allowed(d, (dfuni_chip_mode_t)m)) continue;

                    dfuni_runtime_config_t cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
                    dfuni_apply_target_defaults(&cfg, d->id);
                    cfg.ctrl_bus  = (dfuni_ctrl_bus_t)b;
                    cfg.audio_fmt = (dfuni_audio_fmt_t)f;
                    cfg.chip_mode = (dfuni_chip_mode_t)m;
                    cfg.volume_step = 85u;
                    cfg.internal_filter_idx = (d->int_filter_cnt > 1u) ? 1u : 0u;

                    mock_reset(&mock);
                    dfuni_driver_status_t st;
                    const bool ok = dfuni_drv_init_and_apply(&bus, &cfg, &st);
                    assert(ok);
                    assert(st.bus_ok);
                    assert(st.chip_present);
                    assert(st.writes_fail == 0u);
                    assert(st.driver_name != NULL);

                    if (b == DFUNI_CTRL_HW) {
                        assert(mock.total_calls == 0u);
                        assert(st.writes_ok == 0u);
                    } else {
                        assert(st.writes_ok > 0u);
                        for (uint32_t t = 0; t < mock.count; ++t) {
                            if (mock.txns[t].kind == TXN_I2C_W) {
                                assert(mock.txns[t].addr >= 0x08u && mock.txns[t].addr <= 0x77u);
                            } else if (mock.txns[t].kind == TXN_SPI_W) {
                                assert(mock.txns[t].baud_hz > 0u);
                                assert(mock.txns[t].baud_hz <= (uint32_t)d->max_spi_mhz * 1000000u);
                            }
                        }
                    }

                    /* Filter name check */
                    for (uint8_t fi = 0u; fi < (d->int_filter_cnt ? d->int_filter_cnt : 1u); ++fi) {
                        const char *fn = dfuni_drv_filter_name(d->id, fi);
                        assert(fn != NULL && fn[0] != '\0');
                    }

                    configs_tested++;
                }
            }
        }
    }
    return configs_tested;
}

static void test_flagship_framing(void) {
    mock_bus_t mock;
    const dfuni_bus_ops_t bus = make_bus(&mock);
    dfuni_driver_status_t st;
    dfuni_runtime_config_t cfg;
    const dfuni_dac_desc_t *d;

    /* 1. ES9038PRO I2C Dual-Mono + DF-Bypass + THD C2/C3 */
    d = dfuni_dac_find_by_cli("es9038pro");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.chip_mode = DFUNI_MODE_DUAL_MONO;
    cfg.thd_comp_c2 = -300; /* 0xFED4 */
    cfg.thd_comp_c3 = 0x1234;
    cfg.internal_filter_idx = 4u;
    cfg.volume_step = 100u;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w2(&mock, 0x48u, 0x24u, 0x00u));
    assert(has_i2c_w2(&mock, 0x49u, 0x24u, 0xFFu));
    assert(has_i2c_w2(&mock, 0x48u, 0x16u, 0xD4u));
    assert(has_i2c_w2(&mock, 0x48u, 0x17u, 0xFEu));
    assert(has_i2c_w2(&mock, 0x48u, 0x18u, 0x34u));
    assert(has_i2c_w2(&mock, 0x48u, 0x19u, 0x12u));
    assert(has_i2c_w2(&mock, 0x48u, 0x07u, (uint8_t)(4u << 5)));
    assert(has_i2c_w2(&mock, 0x48u, 0x0Fu, 0x00u));
    assert(has_delay(&mock));
    cfg.chip_mode = DFUNI_MODE_DF_BYPASS;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w2(&mock, 0x48u, 0x25u, 0x80u));

    /* 2. ES9039PRO SPI 3-byte framing */
    d = dfuni_dac_find_by_cli("es9039pro");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.ctrl_bus = DFUNI_CTRL_SPI;
    cfg.internal_filter_idx = 6u;
    cfg.volume_step = 100u;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_spi_w3(&mock, false, 0x01u, 0x58u, 0x06u));
    assert(has_spi_w3(&mock, false, 0x01u, 0x4Au, 0x00u));
    assert(has_spi_w3(&mock, false, 0x01u, 0x56u, 0x00u));

    /* 3. AK4493S I2C & AK4499EQ SPI Dual-Mono + RSTN 0->1 + SSLOW + Sound Color */
    d = dfuni_dac_find_by_cli("ak4493");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.internal_filter_idx = 4u; /* SuperSlow NOS */
    cfg.sound_color = 2u;
    cfg.volume_step = 100u;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w2(&mock, 0x10u, 0x00u, 0x86u)); /* RSTN=0 */
    assert(has_i2c_w2(&mock, 0x10u, 0x00u, 0x87u)); /* RSTN=1 */
    assert(has_i2c_w2(&mock, 0x10u, 0x05u, 0x01u)); /* SSLOW */
    assert(has_i2c_w2(&mock, 0x10u, 0x08u, 0x02u)); /* SC=2 */

    d = dfuni_dac_find_by_cli("ak4499");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.ctrl_bus = DFUNI_CTRL_SPI;
    cfg.chip_mode = DFUNI_MODE_DUAL_MONO;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_spi_w2(&mock, false, 0x22u, 0x08u)); /* CS_L, chip0 reg 0x02 MONO L */
    assert(has_spi_w2(&mock, true,  0x62u, 0x0Au)); /* CS_R, chip1 reg 0x02 MONO R */
    assert(has_spi_w2(&mock, false, 0x27u, 0x01u)); /* SYNCE=1 */

    /* 4. CS4398 I2C/SPI & CS43198 16-bit paged Dual-Mono */
    d = dfuni_dac_find_by_cli("cs4398");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w2(&mock, 0x48u, 0x08u, 0xC0u)); /* PDN=1 */
    assert(has_i2c_w2(&mock, 0x48u, 0x08u, 0x80u)); /* PDN=0 */

    cfg.ctrl_bus = DFUNI_CTRL_SPI;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_spi_w3(&mock, false, (uint8_t)(0x48u << 1), 0x08u, 0x80u));

    d = dfuni_dac_find_by_cli("cs43198");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.chip_mode = DFUNI_MODE_DUAL_MONO;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w3(&mock, 0x30u, 0x1000u, 0x00u));
    assert(has_i2c_w3(&mock, 0x31u, 0x1000u, 0x00u));
    cfg.ctrl_bus = DFUNI_CTRL_SPI;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_spi_w4(&mock, false, 0x00u, 0x20u, 0x05u, 0x00u));
    assert(has_spi_w4(&mock, true,  0x00u, 0x10u, 0x00u, 0x00u));

    /* 5. PCM1792A I2C/SPI ATLD/DFTH/MONO & PCM1794A HW */
    d = dfuni_dac_find_by_cli("pcm1792a");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.chip_mode = DFUNI_MODE_DF_BYPASS;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w2(&mock, 0x4Cu, 0x14u, 0x10u)); /* DFTH=1 */
    assert(has_i2c_w2(&mock, 0x4Cu, 0x12u, 0xD0u)); /* ATLD=1, FMT=I2S, MUTE=0 */

    d = dfuni_dac_find_by_cli("pcm1794a");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(mock.total_calls == 0u && strcmp(st.driver_name, "ti_bb_hw") == 0);

    /* 6. AD1955 14-bit linear volume & Dual-Mono */
    d = dfuni_dac_find_by_cli("ad1955");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.chip_mode = DFUNI_MODE_DUAL_MONO;
    cfg.volume_step = 100u;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_spi_w2(&mock, false, 0xBFu, 0xFFu)); /* Reg 2 (0x8000 | 0x3FFF) */
    assert(has_spi_w2(&mock, true,  0xFFu, 0xFFu)); /* Reg 3 (0xC000 | 0x3FFF) */
    assert(has_spi_w2(&mock, true,  0x46u, 0x00u)); /* Reg 1 Mono + Right */

    /* 7. WM8741 7b+9b framing + MODE8X + 5 filters */
    d = dfuni_dac_find_by_cli("wm8741");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    cfg.chip_mode = DFUNI_MODE_DF_BYPASS;
    cfg.internal_filter_idx = 3u; /* Apodizing */
    cfg.volume_step = 100u;
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_i2c_w2(&mock, 0x1Au, 0x0Cu, 0x03u)); /* Reg 0x06 = 3 */
    assert(has_i2c_w2(&mock, 0x1Au, 0x0Eu, 0x40u)); /* Reg 0x07 MODE8X */
    assert(has_i2c_w2(&mock, 0x1Au, 0x01u, 0xFFu)); /* Reg 0x00 = 0x1FF */

    /* 8. BD34301EKV reset + delay + unmute */
    d = dfuni_dac_find_by_cli("bd34301");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(has_delay(&mock));
    assert(has_i2c_w2(&mock, 0x1Cu, 0x00u, 0x01u));
    assert(has_i2c_w2(&mock, 0x1Cu, 0x2Au, 0x00u));

    /* 9. SM5865CM HW-only */
    d = dfuni_dac_find_by_cli("sm5865");
    cfg = (dfuni_runtime_config_t)DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, d->id);
    mock_reset(&mock);
    assert(dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(mock.total_calls == 0u && strcmp(st.driver_name, "npc_hw") == 0);
}

static void test_runtime_and_errors(void) {
    mock_bus_t mock;
    const dfuni_bus_ops_t bus = make_bus(&mock);
    dfuni_driver_status_t st;
    const dfuni_dac_desc_t *es = dfuni_dac_find_by_cli("es9038pro");
    dfuni_runtime_config_t cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
    dfuni_apply_target_defaults(&cfg, es->id);

    /* Set volume / mute / filter */
    mock_reset(&mock);
    assert(dfuni_drv_set_volume(&bus, &cfg, 0u, &st));
    assert(has_i2c_w2(&mock, 0x48u, 0x0Fu, 0xFFu));

    mock_reset(&mock);
    assert(dfuni_drv_set_mute(&bus, &cfg, true, &st));
    assert(has_i2c_w2(&mock, 0x48u, 0x07u, 0x01u));

    mock_reset(&mock);
    assert(dfuni_drv_set_filter(&bus, &cfg, 5u, &st));
    assert(has_i2c_w2(&mock, 0x48u, 0x07u, (uint8_t)(5u << 5)));

    /* Probe ID readback */
    mock_reset(&mock);
    mock.read_id_val = 0x5Du;
    assert(dfuni_drv_probe(&bus, &cfg, &st));
    assert(st.chip_present && st.chip_id_raw == 0x5Du && st.locked);

    /* Simulated I2C NACK on 3rd transaction */
    mock_reset(&mock);
    mock.fail_on_call = 2;
    assert(!dfuni_drv_init_and_apply(&bus, &cfg, &st));
    assert(!st.bus_ok && st.writes_fail > 0u);

    /* NULL bus rejected cleanly on I2C target */
    assert(!dfuni_drv_init_and_apply(NULL, &cfg, &st));
    assert(!st.bus_ok);
}

int main(void) {
    test_volume_curves();
    const uint32_t matrix_count = test_exhaustive_matrix();
    test_flagship_framing();
    test_runtime_and_errors();
    printf("PASS: 56 DAC drivers, %u matrix combos, 8-vendor framing, vol/mute/filter/probe & NACK handling\n",
           (unsigned)matrix_count);
    return 0;
}
