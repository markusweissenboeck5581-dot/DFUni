/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: TI / Burr-Brown Delta-Sigma Family (14 I2C/SPI targets)
 *   - I2C1 / SPI1: PCM1791, PCM1791A, PCM1792, PCM1792A, PCM1795, PCM1796
 *                  (Prefers I2C1; falls back automatically to SPI1-like
 *                   16-bit write-only framing if I2C1 fails / NACKs.
 *                   ALL non-volume registers exposed; chip volume EXCLUDED.)
 *   - I2C1 / SPI1: PCM5121, PCM5122, PCM5141, PCM5142, PCM5242, PCM5252
 *                  (Page 0 SLAS763/SLASE12, Standby-sequenced ROM filter
 *                   selection, I2C1-preferred + SPI1-like fallback.)
 *   - SPI1-only:   PCM1730, PCM1738
 * ============================================================================ */

#include "dfuni_drivers_internal.h"
#include <string.h>

static const char *const g_ti_filters[2] = { "Sharp", "Slow" };
static const char *const g_pcm5_filters[4] = {
    "Normal FIR", "Low Latency", "High Atten", "No-Ring FIR"
};
static const uint8_t g_pcm5_psel[4] = { 0x01u, 0x02u, 0x03u, 0x07u };

static bool ti_is_pcm5xxx(const dfuni_dac_desc_t *d) {
    return (strncmp(d->cli_name, "pcm5", 4) == 0);
}

static bool ti_can_spi_fallback(const dfuni_dac_desc_t *d,
                                const dfuni_runtime_config_t *cfg) {
    return (cfg->ctrl_bus == DFUNI_CTRL_I2C) &&
           ((d->cap_flags & DFUNI_CCAP_SPI) != 0u);
}

static bool ti_vol_excluded(const dfuni_dac_desc_t *d) {
    return (d->cap_flags & DFUNI_MCAP_NO_HW_VOL) != 0u;
}

static bool ti_is_legacy_non_a(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "pcm1791") == 0) ||
           (strcmp(d->cli_name, "pcm1792") == 0);
}

static bool ti_is_pcm1795(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "pcm1795") == 0);
}

static void ti_init_local_status(dfuni_driver_status_t *st,
                                 dfuni_ctrl_bus_t bus_mode,
                                 bool fallback,
                                 const char *name) {
    memset(st, 0, sizeof(*st));
    st->bus_ok          = true;
    st->driver_name     = name;
    st->active_ctrl_bus = bus_mode;
    st->fallback_used   = fallback;
}

static bool ti_write_reg_bus(const dfuni_bus_ops_t *bus,
                             const dfuni_dac_desc_t *d,
                             const dfuni_runtime_config_t *cfg,
                             dfuni_ctrl_bus_t bus_mode,
                             bool right,
                             uint8_t reg,
                             uint8_t val,
                             dfuni_driver_status_t *st) {
    bool ok;
    if (bus_mode == DFUNI_CTRL_SPI) {
        /* 16-bit SPI-like frame: B15=0 (Write), B14:8=IDX[6:0], B7:0=DATA, Mode 0 */
        const uint8_t frame[2] = { (uint8_t)(reg & 0x7Fu), val };
        ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                             dfuni_spi_baud_for_dac(d), 0u);
    } else {
        const uint8_t addr = right ? dfuni_resolve_right_i2c_addr(cfg, d)
                                   : cfg->i2c_addr_7bit;
        ok = dfuni_bus_i2c_w8(bus, addr, reg, val);
    }
    return dfuni_rec_write(ok, st);
}

static uint8_t ti_fmt_bits(const dfuni_dac_desc_t *d,
                           dfuni_audio_fmt_t fmt,
                           uint8_t output_bits) {
    switch (fmt) {
        case DFUNI_AUDIO_LJ:
            return 0x03u; /* 24-bit MSB-first Left-Justified */
        case DFUNI_AUDIO_RJ:
            if (ti_is_pcm1795(d)) {
                /* On PCM1795: 000=16b RJ, 001=32b RJ, 010=24b RJ */
                return (output_bits <= 16u) ? 0x00u : 0x02u;
            }
            if (output_bits <= 16u) return 0x00u; /* 16-bit RJ */
            if (output_bits <= 20u) return 0x01u; /* 20-bit RJ */
            return 0x02u;                         /* 24-bit RJ */
        case DFUNI_AUDIO_I2S:
        case DFUNI_AUDIO_DSD:
        default:
            return 0x05u; /* 24-bit I2S */
    }
}

static uint8_t ti_dmf_bits(const dfuni_runtime_config_t *cfg) {
    if (!cfg->deemphasis_en) {
        return 0x00u;
    }
    if (cfg->sample_rate_hz == 44100u ||
        cfg->sample_rate_hz == 88200u ||
        cfg->sample_rate_hz == 176400u) {
        return 0x08u; /* DMF[1:0] = 10 -> 44.1 kHz */
    }
    return 0x04u;     /* DMF[1:0] = 01 -> 48 kHz */
}

static uint8_t ti_reg12(const dfuni_dac_desc_t *d,
                        const dfuni_runtime_config_t *cfg,
                        bool muted) {
    /* B7: ATLD=0 when chip volume is excluded (PCM179x); 1 otherwise (PCM1730/1738) */
    const uint8_t atld = ti_vol_excluded(d) ? 0x00u : 0x80u;
    return (uint8_t)(atld |
                     (uint8_t)(ti_fmt_bits(d, cfg->audio_fmt, cfg->output_bits) << 4) |
                     ti_dmf_bits(cfg) |
                     (cfg->deemphasis_en ? 0x02u : 0x00u) |
                     (muted ? 0x01u : 0x00u));
}

static uint8_t ti_reg13(const dfuni_runtime_config_t *cfg, uint8_t filter_idx) {
    return (uint8_t)((cfg->phase_invert ? 0x80u : 0x00u) |
                     (uint8_t)((cfg->ti_ats_rate & 0x03u) << 5) |
                     (cfg->dac_power_down ? 0x10u : 0x00u) |
                     (cfg->ti_dfms_stereo ? 0x04u : 0x00u) |
                     ((filter_idx & 0x01u) ? 0x02u : 0x00u) |
                     (cfg->ti_inzd_mute ? 0x01u : 0x00u));
}

static uint8_t ti_reg14(const dfuni_runtime_config_t *cfg, bool right, bool srst) {
    uint8_t reg14 = (uint8_t)(cfg->ti_os_rate & 0x03u); /* OS[1:0]: 0=64x, 1=128x, 2=32x */
    if (srst) {
        reg14 |= 0x40u; /* SRST */
    }
    if (cfg->audio_fmt == DFUNI_AUDIO_DSD) {
        reg14 |= 0x20u; /* DSD */
    }
    if (cfg->chip_mode == DFUNI_MODE_DF_BYPASS) {
        reg14 |= 0x10u; /* DFTH */
    }
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        reg14 |= 0x08u; /* MONO */
        if (right) {
            reg14 |= 0x04u; /* CHSL: 0=L, 1=R */
        }
    }
    return reg14;
}

static uint8_t ti_reg15(const dfuni_runtime_config_t *cfg) {
    return (uint8_t)((uint8_t)((cfg->ti_dz_mode & 0x03u) << 1) |
                     (cfg->ti_pcmz_en ? 0x01u : 0x00u));
}

/* ============================================================================
 * PCM5xxx Page 0 Helpers (PCM5121 / 5122 / 5141 / 5142 / 5242 / 5252)
 * ============================================================================ */
static uint8_t ti_vol_step_to_pcm5xxx(uint8_t vol_step) {
    if (vol_step >= 100u) return 0x30u; /* 0.0 dB (never adds positive gain) */
    if (vol_step == 0u)   return 0xFFu; /* Mute */
    return (uint8_t)(0x30u + ((uint32_t)(100u - vol_step) * (0xFFu - 0x30u) + 50u) / 100u);
}

static uint8_t pcm5_reg28(const dfuni_runtime_config_t *cfg) {
    uint8_t afmt = 0x00u; /* I2S */
    uint8_t alen = 0x02u; /* 24-bit */
    if (cfg->audio_fmt == DFUNI_AUDIO_LJ) {
        afmt = 0x10u;
    } else if (cfg->audio_fmt == DFUNI_AUDIO_RJ) {
        afmt = 0x20u;
        if (cfg->output_bits <= 16u)      alen = 0x00u;
        else if (cfg->output_bits <= 20u) alen = 0x01u;
        else                              alen = 0x02u;
    }
    return (uint8_t)(afmt | alen);
}

static uint8_t pcm5_reg2a(const dfuni_runtime_config_t *cfg, bool right) {
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        return right ? 0x21u : 0x12u; /* Dual-Mono R: AUPL=R,AUPR=R | L: AUPL=L,AUPR=L */
    }
    return 0x11u; /* Stereo: AUPL=L, AUPR=R */
}

static uint8_t pcm5_reg02_final(const dfuni_runtime_config_t *cfg) {
    return cfg->dac_power_down ? 0x01u : 0x00u; /* RQPD = bit 0 */
}

static uint8_t pcm5_reg03(bool muted) {
    return muted ? 0x11u : 0x00u; /* RQML = bit 4, RQMR = bit 0 */
}

static uint8_t pcm5_reg07(const dfuni_runtime_config_t *cfg) {
    return cfg->deemphasis_en ? 0x10u : 0x00u; /* DEMP = bit 4 */
}

static uint8_t pcm5_reg41(const dfuni_runtime_config_t *cfg) {
    return cfg->ti_inzd_mute ? 0x07u : 0x00u; /* AMRE | AMLE | AMLR */
}

static bool pcm5_apply_chip_bus(const dfuni_bus_ops_t *bus,
                                const dfuni_dac_desc_t *d,
                                const dfuni_runtime_config_t *cfg,
                                dfuni_ctrl_bus_t bus_mode,
                                bool right,
                                dfuni_driver_status_t *st) {
    const uint8_t vol = cfg->hw_vol_sync ? ti_vol_step_to_pcm5xxx(cfg->volume_step) : 0x30u;
    const uint8_t psel = g_pcm5_psel[cfg->internal_filter_idx & 0x03u];

    /* Short-circuit immediately on failure to avoid repeated I2C timeouts before SPI fallback */
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x00u, 0x00u, st)) return false; /* Page 0 */
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x03u, 0x11u, st)) return false; /* Soft mute L+R */
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x02u, 0x10u, st)) return false; /* Standby */
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x28u, pcm5_reg28(cfg), st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x2Au, pcm5_reg2a(cfg, right), st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x2Bu, psel, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x07u, pcm5_reg07(cfg), st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x41u, pcm5_reg41(cfg), st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x3Du, vol, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x3Eu, vol, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x02u, pcm5_reg02_final(cfg), st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x03u, pcm5_reg03(cfg->muted), st)) return false;
    return true;
}

static bool pcm5_apply_bus(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           dfuni_ctrl_bus_t bus_mode,
                           dfuni_driver_status_t *st) {
    if (!pcm5_apply_chip_bus(bus, d, cfg, bus_mode, false, st)) {
        return false;
    }
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        if (!pcm5_apply_chip_bus(bus, d, cfg, bus_mode, true, st)) {
            return false;
        }
    }
    return true;
}

static bool pcm5_vol_bus(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         dfuni_ctrl_bus_t bus_mode,
                         uint8_t vol_step,
                         dfuni_driver_status_t *st) {
    const uint8_t vol  = ti_vol_step_to_pcm5xxx(vol_step);
    const bool    dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x00u, 0x00u, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x3Du, vol, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x3Eu, vol, st)) return false;
    }
    return true;
}

static bool pcm5_mute_bus(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_ctrl_bus_t bus_mode,
                          bool muted,
                          dfuni_driver_status_t *st) {
    const uint8_t reg03 = pcm5_reg03(muted);
    const bool    dual  = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x00u, 0x00u, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x03u, reg03, st)) return false;
    }
    return true;
}

static bool pcm5_filter_bus(const dfuni_bus_ops_t *bus,
                            const dfuni_dac_desc_t *d,
                            const dfuni_runtime_config_t *cfg,
                            dfuni_ctrl_bus_t bus_mode,
                            uint8_t filter_idx,
                            dfuni_driver_status_t *st) {
    const uint8_t psel = g_pcm5_psel[filter_idx & 0x03u];
    const bool    dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x00u, 0x00u, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x02u, 0x10u, st)) return false; /* Standby */
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x2Bu, psel, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x02u, pcm5_reg02_final(cfg), st)) return false;
    }
    return true;
}

static bool pcm5_soft_reset_bus(const dfuni_bus_ops_t *bus,
                                const dfuni_dac_desc_t *d,
                                const dfuni_runtime_config_t *cfg,
                                dfuni_ctrl_bus_t bus_mode,
                                dfuni_driver_status_t *st) {
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x00u, 0x00u, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x02u, 0x10u, st)) return false; /* Standby */
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x01u, 0x11u, st)) return false; /* RSTM | RSTR */
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x01u, 0x00u, st)) return false; /* Clear reset */
    }
    dfuni_bus_delay(bus, 2u);
    return pcm5_apply_bus(bus, d, cfg, bus_mode, st);
}

/* ============================================================================
 * PCM179x / PCM173x Operations
 * ============================================================================ */
static bool ti_apply_chip_bus(const dfuni_bus_ops_t *bus,
                              const dfuni_dac_desc_t *d,
                              const dfuni_runtime_config_t *cfg,
                              dfuni_ctrl_bus_t bus_mode,
                              bool right,
                              dfuni_driver_status_t *st) {
    const uint8_t reg12_muted = ti_reg12(d, cfg, true);
    const uint8_t reg12_final = ti_reg12(d, cfg, cfg->muted);
    const uint8_t reg13       = ti_reg13(cfg, cfg->internal_filter_idx);
    const uint8_t reg14       = ti_reg14(cfg, right, false);
    const uint8_t reg15       = ti_reg15(cfg);

    /* Short-circuit immediately on failure to avoid repeated I2C timeouts before SPI fallback */
    if (!ti_vol_excluded(d)) {
        /* PCM1730 / PCM1738 only: attenuation 0xFF = 0 dB .. 0x00 = mute */
        const uint8_t att = dfuni_vol_step_to_akm_att(cfg->volume_step);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x10u, att, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x11u, att, st)) return false;
    }
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x12u, reg12_muted, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x13u, reg13, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x14u, reg14, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x15u, reg15, st)) return false;
    if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x12u, reg12_final, st)) return false;
    return true;
}

static bool ti_apply_bus(const dfuni_bus_ops_t *bus,
                         const dfuni_dac_desc_t *d,
                         const dfuni_runtime_config_t *cfg,
                         dfuni_ctrl_bus_t bus_mode,
                         dfuni_driver_status_t *st) {
    if (!ti_apply_chip_bus(bus, d, cfg, bus_mode, false, st)) {
        return false;
    }
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        if (!ti_apply_chip_bus(bus, d, cfg, bus_mode, true, st)) {
            return false;
        }
    }
    return true;
}

static bool ti_soft_reset_bus(const dfuni_bus_ops_t *bus,
                              const dfuni_dac_desc_t *d,
                              const dfuni_runtime_config_t *cfg,
                              dfuni_ctrl_bus_t bus_mode,
                              dfuni_driver_status_t *st) {
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x14u,
                              ti_reg14(cfg, right, true), st)) {
            return false;
        }
    }
    dfuni_bus_delay(bus, 2u);
    return ti_apply_bus(bus, d, cfg, bus_mode, st);
}

static bool ti_vol_bus(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       const dfuni_runtime_config_t *cfg,
                       dfuni_ctrl_bus_t bus_mode,
                       uint8_t vol_step,
                       dfuni_driver_status_t *st) {
    const uint8_t att  = dfuni_vol_step_to_akm_att(vol_step);
    const bool    dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x10u, att, st)) return false;
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, right, 0x11u, att, st)) return false;
    }
    return true;
}

static bool ti_mute_bus(const dfuni_bus_ops_t *bus,
                        const dfuni_dac_desc_t *d,
                        const dfuni_runtime_config_t *cfg,
                        dfuni_ctrl_bus_t bus_mode,
                        bool muted,
                        dfuni_driver_status_t *st) {
    const uint8_t reg12 = ti_reg12(d, cfg, muted);
    const bool    dual  = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, (side == 1), 0x12u, reg12, st)) return false;
    }
    return true;
}

static bool ti_filter_bus(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_ctrl_bus_t bus_mode,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *st) {
    const uint8_t reg13 = ti_reg13(cfg, filter_idx);
    const bool    dual  = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        if (!ti_write_reg_bus(bus, d, cfg, bus_mode, (side == 1), 0x13u, reg13, st)) return false;
    }
    return true;
}

typedef enum {
    TI_OP_APPLY = 0,
    TI_OP_VOLUME,
    TI_OP_MUTE,
    TI_OP_FILTER,
    TI_OP_SOFT_RESET
} ti_op_t;

static bool ti_dispatch_op(const dfuni_bus_ops_t *bus,
                           const dfuni_dac_desc_t *d,
                           const dfuni_runtime_config_t *cfg,
                           dfuni_ctrl_bus_t bus_mode,
                           ti_op_t op,
                           uint8_t u8_arg,
                           bool bool_arg,
                           dfuni_driver_status_t *st) {
    if (ti_is_pcm5xxx(d)) {
        switch (op) {
            case TI_OP_APPLY:      return pcm5_apply_bus(bus, d, cfg, bus_mode, st);
            case TI_OP_VOLUME:     return pcm5_vol_bus(bus, d, cfg, bus_mode, u8_arg, st);
            case TI_OP_MUTE:       return pcm5_mute_bus(bus, d, cfg, bus_mode, bool_arg, st);
            case TI_OP_FILTER:     return pcm5_filter_bus(bus, d, cfg, bus_mode, u8_arg, st);
            case TI_OP_SOFT_RESET: return pcm5_soft_reset_bus(bus, d, cfg, bus_mode, st);
        }
        return false;
    }
    switch (op) {
        case TI_OP_APPLY:      return ti_apply_bus(bus, d, cfg, bus_mode, st);
        case TI_OP_VOLUME:     return ti_vol_bus(bus, d, cfg, bus_mode, u8_arg, st);
        case TI_OP_MUTE:       return ti_mute_bus(bus, d, cfg, bus_mode, bool_arg, st);
        case TI_OP_FILTER:     return ti_filter_bus(bus, d, cfg, bus_mode, u8_arg, st);
        case TI_OP_SOFT_RESET: return ti_soft_reset_bus(bus, d, cfg, bus_mode, st);
    }
    return false;
}

static bool ti_run_op_with_fallback(const dfuni_bus_ops_t *bus,
                                    const dfuni_dac_desc_t *d,
                                    const dfuni_runtime_config_t *cfg,
                                    ti_op_t op,
                                    uint8_t u8_arg,
                                    bool bool_arg,
                                    dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        if (st) {
            st->active_ctrl_bus = DFUNI_CTRL_HW;
            st->fallback_used   = false;
        }
        return true;
    }

    const dfuni_ctrl_bus_t primary = cfg->ctrl_bus;
    const char *primary_name = (primary == DFUNI_CTRL_SPI) ? "ti_bb_spi" : "ti_bb_i2c";
    dfuni_driver_status_t tmp_st;
    ti_init_local_status(&tmp_st, primary, false, primary_name);

    const bool ok = ti_dispatch_op(bus, d, cfg, primary, op, u8_arg, bool_arg, &tmp_st);
    if (ok) {
        tmp_st.chip_present = true;
        if (op == TI_OP_APPLY || op == TI_OP_SOFT_RESET) {
            tmp_st.locked = true;
        }
        if (st) *st = tmp_st;
        return true;
    }

    if (ti_can_spi_fallback(d, cfg) && bus && bus->spi_write) {
        dfuni_driver_status_t spi_st;
        ti_init_local_status(&spi_st, DFUNI_CTRL_SPI, true, "ti_bb_spi_fb");
        const bool spi_ok = ti_dispatch_op(bus, d, cfg, DFUNI_CTRL_SPI, op, u8_arg, bool_arg, &spi_st);
        spi_st.chip_present = spi_ok;
        if (op == TI_OP_APPLY || op == TI_OP_SOFT_RESET) {
            spi_st.locked = spi_ok;
        }
        if (st) *st = spi_st;
        return spi_ok;
    }

    tmp_st.chip_present = false;
    if (st) *st = tmp_st;
    return false;
}

static bool ti_apply(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    return ti_run_op_with_fallback(bus, d, cfg, TI_OP_APPLY, 0u, false, st);
}

static bool ti_set_volume(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t vol_step,
                          dfuni_driver_status_t *st) {
    if (ti_vol_excluded(d) || cfg->ctrl_bus == DFUNI_CTRL_HW) {
        if (st) {
            st->bus_ok          = true;
            st->chip_present    = true;
            st->active_ctrl_bus = cfg->ctrl_bus;
            st->fallback_used   = false;
            st->driver_name     = (cfg->ctrl_bus == DFUNI_CTRL_HW) ? "ti_bb_hw" : "ti_bb_novol";
        }
        return true;
    }
    return ti_run_op_with_fallback(bus, d, cfg, TI_OP_VOLUME, vol_step, false, st);
}

static bool ti_set_mute(const dfuni_bus_ops_t *bus,
                        const dfuni_dac_desc_t *d,
                        const dfuni_runtime_config_t *cfg,
                        bool muted,
                        dfuni_driver_status_t *st) {
    return ti_run_op_with_fallback(bus, d, cfg, TI_OP_MUTE, 0u, muted, st);
}

static bool ti_set_filter(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *st) {
    return ti_run_op_with_fallback(bus, d, cfg, TI_OP_FILTER, filter_idx, false, st);
}

static bool ti_soft_reset(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_driver_status_t *st) {
    return ti_run_op_with_fallback(bus, d, cfg, TI_OP_SOFT_RESET, 0u, false, st);
}

static bool ti_probe(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ti_bb_hw");
        if (st) {
            st->active_ctrl_bus = DFUNI_CTRL_HW;
            st->fallback_used   = false;
        }
        return true;
    }
    if (cfg->ctrl_bus == DFUNI_CTRL_SPI) {
        if (st) {
            st->chip_present    = true;
            st->bus_ok          = true;
            st->active_ctrl_bus = DFUNI_CTRL_SPI;
            st->fallback_used   = false;
            st->driver_name     = "ti_bb_spi";
        }
        return true;
    }

    uint8_t val = 0u;
    bool ok = false;
    if (ti_is_pcm5xxx(d)) {
        /* Select Page 0, then read Reg 118 (0x76 Power/Operation State) */
        ok = dfuni_bus_i2c_w8(bus, cfg->i2c_addr_7bit, 0x00u, 0x00u);
        if (ok) {
            ok = dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, 0x76u, &val);
        }
    } else {
        const uint8_t probe_reg = ti_is_legacy_non_a(d) ? 0x16u : 0x17u;
        ok = dfuni_bus_i2c_r8(bus, cfg->i2c_addr_7bit, probe_reg, &val);
    }

    if (ok) {
        if (st) {
            st->bus_ok          = true;
            st->chip_present    = true;
            st->chip_id_raw     = val;
            st->locked          = true;
            st->active_ctrl_bus = DFUNI_CTRL_I2C;
            st->fallback_used   = false;
            st->driver_name     = "ti_bb_i2c";
        }
        return true;
    }

    if (ti_can_spi_fallback(d, cfg) && bus && bus->spi_write) {
        if (st) {
            st->bus_ok          = true;
            st->chip_present    = true;
            st->chip_id_raw     = 0u;
            st->locked          = false;
            st->active_ctrl_bus = DFUNI_CTRL_SPI;
            st->fallback_used   = true;
            st->driver_name     = "ti_bb_spi_fb";
        }
        return true;
    }

    if (st) {
        st->bus_ok          = false;
        st->chip_present    = false;
        st->chip_id_raw     = 0u;
        st->locked          = false;
        st->active_ctrl_bus = DFUNI_CTRL_I2C;
        st->fallback_used   = false;
        st->driver_name     = "ti_bb_i2c";
    }
    return false;
}

static const char *ti_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    if (ti_is_pcm5xxx(d)) {
        return g_pcm5_filters[filter_idx & 0x03u];
    }
    return g_ti_filters[filter_idx & 0x01u];
}

const dfuni_vendor_driver_t g_drv_ti_bb = {
    .name        = "ti_burrbrown",
    .apply       = ti_apply,
    .set_volume  = ti_set_volume,
    .set_mute    = ti_set_mute,
    .set_filter  = ti_set_filter,
    .probe       = ti_probe,
    .soft_reset  = ti_soft_reset,
    .filter_name = ti_filter_name
};
