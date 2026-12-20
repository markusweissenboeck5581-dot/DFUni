/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni Driver: Analog Devices Delta-Sigma Family (3 SPI targets)
 *   - SPI1 16-bit: AD1955 (Tables I/II: bits[1:0] reg addr 00/01, ALL
 *                  non-volume controls exposed; volume registers 10/11 EXCLUDED
 *                  so AD1955 stays at default 0 dB full-scale and 64b DSP
 *                  handles volume)
 *   - SPI1 16-bit: AD1852, AD1855 (14-bit linear volume + control word)
 * ============================================================================ */

#include "dfuni_drivers_internal.h"
#include <string.h>

static const char *const g_ad_filters[2] = { "Sharp", "Slow" };

static bool ad_is_1955(const dfuni_dac_desc_t *d) {
    return (strcmp(d->cli_name, "ad1955") == 0);
}

static bool ad_write16(const dfuni_bus_ops_t *bus,
                       const dfuni_dac_desc_t *d,
                       bool right,
                       uint16_t word,
                       dfuni_driver_status_t *st) {
    const uint8_t frame[2] = {
        (uint8_t)((word >> 8) & 0xFFu),
        (uint8_t)(word & 0xFFu)
    };
    const bool ok = dfuni_bus_spi_w(bus, right, frame, sizeof(frame),
                                    dfuni_spi_baud_for_dac(d), 0u);
    return dfuni_rec_write(ok, st);
}

/* AD1955 Table I: DAC Control Register 0 (bits[1:0] = 00) */
static uint16_t ad1955_reg0(const dfuni_runtime_config_t *cfg,
                            bool right,
                            bool muted,
                            bool force_pdn) {
    uint16_t r = 0x0000u; /* bits[1:0] = 00 => Control Register 0 */

    if (force_pdn || cfg->dac_power_down) {
        r |= (1u << 15); /* Power-Down */
    }
    if (muted) {
        r |= (1u << 14); /* Clickless software mute */
    }

    /* Bits[13:12] Data Format: 00=PCM, 01=External DF, 10=SACD Slave, 11=SACD Master */
    if (cfg->audio_fmt == DFUNI_AUDIO_DSD) {
        r |= (uint16_t)(((cfg->ad1955_sacd_cfg & 0x40u) ? 3u : 2u) << 12);
    } else if (cfg->chip_mode == DFUNI_MODE_DF_BYPASS) {
        r |= (uint16_t)(1u << 12);
    }

    /* Bits[11:10] Output Format: 00=Stereo, 10=Mono Left, 11=Mono Right */
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        r |= (uint16_t)((right ? 3u : 2u) << 10);
    }

    /* Bits[9:8] PCM Sample Rate: 00=48k, 01=96k, 10=192k */
    const uint32_t osr    = (cfg->osr_factor > 0u) ? (uint32_t)cfg->osr_factor : 1u;
    const uint64_t eff_fs = (uint64_t)cfg->sample_rate_hz * (uint64_t)osr;
    if (eff_fs > 100000u) {
        r |= (uint16_t)(2u << 8);
    } else if (eff_fs > 50000u) {
        r |= (uint16_t)(1u << 8);
    }

    /* Bits[7:6] De-Emphasis Curve Select: 00=None, 01=44.1k, 10=32k, 11=48k */
    if (cfg->deemphasis_en) {
        if (cfg->sample_rate_hz == 44100u ||
            cfg->sample_rate_hz == 88200u ||
            cfg->sample_rate_hz == 176400u) {
            r |= (uint16_t)(1u << 6);
        } else {
            r |= (uint16_t)(3u << 6);
        }
    }

    /* Bits[5:4] PCM/EF Serial Data Format: 00=I2S, 01=RJ, 10=DSP, 11=LJ */
    if (cfg->audio_fmt == DFUNI_AUDIO_RJ) {
        r |= (uint16_t)(1u << 4);
    } else if (cfg->audio_fmt == DFUNI_AUDIO_LJ) {
        r |= (uint16_t)(3u << 4);
    }

    /* Bits[3:2] PCM/EF Serial Data Word Width: 00=24b, 01=20b, 10=18b, 11=16b */
    if (cfg->audio_fmt == DFUNI_AUDIO_RJ) {
        if (cfg->output_bits <= 16u)      r |= (uint16_t)(3u << 2);
        else if (cfg->output_bits <= 18u) r |= (uint16_t)(2u << 2);
        else if (cfg->output_bits <= 20u) r |= (uint16_t)(1u << 2);
    }

    return r;
}

/* AD1955 Table II: DAC Control Register 1 (bits[1:0] = 01) */
static uint16_t ad1955_reg1(const dfuni_runtime_config_t *cfg) {
    uint16_t r = 0x0001u; /* bits[1:0] = 01 => Control Register 1 */
    r |= (uint16_t)((uint32_t)(cfg->ad1955_mclk_mode & 0x03u) << 9); /* Bits[10:9]: 0=256fs, 1=512fs, 2=768fs */
    if (cfg->ad1955_zflag_low) {
        r |= (1u << 8); /* Bit 8: Zero Flag Polarity Active Low */
    }
    /* Bits[7:2]: Bit7=SACD Rate, Bit6=SACD Mode, Bits[5:4]=SACD Phase, Bit3=SACD Inv, Bit2=MCLK/BCLK Edge */
    r |= (uint16_t)((uint32_t)(cfg->ad1955_sacd_cfg & 0x3Fu) << 2);
    return r;
}

static bool ad_apply_chip(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          bool right,
                          dfuni_driver_status_t *st) {
    bool ok = true;

    if (ad_is_1955(d)) {
        /* Volume registers 10/11 intentionally excluded: AD1955 stays at default 0 dB. */
        ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, right, true, false), st);
        ok &= ad_write16(bus, d, right, ad1955_reg1(cfg), st);
        ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, right, cfg->muted, false), st);
        return ok;
    }

    /* AD1852 / AD1855: [15:14]=00 Control, 10 L-vol, 11 R-vol */
    const uint16_t vol14 = dfuni_vol_step_to_linear14(cfg->volume_step);
    uint16_t ctrl = 0x0000u;
    if (cfg->audio_fmt == DFUNI_AUDIO_LJ) ctrl |= (1u << 4);
    if (cfg->audio_fmt == DFUNI_AUDIO_RJ) ctrl |= (2u << 4);
    if (cfg->deemphasis_en)               ctrl |= (1u << 2);
    if ((cfg->internal_filter_idx & 0x01u) != 0u) ctrl |= (1u << 1);
    ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | 0x01u), st); /* Muted */
    ok &= ad_write16(bus, d, right, (uint16_t)(0x8000u | (vol14 & 0x3FFFu)), st);
    ok &= ad_write16(bus, d, right, (uint16_t)(0xC000u | (vol14 & 0x3FFFu)), st);
    ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | (cfg->muted ? 0x01u : 0x00u)), st);
    return ok;
}

static bool ad_apply(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        if (st) st->active_ctrl_bus = DFUNI_CTRL_HW;
        return true;
    }
    bool ok = ad_apply_chip(bus, d, cfg, false, st);
    if (cfg->chip_mode == DFUNI_MODE_DUAL_MONO) {
        ok &= ad_apply_chip(bus, d, cfg, true, st);
    }
    if (st) {
        st->chip_present    = ok;
        st->active_ctrl_bus = DFUNI_CTRL_SPI;
        st->fallback_used   = false;
    }
    return ok;
}

static bool ad_set_volume(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t vol_step,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        if (st) st->active_ctrl_bus = DFUNI_CTRL_HW;
        return true;
    }
    if (ad_is_1955(d) || ((d->cap_flags & DFUNI_MCAP_NO_HW_VOL) != 0u)) {
        /* AD1955 volume control excluded; DSP 64-bit engine handles volume. */
        if (st) {
            st->bus_ok          = true;
            st->chip_present    = true;
            st->active_ctrl_bus = DFUNI_CTRL_SPI;
            st->fallback_used   = false;
            st->driver_name     = "ad1955_novol";
        }
        return true;
    }
    const uint16_t vol14 = dfuni_vol_step_to_linear14(vol_step);
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= ad_write16(bus, d, right, (uint16_t)(0x8000u | (vol14 & 0x3FFFu)), st);
        ok &= ad_write16(bus, d, right, (uint16_t)(0xC000u | (vol14 & 0x3FFFu)), st);
    }
    if (st) {
        st->chip_present    = ok;
        st->active_ctrl_bus = DFUNI_CTRL_SPI;
        st->fallback_used   = false;
    }
    return ok;
}

static bool ad_set_mute(const dfuni_bus_ops_t *bus,
                        const dfuni_dac_desc_t *d,
                        const dfuni_runtime_config_t *cfg,
                        bool muted,
                        dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        if (st) st->active_ctrl_bus = DFUNI_CTRL_HW;
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ad_is_1955(d)) {
            ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, right, muted, false), st);
        } else {
            uint16_t ctrl = 0x0000u;
            if (cfg->audio_fmt == DFUNI_AUDIO_LJ) ctrl |= (1u << 4);
            if (cfg->audio_fmt == DFUNI_AUDIO_RJ) ctrl |= (2u << 4);
            if (cfg->deemphasis_en)               ctrl |= (1u << 2);
            if ((cfg->internal_filter_idx & 0x01u) != 0u) ctrl |= (1u << 1);
            ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | (muted ? 0x01u : 0x00u)), st);
        }
    }
    if (st) {
        st->chip_present    = ok;
        st->active_ctrl_bus = DFUNI_CTRL_SPI;
        st->fallback_used   = false;
    }
    return ok;
}

static bool ad_set_filter(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          uint8_t filter_idx,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        if (st) st->active_ctrl_bus = DFUNI_CTRL_HW;
        return true;
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        if (ad_is_1955(d)) {
            /* AD1955 has one fixed internal interpolation filter; keep Reg 1 synced */
            ok &= ad_write16(bus, d, right, ad1955_reg1(cfg), st);
        } else {
            uint16_t ctrl = 0x0000u;
            if (cfg->audio_fmt == DFUNI_AUDIO_LJ) ctrl |= (1u << 4);
            if (cfg->audio_fmt == DFUNI_AUDIO_RJ) ctrl |= (2u << 4);
            if (cfg->deemphasis_en)               ctrl |= (1u << 2);
            if ((filter_idx & 0x01u) != 0u)       ctrl |= (1u << 1);
            ok &= ad_write16(bus, d, right, (uint16_t)(ctrl | (cfg->muted ? 0x01u : 0x00u)), st);
        }
    }
    if (st) {
        st->chip_present    = ok;
        st->active_ctrl_bus = DFUNI_CTRL_SPI;
        st->fallback_used   = false;
    }
    return ok;
}

static bool ad_soft_reset(const dfuni_bus_ops_t *bus,
                          const dfuni_dac_desc_t *d,
                          const dfuni_runtime_config_t *cfg,
                          dfuni_driver_status_t *st) {
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        if (st) st->active_ctrl_bus = DFUNI_CTRL_HW;
        return true;
    }
    if (!ad_is_1955(d)) {
        return ad_apply(bus, d, cfg, st);
    }
    const bool dual = (cfg->chip_mode == DFUNI_MODE_DUAL_MONO);
    bool ok = true;
    for (int side = 0; side < (dual ? 2 : 1); ++side) {
        const bool right = (side == 1);
        ok &= ad_write16(bus, d, right, ad1955_reg0(cfg, right, true, true), st);
    }
    dfuni_bus_delay(bus, 2u);
    ok &= ad_apply(bus, d, cfg, st);
    return ok;
}

static bool ad_probe(const dfuni_bus_ops_t *bus,
                     const dfuni_dac_desc_t *d,
                     const dfuni_runtime_config_t *cfg,
                     dfuni_driver_status_t *st) {
    (void)bus;
    (void)d;
    if (cfg->ctrl_bus == DFUNI_CTRL_HW) {
        dfuni_st_hw_ok(st, "ad_hw");
        if (st) st->active_ctrl_bus = DFUNI_CTRL_HW;
        return true;
    }
    if (st) {
        st->chip_present    = true;
        st->bus_ok          = true;
        st->active_ctrl_bus = DFUNI_CTRL_SPI;
        st->fallback_used   = false;
    }
    return true;
}

static const char *ad_filter_name(const dfuni_dac_desc_t *d, uint8_t filter_idx) {
    if (ad_is_1955(d)) {
        return "Internal";
    }
    return g_ad_filters[filter_idx & 0x01u];
}

const dfuni_vendor_driver_t g_drv_analog_dev = {
    .name        = "analog_dev",
    .apply       = ad_apply,
    .set_volume  = ad_set_volume,
    .set_mute    = ad_set_mute,
    .set_filter  = ad_set_filter,
    .probe       = ad_probe,
    .soft_reset  = ad_soft_reset,
    .filter_name = ad_filter_name
};
