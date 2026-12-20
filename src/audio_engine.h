/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_AUDIO_ENGINE_H
#define DFUNI_AUDIO_ENGINE_H

#include <stdint.h>
#include <stdbool.h>
#include "dfuni_config.h"
#include "dfuni_dac_driver.h"
#include "siggen.h"
#include "tcxo_ctrl.h"

/* Runtime diagnostics for DFUni dual-core DSP & Delta-Sigma audio bridge */
typedef struct {
    uint32_t            dma_rx_level;
    uint32_t            dma_rx_capacity;
    uint32_t            dma_rx_underruns;
    uint32_t            dma_rx_overruns;
    uint32_t            core1_timeouts;
    uint32_t            late_refills;
    float               vcxo_trim_ppm;
    float               latency_ms;
    uint32_t            detected_fs_hz;
    dspmax_clk_family_t clk_family;
    bool                ext_tcxo_detected;
    bool                hw_mclk_active;
    bool                rx_locked;
    bool                muted;
    bool                relay_on;
    uint32_t            measured_tcxo_khz;
    uint8_t             cpu_load_pct;
} audio_engine_status_t;

void audio_engine_init(const dfuni_runtime_config_t *initial_cfg);

void audio_engine_get_config(dfuni_runtime_config_t *out_cfg);
void audio_engine_get_status(audio_engine_status_t *out_status);
void audio_engine_get_driver_status(dfuni_driver_status_t *out_drv);
uint8_t audio_engine_get_cpu_load_pct(void);

/* Source & DSP parameters (DSPMax parity) */
void audio_engine_set_input(dfuni_source_t src);
void audio_engine_set_filter(dspmax_filter_mode_t mode);
bool audio_engine_set_osr(uint8_t osr_factor);
bool audio_engine_set_output_bits(uint8_t bits);
void audio_engine_set_dither(bool enabled);
void audio_engine_set_shaper_order(uint8_t order);
void audio_engine_set_slew_limit(bool limited);
void audio_engine_set_sample_rate(uint32_t fs_hz);
void audio_engine_set_clk_source(dspmax_clk_source_t src);
void audio_engine_set_clk_mode(dspmax_clk_mode_t mode);
void audio_engine_set_vcxo_bw(dspmax_vcxo_bw_t bw);
void audio_engine_set_mclk_out(bool enabled);
bool audio_engine_set_fifo_target(uint16_t target_frames);
bool audio_engine_rescan_tcxo(void);
void audio_engine_set_auto_fs(bool enabled);
void audio_engine_set_mute(bool muted);

/* DFUni Delta-Sigma Target & Register Control (I2C1 / SPI1) */
uint32_t audio_engine_set_target_dac(uint16_t target_id);
bool     audio_engine_set_ctrl_bus(dfuni_ctrl_bus_t bus);
bool     audio_engine_set_audio_fmt(dfuni_audio_fmt_t fmt);
bool     audio_engine_set_chip_mode(dfuni_chip_mode_t mode);
bool     audio_engine_set_internal_filter(uint8_t filter_idx);
void     audio_engine_set_dpll_bw(uint8_t bw);
void     audio_engine_set_sound_color(uint8_t sc);
void     audio_engine_set_thd_comp(int16_t c2, int16_t c3);
void     audio_engine_set_phase_invert(bool invert);
void     audio_engine_set_deemphasis(bool enable);
void     audio_engine_set_hw_vol_sync(bool sync);
void     audio_engine_set_dac_power_down(bool pdn);
void     audio_engine_set_i2c_addr(uint8_t addr_7bit);
void     audio_engine_set_ti_os_rate(uint8_t os_rate);
void     audio_engine_set_ti_ats_rate(uint8_t ats_rate);
void     audio_engine_set_ti_inzd_mute(bool en);
void     audio_engine_set_ti_dfms_stereo(bool en);
void     audio_engine_set_ti_pcmz_en(bool en);
void     audio_engine_set_ti_dz_mode(uint8_t dz_mode);
void     audio_engine_set_ad1955_mclk_mode(uint8_t mode);
void     audio_engine_set_ad1955_zflag_low(bool active_low);
void     audio_engine_set_ad1955_sacd_cfg(uint8_t sacd_cfg);
bool     audio_engine_soft_reset_dac(void);
bool     audio_engine_probe_dac(void);
bool     audio_engine_reapply_dac(void);

/* Polling & Flash guard */
bool audio_engine_poll_control(void);
void audio_engine_poll_supervisor(void);
bool audio_engine_flash_guard(bool begin);

/* Volume & Potentiometer API */
void    audio_engine_set_volume_step(uint8_t step);
void    audio_engine_adjust_volume(int8_t delta);
void    audio_engine_set_volume_db(float db);
uint8_t audio_engine_get_volume_step(void);
float   audio_engine_get_volume_db(void);
bool    audio_engine_is_iso_headroom_active(void);
void    audio_engine_set_vol_curve(dspmax_vol_curve_t curve);
bool    audio_engine_set_vol_ramp_ms(uint8_t ramp_ms);
void    audio_engine_set_vol_pot_enabled(bool enabled);
void    audio_engine_set_vol_pot_filter(dspmax_pot_flt_t filter);

/* Signal Generator API */
void audio_engine_get_siggen_config(siggen_config_t *out_cfg);
void audio_engine_set_siggen_wave(siggen_wave_t wave);
void audio_engine_set_siggen_freq(float freq_hz);
void audio_engine_set_siggen_level_db(float level_dbfs);
void audio_engine_set_siggen_channel(siggen_channel_t ch);

/* Legal OSR helpers for active Delta-Sigma target */
uint8_t audio_engine_max_osr_active(void);
bool    audio_engine_is_osr_valid_active(uint8_t osr_factor);

#endif /* DFUNI_AUDIO_ENGINE_H */
