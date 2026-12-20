/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DFUni - Dual-Core DSP & Delta-Sigma Serial Audio Bridge (RP2350 / Pico 2)
 *
 *   - PIO0 SM0: I2S Slave RX (GP1/2/3) -> 32 KB DMA RX ring (4096 frames)
 *   - PIO0 SM1: MCLK fallback (GP13) when ext TCXO / clk_gpout0 is inactive
 *   - PIO1 SM0: 1-wire stereo SE serial TX (I2S / LJ / RJ) on GP6/GP14/GP15 ONLY
 *   - PIO2 SM1: Hardware LRCLK period measurement (GP3) for Auto-Fs
 *   - STRICT PIN ISOLATION: NEVER touches GP7, GP10, GP11, GP22, GP26, GP27!
 *   - Control path: dfuni_drv_* over isolated I2C1 (GP10/11) & SPI1 (GP26/27/22/7)
 * ============================================================================ */

#include "audio_engine.h"
#include "filter_profiles.h"
#include "dfuni_dac_catalog.h"
#include "dfuni_ctrl_bus.h"
#include "dfuni_audio_pack.h"
#include "audio_dma.h"
#include "rt02.h"
#include "soft_vcxo.h"
#include "fir_filter.h"
#include "tcxo_ctrl.h"
#include "event_log.h"
#include "perf_diag.h"

#include <string.h>
#include <math.h>
#include <limits.h>
#include "pico.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/time.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

#include "i2s_slave_in.pio.h"
#include "mclk_out.pio.h"
#include "dac_out_std_i2s.pio.h"
#include "dac_out_std_lj.pio.h"
#include "lrclk_measure.pio.h"

#define RELAY_RELEASE_DELAY_MS 300u

static dfuni_runtime_config_t g_cfg;
static dfuni_driver_status_t  g_drv_status;
static bool                   g_user_dither_pref = true;

typedef struct {
    dfuni_runtime_config_t cfg;
    uint32_t               input_frames;
    int32_t                target_gain_q31;
    int32_t                gain_alpha_q31;
} core1_block_job_t;

static core1_block_job_t g_block_job;
static atomic_bool       g_core1_ready;
static rt02_job_t        g_right_job;
static uint32_t          g_wait_budget_us;
static volatile uint32_t g_core1_timeouts;
static volatile bool     g_reset_right;
#if DSPMAX_ENABLE_PERF_DIAG
static uint32_t          g_right_cycles;
#endif

static uint32_t g_block_input_frames = 8u;
static uint32_t g_block_osr_samples  = 8u;
static int32_t  g_gain_alpha_q31     = 1;

static volatile bool     g_muted     = false;
static volatile bool     g_rx_locked = false;
static volatile uint32_t g_underruns = 0u;
static volatile uint32_t g_overruns  = 0u;

static volatile uint32_t g_dsp_busy_us_acc   = 0u;
static volatile uint8_t  g_cpu_load_pct      = 0u;
static uint32_t          g_load_win_start_us = 0u;

static volatile bool   g_flash_busy    = false;
static bool            g_relay_on      = false;
static bool            g_sig_ok_prev   = false;
static bool            g_auto_muted    = false;
static absolute_time_t g_sig_ok_since;
static uint32_t        g_sup_underruns = 0u;
static uint32_t        g_sup_overruns  = 0u;
static bool            g_sup_locked    = false;
static uint32_t        g_sup_fs_seen   = 0u;

static int32_t g_vol_gain_q31_lut[DSPMAX_VOL_STEPS_MAX + 1u];
static float   g_vol_db_lut[DSPMAX_VOL_STEPS_MAX + 1u];
static int32_t g_iso_headroom_q31 = INT32_MAX;

static audio_dma_t            g_audio_dma;
static uint32_t               g_silence[AUDIO_DMA_TX_MAX_WORDS];
static soft_vcxo_t            g_vcxo;
static siggen_t               g_siggen;
static dspmax_channel_state_t g_ch_left;
static dspmax_channel_state_t g_ch_right;
static int32_t                g_in_right_blk[DSPMAX_MAX_INPUT_FRAMES];
static int32_t                g_out_left_blk[DSPMAX_MAX_OSR_SAMPLES];
static int32_t                g_out_right_blk[DSPMAX_MAX_OSR_SAMPLES];

static PIO                  g_rx_pio         = pio0;
static uint                 g_sm_i2s_in      = 0u;
static uint                 g_sm_mclk        = 1u;
static uint                 g_mclk_prog_off  = 0u;
static bool                 g_hw_mclk_active = false;

static PIO                  g_dac_pio        = pio1;
static uint                 g_sm_dac         = 0u;
static const pio_program_t *g_dac_prog       = NULL;
static uint                 g_dac_prog_off   = 0u;

/* PIO2 SM1 only (GP3 read-only LRCLK period measurement). SM0/GP10/GP11 untouched! */
static PIO                  g_meas_pio       = pio2;
static uint                 g_sm_lrclk_meas  = 1u;

static uint32_t            g_detected_fs_hz    = 0u;
static uint32_t            g_pending_fs_hz     = 0u;
static uint8_t             g_pending_fs_streak = 0u;
static uint8_t             g_no_lrclk_polls    = 0u;
static absolute_time_t     g_next_ctrl_poll;
static dspmax_clk_family_t g_active_clk_family = DSPMAX_CLK_FAMILY_48K;
static uint32_t            g_vcxo_frame_acc    = 0u;

static inline bool __not_in_flash_func(is_iso_headroom_active)(const dfuni_runtime_config_t *cfg) {
    return (cfg->osr_factor > DSPMAX_OSR_1X) && (cfg->filter_mode != DSPMAX_FILTER_NOS);
}

static inline bool use_chip_hw_volume(const dfuni_runtime_config_t *cfg) {
    return cfg->hw_vol_sync &&
           (cfg->ctrl_bus != DFUNI_CTRL_HW) &&
           dfuni_hw_vol_allowed(dfuni_dac_find(cfg->target_dac_id));
}

static inline bool __not_in_flash_func(uses_hw_phase_invert)(const dfuni_runtime_config_t *cfg) {
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg->target_dac_id);
    return (d->vendor == DFUNI_VENDOR_TI_BB) &&
           (strncmp(d->cli_name, "pcm5", 4) != 0) &&
           (cfg->ctrl_bus != DFUNI_CTRL_HW);
}

static void relay_drop(void) {
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    g_relay_on    = false;
    g_sig_ok_prev = false;
}

static void rebuild_volume_lut(dspmax_vol_curve_t curve) {
    int32_t tmp_q31[DSPMAX_VOL_STEPS_MAX + 1u];
    float   tmp_db[DSPMAX_VOL_STEPS_MAX + 1u];

    tmp_q31[0] = 0;
    tmp_db[0]  = -120.0f;
    for (uint32_t s = 1u; s < DSPMAX_VOL_STEPS_MAX; ++s) {
        const double u   = (double)s / (double)DSPMAX_VOL_STEPS_MAX;
        const double inv = 1.0 - u;
        double       db  = 0.0;
        double       lin = 1.0;

        if (curve == DSPMAX_VOL_CURVE_LOG) {
            db  = (double)DSPMAX_VOL_MIN_DB * inv;
            lin = pow(10.0, db / 20.0);
        } else if (curve == DSPMAX_VOL_CURVE_LIN) {
            db  = 20.0 * log10(u);
            lin = u;
        } else {
            db  = -60.0 * pow(inv, 1.45) - 18.0 * pow(inv, 6.0);
            lin = pow(10.0, db / 20.0);
        }
        tmp_db[s]  = (float)db;
        tmp_q31[s] = (int32_t)(lin * 2147483647.0);
    }
    tmp_db[DSPMAX_VOL_STEPS_MAX]  = 0.0f;
    tmp_q31[DSPMAX_VOL_STEPS_MAX] = INT32_MAX;

    const uint32_t save = save_and_disable_interrupts();
    memcpy(g_vol_db_lut, tmp_db, sizeof(g_vol_db_lut));
    memcpy(g_vol_gain_q31_lut, tmp_q31, sizeof(g_vol_gain_q31_lut));
    restore_interrupts(save);
}

static void rebuild_gain_alpha(uint32_t osr_fs_hz, uint8_t ramp_ms) {
    const double osr_fs_d = (double)osr_fs_hz;
    const double tau_s    = (double)((ramp_ms > 0u) ? ramp_ms : DSPMAX_VOL_RAMP_DEFAULT_MS) * 0.001;
    const double a        = (osr_fs_d > 1.0 && tau_s > 0.0) ? (1.0 / (tau_s * osr_fs_d)) : 1.0;
    int32_t      qa;
    if (a >= 1.0) {
        qa = INT32_MAX;
    } else {
        qa = (int32_t)(a * 2147483647.0);
        if (qa < 1) {
            qa = 1;
        }
    }
    const uint32_t save = save_and_disable_interrupts();
    g_gain_alpha_q31 = qa;
    restore_interrupts(save);
}

static bool is_valid_sample_rate(uint32_t fs_hz) {
    return (fs_hz == 44100u  || fs_hz == 48000u  ||
            fs_hz == 88200u  || fs_hz == 96000u  ||
            fs_hz == 176400u || fs_hz == 192000u);
}

static bool is_valid_output_bits(uint8_t bits) {
    return (bits == 16u || bits == 18u || bits == 20u || bits == 24u);
}

static uint8_t max_osr_for_cfg(const dfuni_runtime_config_t *cfg) {
    const dfuni_dac_desc_t *d = dfuni_dac_find(cfg->target_dac_id);
    static const uint8_t k_osrs[4] = { 8u, 4u, 2u, 1u };
    for (uint32_t i = 0u; i < 4u; ++i) {
        const uint8_t osr = k_osrs[i];
        if (osr == 1u) {
            return 1u;
        }
        if (((uint64_t)cfg->sample_rate_hz * (uint64_t)osr) <= (uint64_t)d->max_fs_hz) {
            return osr;
        }
    }
    return 1u;
}

uint8_t audio_engine_max_osr_active(void) {
    const uint32_t save = save_and_disable_interrupts();
    const dfuni_runtime_config_t tmp = g_cfg;
    restore_interrupts(save);
    return max_osr_for_cfg(&tmp);
}

bool audio_engine_is_osr_valid_active(uint8_t osr_factor) {
    if (osr_factor != 1u && osr_factor != 2u && osr_factor != 4u && osr_factor != 8u) {
        return false;
    }
    if (osr_factor == 1u) {
        return true;
    }
    const uint32_t save = save_and_disable_interrupts();
    const dfuni_runtime_config_t tmp = g_cfg;
    restore_interrupts(save);
    const dfuni_dac_desc_t *d = dfuni_dac_find(tmp.target_dac_id);
    return (((uint64_t)tmp.sample_rate_hz * (uint64_t)osr_factor) <= (uint64_t)d->max_fs_hz);
}

static uint32_t input_frames_for_osr(uint8_t osr) {
    return (osr == DSPMAX_OSR_1X) ? 8u : 4u;
}

static dfuni_runtime_config_t effective_drv_cfg(void) {
    dfuni_runtime_config_t eff = g_cfg;
    if (g_drv_status.fallback_used && eff.ctrl_bus == DFUNI_CTRL_I2C) {
        eff.ctrl_bus = g_drv_status.active_ctrl_bus;
    }
    return eff;
}

static void apply_driver_and_log(bool full_init) {
    bool ok;
    if (full_init) {
        ok = dfuni_drv_init_and_apply(dfuni_ctrl_bus_ops(), &g_cfg, &g_drv_status);
    } else {
        ok = dfuni_drv_probe(dfuni_ctrl_bus_ops(), &g_cfg, &g_drv_status);
    }
    if (ok && g_drv_status.fallback_used) {
        event_log_push(EVT_INFO, EVT_POST_DAC_OK, 0xFB01u);
    } else if (!ok && g_cfg.ctrl_bus != DFUNI_CTRL_HW) {
        event_log_push(EVT_WARN, EVT_POST_DAC_ERR, (uint16_t)g_drv_status.writes_fail);
    }
}

/* ============================================================================
 * Core 1 Worker (RAM-resident): Right channel parallel FIR
 * ============================================================================ */
static void __not_in_flash_func(core1_right_channel_worker)(void) {
    perf_diag_init_core(1u);
    atomic_store_explicit(&g_core1_ready, true, memory_order_release);
    while (true) {
        while (!rt02_pending(&g_right_job)) {
            __wfe();
        }
        const dfuni_runtime_config_t *local_cfg  = &g_block_job.cfg;
        const uint32_t                frames     = g_block_job.input_frames;
        const uint32_t                osr        = (uint32_t)local_cfg->osr_factor;
        const int32_t                 tgain_q31  = g_block_job.target_gain_q31;
        const int32_t                 galpha_q31 = g_block_job.gain_alpha_q31;

#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c1_0 = perf_diag_now_c1();
#endif
        for (uint32_t f = 0u; f < frames; ++f) {
            dspmax_process_sample(&g_ch_right,
                                  g_in_right_blk[f],
                                  local_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_right_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c1_1 = perf_diag_now_c1();
        g_right_cycles = perf_diag_delta_cycles(g_perf_diag.timer_src[1], t_c1_0, t_c1_1);
#endif
        rt02_publish(&g_right_job, false);
    }
}

static inline uint32_t __not_in_flash_func(block_now_us)(void) {
    return timer_hw->timerawl;
}

static void __not_in_flash_func(audio_tx_block_fill_inner)(uint32_t *block, uint32_t block_words, uint32_t start_us) {
    const dfuni_runtime_config_t block_cfg = g_cfg;
    const uint32_t osr    = (uint32_t)block_cfg.osr_factor;
    const uint32_t frames = g_block_input_frames;
    const uint32_t osr_n  = g_block_osr_samples;
    const bool use_siggen = (block_cfg.source == DFUNI_SRC_SIGGEN) &&
                            (g_siggen.cfg.wave != SIGGEN_WAVE_OFF);

    if (!use_siggen) {
        if (block_cfg.source != DFUNI_SRC_I2S_SLAVE) {
            memset(block, 0, block_words * sizeof(uint32_t));
            return;
        }
        const uint32_t level = audio_dma_rx_level_frames(&g_audio_dma);
        const rx_action_t action = rx_action(g_rx_locked, level,
                                             g_audio_dma.rx_target_frames, frames);
        if (action != RX_READ) {
            if (action == RX_UNDERRUN || action == RX_OVERRUN) {
                if (action == RX_UNDERRUN) ++g_underruns;
                else ++g_overruns;
                perf_diag_record_rx_fifo_err(action == RX_OVERRUN);
                audio_dma_rx_reset_read_ptr(&g_audio_dma);
            }
            if (action != RX_WAIT) {
                g_rx_locked      = (action == RX_LOCK);
                g_vcxo_frame_acc = 0u;
                soft_vcxo_reset(&g_vcxo);
            }
            memset(block, 0, block_words * sizeof(uint32_t));
            return;
        }
    }

    if (rt02_pending(&g_right_job)) {
        memset(block, 0, block_words * sizeof(uint32_t));
        return;
    }
    if (g_reset_right) {
        dspmax_channel_reset_shaper(&g_ch_right);
        g_reset_right = false;
    }

    int32_t in_left_blk[DSPMAX_MAX_INPUT_FRAMES];
    if (use_siggen) {
        for (uint32_t f = 0u; f < frames; ++f) {
            siggen_next_frame(&g_siggen, &in_left_blk[f], &g_in_right_blk[f]);
        }
    } else {
        audio_dma_rx_read_block(&g_audio_dma, in_left_blk, g_in_right_blk, frames);
    }

    const uint8_t vstep = (block_cfg.volume_step <= DSPMAX_VOL_STEPS_MAX)
                              ? block_cfg.volume_step
                              : DSPMAX_VOL_STEPS_MAX;
    int32_t tgain_q31 = 0;
    if (!g_muted) {
        /* When driving DAC chip hardware volume over I2C1/SPI1, keep DSP at unity
         * (with -4 dB ISO headroom during oversampling). */
        const int32_t base_q31 = use_chip_hw_volume(&block_cfg) ? INT32_MAX : g_vol_gain_q31_lut[vstep];
        tgain_q31 = is_iso_headroom_active(&block_cfg)
                        ? (int32_t)(((int64_t)base_q31 * (int64_t)g_iso_headroom_q31) >> 31)
                        : base_q31;
    }
    const int32_t galpha_q31 = g_gain_alpha_q31;

    if (atomic_load_explicit(&g_core1_ready, memory_order_acquire)) {
        g_block_job.cfg             = block_cfg;
        g_block_job.input_frames    = frames;
        g_block_job.target_gain_q31 = tgain_q31;
        g_block_job.gain_alpha_q31  = galpha_q31;

        rt02_publish(&g_right_job, true);
        __dsb();
        __sev();

#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_0 = perf_diag_now_c0();
#endif
        for (uint32_t f = 0u; f < frames; ++f) {
            dspmax_process_sample(&g_ch_left,
                                  in_left_blk[f],
                                  &block_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_left_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_CORE0_DSP,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_c0_0, t_c0_1));
        const uint32_t t_w0 = perf_diag_now_c0();
#endif
        if (!rt02_wait(&g_right_job, start_us, g_wait_budget_us, block_now_us)) {
            ++g_core1_timeouts;
            memset(block, 0, block_words * sizeof(uint32_t));
            return;
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_w1 = perf_diag_now_c0();
        perf_diag_record_c1(g_right_cycles);
        perf_diag_record_c0(PERF_M_CORE1_WAIT,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_w0, t_w1));
#endif
        __dmb();
    } else {
        for (uint32_t f = 0u; f < frames; ++f) {
            dspmax_process_sample(&g_ch_left,
                                  in_left_blk[f],
                                  &block_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_left_blk[f * osr]);
            dspmax_process_sample(&g_ch_right,
                                  g_in_right_blk[f],
                                  &block_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_right_blk[f * osr]);
        }
    }

#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t_pk0 = perf_diag_now_c0();
#endif
    dfuni_pack_osr_block(block_cfg.audio_fmt,
                         block_cfg.output_bits,
                         block_cfg.phase_invert && !uses_hw_phase_invert(&block_cfg),
                         osr_n,
                         g_out_left_blk,
                         g_out_right_blk,
                         block);
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t_pk1 = perf_diag_now_c0();
    perf_diag_record_c0(PERF_M_DAC_PACK,
                        perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_pk0, t_pk1));
#endif

    if (!use_siggen) {
        g_vcxo_frame_acc += frames;
        if (g_vcxo_frame_acc >= 16u) {
            g_vcxo_frame_acc -= 16u;
#if DSPMAX_ENABLE_PERF_DIAG
            const uint32_t t_vx0 = perf_diag_now_c0();
#endif
            soft_vcxo_update(&g_vcxo, audio_dma_rx_level_error(&g_audio_dma));
#if DSPMAX_ENABLE_PERF_DIAG
            const uint32_t t_vx1 = perf_diag_now_c0();
            perf_diag_record_c0(PERF_M_SOFT_VCXO,
                                perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_vx0, t_vx1));
#endif
        }
    }
}

static void __not_in_flash_func(audio_tx_block_fill_cb)(uint32_t *block, uint32_t block_words) {
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t cyc0 = perf_diag_now_c0();
#endif
    const uint32_t t0 = timer_hw->timerawl;
    audio_tx_block_fill_inner(block, block_words, t0);
    const uint32_t us_d = timer_hw->timerawl - t0;
    g_dsp_busy_us_acc += us_d;
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t cyc1 = perf_diag_now_c0();
    perf_diag_record_c0(PERF_M_BLOCK_FILL,
                        perf_diag_guard_cycles(g_perf_diag.timer_src[0], cyc0, cyc1, us_d));
#endif
}

/* Touch ONLY DFUni audio pins (GP6, GP13, GP14, GP15) — never GP7/10/11/22/26/27! */
static void apply_pio_pad_settings(bool limited) {
    const enum gpio_slew_rate      sr       = limited ? GPIO_SLEW_RATE_SLOW : GPIO_SLEW_RATE_FAST;
    const enum gpio_drive_strength drv_data = limited ? GPIO_DRIVE_STRENGTH_2MA : GPIO_DRIVE_STRENGTH_12MA;
    const enum gpio_drive_strength drv_clk  = limited ? GPIO_DRIVE_STRENGTH_4MA : GPIO_DRIVE_STRENGTH_12MA;

    gpio_set_slew_rate(DFUNI_DAC_DATA_PIN, sr);
    gpio_set_drive_strength(DFUNI_DAC_DATA_PIN, drv_data);
    gpio_set_slew_rate(DFUNI_DAC_LRCK_PIN, sr);
    gpio_set_drive_strength(DFUNI_DAC_LRCK_PIN, drv_data);
    gpio_set_slew_rate(DFUNI_DAC_BCK_PIN, sr);
    gpio_set_drive_strength(DFUNI_DAC_BCK_PIN, drv_clk);
    gpio_set_slew_rate(DSPMAX_MCLK_OUT_PIN, sr);
    gpio_set_drive_strength(DSPMAX_MCLK_OUT_PIN, drv_clk);
}

static void configure_mclk_output(uint32_t fs_hz) {
    pio_sm_set_enabled(g_rx_pio, g_sm_mclk, false);

    if (!g_cfg.mclk_out_enabled) {
        tcxo_ctrl_enable_hw_mclk(false);
        g_hw_mclk_active = false;
        gpio_init(DSPMAX_MCLK_OUT_PIN);
        gpio_put(DSPMAX_MCLK_OUT_PIN, false);
        gpio_set_dir(DSPMAX_MCLK_OUT_PIN, GPIO_OUT);
        return;
    }

    if (g_cfg.clk_source != DSPMAX_CLK_SRC_INTERNAL && tcxo_ctrl_enable_hw_mclk(true)) {
        g_hw_mclk_active = true;
        return;
    }

    tcxo_ctrl_enable_hw_mclk(false);
    g_hw_mclk_active = false;
    const uint32_t mclk_hz = tcxo_nominal_hz_for_family(tcxo_family_for_fs(fs_hz)) / 2u;
    mclk_out_program_init(g_rx_pio, g_sm_mclk, g_mclk_prog_off,
                          DSPMAX_MCLK_OUT_PIN, mclk_hz);
}

static void load_and_init_dac_pio(const dfuni_runtime_config_t *cfg) {
    pio_sm_set_enabled(g_rx_pio,  g_sm_mclk, false);
    pio_sm_set_enabled(g_dac_pio, g_sm_dac,  false);
    pio_sm_clear_fifos(g_dac_pio, g_sm_dac);

    if (g_dac_prog != NULL) {
        pio_remove_program(g_dac_pio, g_dac_prog, g_dac_prog_off);
        g_dac_prog = NULL;
    }

    const uint32_t fs_hz      = cfg->sample_rate_hz;
    const uint8_t  osr_factor = cfg->osr_factor;
    const uint32_t osr_fs_hz  = fs_hz * (uint32_t)osr_factor;
    const uint32_t dac_cyc    = dfuni_audio_cycles_per_sample(cfg->audio_fmt);

    g_block_input_frames = input_frames_for_osr(osr_factor);
    g_block_osr_samples  = g_block_input_frames * (uint32_t)osr_factor;
    memset(g_silence, 0, sizeof(g_silence));
    g_wait_budget_us = rt02_budget_us(g_block_input_frames, fs_hz);
    rebuild_gain_alpha(osr_fs_hz, cfg->vol_ramp_ms);

    configure_mclk_output(fs_hz);

    if (cfg->audio_fmt == DFUNI_AUDIO_LJ || cfg->audio_fmt == DFUNI_AUDIO_RJ) {
        g_dac_prog     = &dac_out_std_lj_se_program;
        g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
        dac_out_std_lj_se_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                       DFUNI_DAC_DATA_PIN,
                                       DFUNI_DAC_BCK_PIN,
                                       32u, osr_fs_hz);
    } else {
        g_dac_prog     = &dac_out_std_i2s_se_program;
        g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
        dac_out_std_i2s_se_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                        DFUNI_DAC_DATA_PIN,
                                        DFUNI_DAC_BCK_PIN,
                                        32u, osr_fs_hz);
    }

    const uint32_t sys_hz     = clock_get_hz(clk_sys);
    const float    clk_sys_hz = (float)sys_hz;
    const uint32_t mclk_hz    = tcxo_nominal_hz_for_family(tcxo_family_for_fs(fs_hz)) / 2u;
    float base_mclk_div;
    float base_dac_div;

    if (sys_hz == 381000000u &&
        tcxo_family_for_fs(fs_hz) == DSPMAX_CLK_FAMILY_44K &&
        osr_fs_hz > 0u) {
        const float osr_scale = 352800.0f / (float)osr_fs_hz;
        base_mclk_div = 16.875f;
        base_dac_div  = (1080.0f / (float)dac_cyc) * osr_scale;
    } else {
        base_mclk_div = clk_sys_hz / (2.0f * (float)mclk_hz);
        base_dac_div  = clk_sys_hz / ((float)dac_cyc * (float)osr_fs_hz);
    }

    const bool mclk_pio_on = cfg->mclk_out_enabled && !g_hw_mclk_active;
    soft_vcxo_init(&g_vcxo, g_rx_pio, g_sm_mclk, mclk_pio_on,
                   g_dac_pio, g_sm_dac, base_mclk_div, base_dac_div);
    soft_vcxo_set_bandwidth(&g_vcxo, (uint8_t)cfg->vcxo_bw);
    soft_vcxo_set_dac_dual_sm(&g_vcxo, 0u, false);
    soft_vcxo_set_sync_lock(&g_vcxo, (cfg->clk_mode == DSPMAX_CLK_SYNC_SLAVE));
    apply_pio_pad_settings(cfg->slew_limit);
}

static void enable_all_pios_in_sync(void) {
    while (pio_sm_is_tx_fifo_empty(g_dac_pio, g_sm_dac)) {
        tight_loop_contents();
    }
    const uint32_t mask_pio0 = (g_cfg.mclk_out_enabled && !g_hw_mclk_active) ? (1u << g_sm_mclk) : 0u;
    const uint32_t mask_pio1 = (1u << g_sm_dac);
    pio_enable_sm_multi_mask_in_sync(g_dac_pio, mask_pio0, mask_pio1, 0u);
}

static void apply_dac_and_dma_reconfig_stopped(bool switch_tcxo, bool reapply_chip) {
    if (switch_tcxo) {
        const dspmax_clk_family_t fam = tcxo_family_for_fs(g_cfg.sample_rate_hz);
        tcxo_ctrl_enable_hw_mclk(false);
        if (g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
            tcxo_ctrl_disable_all();
        } else {
            (void)tcxo_ctrl_select_family(fam);
        }
        g_active_clk_family = fam;
    }

    const uint32_t save = save_and_disable_interrupts();
    g_rx_locked      = false;
    g_vcxo_frame_acc = 0u;
    dspmax_channel_reset_shaper(&g_ch_left);
    g_reset_right = true;
    load_and_init_dac_pio(&g_cfg);
    audio_dma_rx_reset_read_ptr(&g_audio_dma);
    const uint32_t words = dfuni_audio_tx_block_words(g_block_osr_samples);
    restore_interrupts(save);

    audio_dma_reconfigure_tx(&g_audio_dma, g_dac_pio, g_sm_dac, 0u, words, false);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.audio_fmt,
                        (uint8_t)g_cfg.filter_mode,
                        g_block_input_frames);
    enable_all_pios_in_sync();

    if (reapply_chip) {
        apply_driver_and_log(true);
    }
}

static void reconfig_with_mute(void (*mutate)(void *ctx), void *ctx, bool switch_tcxo, bool reapply_chip) {
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    if (mutate != NULL) {
        mutate(ctx);
    }
    apply_dac_and_dma_reconfig_stopped(switch_tcxo, reapply_chip);
    g_muted = prev_mute;
}

void audio_engine_init(const dfuni_runtime_config_t *initial_cfg) {
    const dfuni_runtime_config_t fallback = DFUNI_RUNTIME_CONFIG_DEFAULT;
    g_cfg = (initial_cfg != NULL) ? *initial_cfg : fallback;
    filter_restore(&g_cfg);
    g_muted             = g_cfg.muted;
    g_rx_locked         = false;
    g_underruns         = 0u;
    g_overruns          = 0u;
    g_dsp_busy_us_acc   = 0u;
    g_cpu_load_pct      = 0u;
    g_load_win_start_us = timer_hw->timerawl;

    if (!is_valid_sample_rate(g_cfg.sample_rate_hz)) {
        g_cfg.sample_rate_hz = DSPMAX_DEFAULT_FS_HZ;
    }
    if (!is_valid_output_bits(g_cfg.output_bits)) {
        g_cfg.output_bits = 24u;
    }
    (void)dfuni_enforce_spec(&g_cfg);
    g_user_dither_pref = g_cfg.dither_enabled;

    dspmax_filter_design_init();
    siggen_lut_init();
    siggen_init(&g_siggen, g_cfg.sample_rate_hz);

    if ((uint8_t)g_cfg.vol_curve > (uint8_t)DSPMAX_VOL_CURVE_LIN) {
        g_cfg.vol_curve = DSPMAX_VOL_CURVE_PERC;
    }
    if ((uint8_t)g_cfg.vol_pot_filter > (uint8_t)DSPMAX_POT_FLT_STEEP) {
        g_cfg.vol_pot_filter = DSPMAX_POT_FLT_STEEP;
    }
    if (g_cfg.vol_ramp_ms != 12u && g_cfg.vol_ramp_ms != 25u && g_cfg.vol_ramp_ms != 50u) {
        g_cfg.vol_ramp_ms = DSPMAX_VOL_RAMP_DEFAULT_MS;
    }
    rebuild_volume_lut(g_cfg.vol_curve);
    g_iso_headroom_q31 = (int32_t)(pow(10.0, (double)DSPMAX_ISO_HEADROOM_DB / 20.0) * 2147483647.0);

    if (g_cfg.volume_step > DSPMAX_VOL_STEPS_MAX) {
        g_cfg.volume_step = DSPMAX_VOL_STEPS_MAX;
    }
    if (g_cfg.fifo_target_frames != 64u && g_cfg.fifo_target_frames != 128u &&
        g_cfg.fifo_target_frames != 256u && g_cfg.fifo_target_frames != 1024u &&
        g_cfg.fifo_target_frames != 2048u) {
        g_cfg.fifo_target_frames = DSPMAX_FIFO_DEFAULT_FRAMES;
    }

    dspmax_channel_init(&g_ch_left,  0x12345678u);
    dspmax_channel_init(&g_ch_right, 0x87654321u);

    perf_diag_init();
    perf_diag_init_core(0u);

    g_core1_ready = false;
    multicore_launch_core1(core1_right_channel_worker);
    {
        absolute_time_t c1_deadline = make_timeout_time_ms(200);
        while (!g_core1_ready && !time_reached(c1_deadline)) {
            tight_loop_contents();
        }
    }

    tcxo_ctrl_init();
    g_active_clk_family = tcxo_family_for_fs(g_cfg.sample_rate_hz);
    if (g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        tcxo_ctrl_disable_all();
    } else {
        (void)tcxo_ctrl_select_family(g_active_clk_family);
    }

    const uint off_i2s_in = pio_add_program(g_rx_pio, &i2s_slave_in_program);
    g_mclk_prog_off       = pio_add_program(g_rx_pio, &mclk_out_program);
    i2s_slave_in_program_init(g_rx_pio, g_sm_i2s_in, off_i2s_in,
                              DSPMAX_I2S_IN_DATA_PIN,
                              DSPMAX_I2S_IN_BCK_PIN,
                              DSPMAX_I2S_IN_LRCLK_PIN);

    const uint off_lrclk = pio_add_program(g_meas_pio, &lrclk_measure_program);
    lrclk_measure_program_init(g_meas_pio, g_sm_lrclk_meas, off_lrclk, DSPMAX_I2S_IN_LRCLK_PIN);
    pio_sm_set_enabled(g_meas_pio, g_sm_lrclk_meas, true);
    g_next_ctrl_poll = make_timeout_time_ms(20);

    load_and_init_dac_pio(&g_cfg);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.audio_fmt,
                        (uint8_t)g_cfg.filter_mode,
                        g_block_input_frames);

    audio_dma_init(&g_audio_dma,
                   g_rx_pio, g_sm_i2s_in,
                   g_dac_pio, g_sm_dac, 0u,
                   dfuni_audio_tx_block_words(g_block_osr_samples),
                   false);
    audio_dma_set_rx_target_frames(&g_audio_dma, g_cfg.fifo_target_frames);

    pio_sm_set_enabled(g_rx_pio, g_sm_i2s_in, true);
    audio_dma_start_tx(&g_audio_dma, audio_tx_block_fill_cb);
    enable_all_pios_in_sync();

    /* Apply active Delta-Sigma DAC register map after clocks are running */
    apply_driver_and_log(true);
}

void audio_engine_get_config(dfuni_runtime_config_t *out_cfg) {
    const uint32_t save = save_and_disable_interrupts();
    *out_cfg = g_cfg;
    restore_interrupts(save);
}

void audio_engine_get_driver_status(dfuni_driver_status_t *out_drv) {
    if (out_drv != NULL) {
        *out_drv = g_drv_status;
    }
}

void audio_engine_set_input(dfuni_source_t src) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.source     = src;
    g_rx_locked      = false;
    g_vcxo_frame_acc = 0u;
    if (src == DFUNI_SRC_SIGGEN) {
        if (g_siggen.cfg.wave == SIGGEN_WAVE_OFF) {
            siggen_set_wave(&g_siggen, SIGGEN_WAVE_SINE);
        }
        soft_vcxo_reset(&g_vcxo);
    } else {
        audio_dma_rx_reset_read_ptr(&g_audio_dma);
        soft_vcxo_reset(&g_vcxo);
    }
    restore_interrupts(save);
}

void audio_engine_set_filter(dspmax_filter_mode_t mode) {
    if (!filter_profile(mode)) {
        return;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.filter_mode = mode;
    restore_interrupts(save);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.audio_fmt,
                        (uint8_t)mode,
                        g_block_input_frames);
}

static void mutate_osr(void *ctx) {
    g_cfg.osr_factor = *(const uint8_t *)ctx;
    (void)dfuni_enforce_spec(&g_cfg);
}

bool audio_engine_set_osr(uint8_t osr_factor) {
    if (!audio_engine_is_osr_valid_active(osr_factor)) {
        return false;
    }
    reconfig_with_mute(mutate_osr, &osr_factor, false, true);
    return true;
}

static void mutate_bits(void *ctx) {
    g_cfg.output_bits = *(const uint8_t *)ctx;
}

bool audio_engine_set_output_bits(uint8_t bits) {
    if (!is_valid_output_bits(bits)) {
        return false;
    }
    reconfig_with_mute(mutate_bits, &bits, false, true);
    return true;
}

void audio_engine_set_dither(bool enabled) {
    const uint32_t save = save_and_disable_interrupts();
    g_user_dither_pref   = enabled;
    g_cfg.dither_enabled = (g_cfg.shaper_order >= DSPMAX_SHAPER_2ND) ? true : g_user_dither_pref;
    restore_interrupts(save);
}

void audio_engine_set_shaper_order(uint8_t order) {
    if (order <= DSPMAX_SHAPER_2ND) {
        const uint32_t save = save_and_disable_interrupts();
        g_cfg.shaper_order   = order;
        g_cfg.dither_enabled = (order >= DSPMAX_SHAPER_2ND) ? true : g_user_dither_pref;
        dspmax_channel_reset_shaper(&g_ch_left);
        g_reset_right = true;
        restore_interrupts(save);
    }
}

void audio_engine_set_slew_limit(bool limited) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.slew_limit = limited;
    apply_pio_pad_settings(limited);
    restore_interrupts(save);
}

static void mutate_fs(void *ctx) {
    const uint32_t fs_hz = *(const uint32_t *)ctx;
    g_cfg.sample_rate_hz = fs_hz;
    siggen_set_sample_rate(&g_siggen, fs_hz);
    if (g_cfg.osr_factor != DSPMAX_OSR_1X) {
        g_cfg.osr_factor = max_osr_for_cfg(&g_cfg);
    }
    (void)dfuni_enforce_spec(&g_cfg);
}

void audio_engine_set_sample_rate(uint32_t fs_hz) {
    if (!is_valid_sample_rate(fs_hz)) {
        return;
    }
    const dspmax_clk_family_t target_fam  = tcxo_family_for_fs(fs_hz);
    const bool                switch_tcxo = (target_fam != g_active_clk_family);
    event_log_push(EVT_INFO, EVT_FS_CHANGED, (uint16_t)(fs_hz / 100u));
    reconfig_with_mute(mutate_fs, &fs_hz, switch_tcxo, true);
}

static void mutate_clk_source(void *ctx) {
    g_cfg.clk_source = *(const dspmax_clk_source_t *)ctx;
}

void audio_engine_set_clk_source(dspmax_clk_source_t src) {
    if (src > DSPMAX_CLK_SRC_EXT_TCXO) {
        return;
    }
    reconfig_with_mute(mutate_clk_source, &src, true, false);
}

void audio_engine_set_clk_mode(dspmax_clk_mode_t mode) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.clk_mode = mode;
    soft_vcxo_set_sync_lock(&g_vcxo, (mode == DSPMAX_CLK_SYNC_SLAVE));
    restore_interrupts(save);
}

void audio_engine_set_vcxo_bw(dspmax_vcxo_bw_t bw) {
    if (bw > DSPMAX_VCXO_BW_FAST) {
        return;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vcxo_bw = bw;
    soft_vcxo_set_bandwidth(&g_vcxo, (uint8_t)bw);
    restore_interrupts(save);
}

static void mutate_mclk(void *ctx) {
    g_cfg.mclk_out_enabled = *(const bool *)ctx;
}

void audio_engine_set_mclk_out(bool enabled) {
    reconfig_with_mute(mutate_mclk, &enabled, false, false);
}

bool audio_engine_set_fifo_target(uint16_t target_frames) {
    if (target_frames != 64u && target_frames != 128u &&
        target_frames != 256u && target_frames != 1024u &&
        target_frames != 2048u) {
        return false;
    }
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    const uint32_t save = save_and_disable_interrupts();
    g_cfg.fifo_target_frames = target_frames;
    audio_dma_set_rx_target_frames(&g_audio_dma, target_frames);
    g_rx_locked      = false;
    g_vcxo_frame_acc = 0u;
    audio_dma_rx_reset_read_ptr(&g_audio_dma);
    soft_vcxo_reset(&g_vcxo);
    restore_interrupts(save);

    g_muted = prev_mute;
    return true;
}

bool audio_engine_rescan_tcxo(void) {
    if (g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        return false;
    }
    reconfig_with_mute(NULL, NULL, true, false);
    tcxo_status_t ts;
    tcxo_ctrl_get_status(&ts);
    if (ts.ext_tcxo_detected) {
        event_log_push(EVT_INFO, EVT_POST_TCXO_OK, (uint16_t)(ts.measured_gpin0_khz / 10u));
    } else {
        event_log_push(EVT_WARN, EVT_POST_TCXO_FALLBACK, (uint16_t)(ts.measured_gpin0_khz / 10u));
    }
    return ts.ext_tcxo_detected;
}

void audio_engine_set_auto_fs(bool enabled) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.auto_fs       = enabled;
    g_pending_fs_hz     = 0u;
    g_pending_fs_streak = 0u;
    restore_interrupts(save);
}

void audio_engine_set_mute(bool muted) {
    g_muted     = muted;
    g_cfg.muted = muted;
    if (muted) {
        relay_drop();
    }
    if (g_cfg.ctrl_bus != DFUNI_CTRL_HW) {
        const dfuni_runtime_config_t eff = effective_drv_cfg();
        (void)dfuni_drv_set_mute(dfuni_ctrl_bus_ops(), &eff, muted, &g_drv_status);
    }
}

/* ============================================================================
 * DFUni Target / Delta-Sigma Register API
 * ============================================================================ */
static void mutate_target_id(void *ctx) {
    const uint16_t id = *(const uint16_t *)ctx;
    dfuni_apply_target_defaults(&g_cfg, id);
    siggen_set_sample_rate(&g_siggen, g_cfg.sample_rate_hz);
}

uint32_t audio_engine_set_target_dac(uint16_t target_id) {
    const dspmax_clk_family_t old_fam = g_active_clk_family;
    reconfig_with_mute(mutate_target_id, &target_id,
                       tcxo_family_for_fs(g_cfg.sample_rate_hz) != old_fam, true);
    return 0u;
}

bool audio_engine_set_ctrl_bus(dfuni_ctrl_bus_t bus) {
    if (!dfuni_ctrl_allowed(dfuni_dac_find(g_cfg.target_dac_id), bus)) {
        return false;
    }
    g_cfg.ctrl_bus = bus;
    apply_driver_and_log(true);
    return g_drv_status.bus_ok;
}

static void mutate_audio_fmt(void *ctx) {
    g_cfg.audio_fmt = *(const dfuni_audio_fmt_t *)ctx;
    (void)dfuni_enforce_spec(&g_cfg);
}

bool audio_engine_set_audio_fmt(dfuni_audio_fmt_t fmt) {
    if (!dfuni_audio_allowed(dfuni_dac_find(g_cfg.target_dac_id), fmt)) {
        return false;
    }
    reconfig_with_mute(mutate_audio_fmt, &fmt, false, true);
    return true;
}

bool audio_engine_set_chip_mode(dfuni_chip_mode_t mode) {
    if (!dfuni_mode_allowed(dfuni_dac_find(g_cfg.target_dac_id), mode)) {
        return false;
    }
    g_cfg.chip_mode = mode;
    apply_driver_and_log(true);
    return g_drv_status.bus_ok;
}

bool audio_engine_set_internal_filter(uint8_t filter_idx) {
    const dfuni_dac_desc_t *d = dfuni_dac_find(g_cfg.target_dac_id);
    if (d->int_filter_cnt > 0u && filter_idx >= d->int_filter_cnt) {
        return false;
    }
    g_cfg.internal_filter_idx = filter_idx;
    const dfuni_runtime_config_t eff = effective_drv_cfg();
    return dfuni_drv_set_filter(dfuni_ctrl_bus_ops(), &eff, filter_idx, &g_drv_status);
}

void audio_engine_set_dpll_bw(uint8_t bw) {
    g_cfg.dpll_bandwidth = (bw > 15u) ? 15u : bw;
    apply_driver_and_log(true);
}

void audio_engine_set_sound_color(uint8_t sc) {
    g_cfg.sound_color = (sc > 3u) ? 3u : sc;
    apply_driver_and_log(true);
}

void audio_engine_set_thd_comp(int16_t c2, int16_t c3) {
    g_cfg.thd_comp_c2 = c2;
    g_cfg.thd_comp_c3 = c3;
    apply_driver_and_log(true);
}

void audio_engine_set_phase_invert(bool invert) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.phase_invert = invert;
    restore_interrupts(save);
    if (uses_hw_phase_invert(&g_cfg)) {
        apply_driver_and_log(true);
    }
}

void audio_engine_set_deemphasis(bool enable) {
    g_cfg.deemphasis_en = enable;
    apply_driver_and_log(true);
}

void audio_engine_set_hw_vol_sync(bool sync) {
    if (!dfuni_hw_vol_allowed(dfuni_dac_find(g_cfg.target_dac_id))) {
        sync = false;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.hw_vol_sync = sync;
    restore_interrupts(save);
    if (use_chip_hw_volume(&g_cfg)) {
        const dfuni_runtime_config_t eff = effective_drv_cfg();
        (void)dfuni_drv_set_volume(dfuni_ctrl_bus_ops(), &eff, g_cfg.volume_step, &g_drv_status);
    }
}

void audio_engine_set_dac_power_down(bool pdn) {
    g_cfg.dac_power_down = pdn;
    apply_driver_and_log(true);
}

void audio_engine_set_i2c_addr(uint8_t addr_7bit) {
    if (addr_7bit < 0x08u || addr_7bit > 0x77u) {
        return;
    }
    g_cfg.i2c_addr_7bit = addr_7bit;
    apply_driver_and_log(true);
}

void audio_engine_set_ti_os_rate(uint8_t os_rate) {
    g_cfg.ti_os_rate = (os_rate > 2u) ? 0u : os_rate;
    apply_driver_and_log(true);
}

void audio_engine_set_ti_ats_rate(uint8_t ats_rate) {
    g_cfg.ti_ats_rate = (ats_rate > 3u) ? 0u : ats_rate;
    apply_driver_and_log(true);
}

void audio_engine_set_ti_inzd_mute(bool en) {
    g_cfg.ti_inzd_mute = en;
    apply_driver_and_log(true);
}

void audio_engine_set_ti_dfms_stereo(bool en) {
    g_cfg.ti_dfms_stereo = en;
    apply_driver_and_log(true);
}

void audio_engine_set_ti_pcmz_en(bool en) {
    g_cfg.ti_pcmz_en = en;
    apply_driver_and_log(true);
}

void audio_engine_set_ti_dz_mode(uint8_t dz_mode) {
    g_cfg.ti_dz_mode = (dz_mode > 2u) ? 0u : dz_mode;
    apply_driver_and_log(true);
}

void audio_engine_set_ad1955_mclk_mode(uint8_t mode) {
    g_cfg.ad1955_mclk_mode = (mode > 2u) ? 0u : mode;
    apply_driver_and_log(true);
}

void audio_engine_set_ad1955_zflag_low(bool active_low) {
    g_cfg.ad1955_zflag_low = active_low;
    apply_driver_and_log(true);
}

void audio_engine_set_ad1955_sacd_cfg(uint8_t sacd_cfg) {
    g_cfg.ad1955_sacd_cfg = (uint8_t)(sacd_cfg & 0x7Fu);
    apply_driver_and_log(true);
}

bool audio_engine_soft_reset_dac(void) {
    const bool ok = dfuni_drv_soft_reset(dfuni_ctrl_bus_ops(), &g_cfg, &g_drv_status);
    if (ok && g_drv_status.fallback_used) {
        event_log_push(EVT_INFO, EVT_POST_DAC_OK, 0xFB01u);
    } else if (!ok && g_cfg.ctrl_bus != DFUNI_CTRL_HW) {
        event_log_push(EVT_WARN, EVT_POST_DAC_ERR, (uint16_t)g_drv_status.writes_fail);
    }
    return ok;
}

bool audio_engine_probe_dac(void) {
    return dfuni_drv_probe(dfuni_ctrl_bus_ops(), &g_cfg, &g_drv_status);
}

bool audio_engine_reapply_dac(void) {
    apply_driver_and_log(true);
    return g_drv_status.bus_ok;
}

/* ============================================================================
 * Auto-Fs, Supervisor & Flash Guard
 * ============================================================================ */
static uint32_t snap_measured_fs(uint32_t raw_hz) {
    static const uint32_t k_rates[6] = {
        44100u, 48000u, 88200u, 96000u, 176400u, 192000u
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        const uint32_t r   = k_rates[i];
        const uint32_t tol = r / 40u;
        if (raw_hz >= (r - tol) && raw_hz <= (r + tol)) {
            return r;
        }
    }
    return 0u;
}

bool audio_engine_poll_control(void) {
    if (!time_reached(g_next_ctrl_poll)) {
        return false;
    }
    g_next_ctrl_poll = make_timeout_time_ms(20);

    uint64_t ticks_sum = 0ULL;
    uint32_t count     = 0u;
    while (!pio_sm_is_rx_fifo_empty(g_meas_pio, g_sm_lrclk_meas) && count < 16u) {
        const uint32_t raw   = pio_sm_get(g_meas_pio, g_sm_lrclk_meas);
        const uint32_t ticks = ~raw;
        if (ticks >= 400u && ticks <= 12000u) {
            ticks_sum += ticks;
            count++;
        }
    }

    if (count == 0u) {
        if (g_no_lrclk_polls < 5u) {
            g_no_lrclk_polls++;
        } else {
            g_detected_fs_hz    = 0u;
            g_pending_fs_hz     = 0u;
            g_pending_fs_streak = 0u;
        }
        return false;
    }
    g_no_lrclk_polls = 0u;

    const uint64_t avg_cycles = (2ULL * (ticks_sum / count)) + 3ULL;
    const uint32_t raw_fs     = (uint32_t)((uint64_t)clock_get_hz(clk_sys) / avg_cycles);
    const uint32_t snapped    = snap_measured_fs(raw_fs);
    g_detected_fs_hz          = snapped;

    if (snapped == 0u || !g_cfg.auto_fs || g_cfg.source != DFUNI_SRC_I2S_SLAVE) {
        g_pending_fs_streak = 0u;
        return false;
    }

    if (snapped == g_cfg.sample_rate_hz) {
        g_pending_fs_hz     = snapped;
        g_pending_fs_streak = 0u;
        return false;
    }

    if (snapped == g_pending_fs_hz) {
        if (++g_pending_fs_streak >= 4u) {
            g_pending_fs_streak = 0u;
            audio_engine_set_sample_rate(snapped);
            return true;
        }
    } else {
        g_pending_fs_hz     = snapped;
        g_pending_fs_streak = 1u;
    }
    return false;
}

bool audio_engine_flash_guard(bool begin) {
    if (begin) {
        g_flash_busy = true;
        relay_drop();
        g_muted = true;
        sleep_ms(100);
        audio_dma_stop_tx(&g_audio_dma);
        pio_sm_set_enabled(g_dac_pio, g_sm_dac, false);
        if (!g_hw_mclk_active) {
            pio_sm_set_enabled(g_rx_pio, g_sm_mclk, false);
        }
        return g_core1_ready && !rt02_pending(&g_right_job);
    } else {
        apply_dac_and_dma_reconfig_stopped(false, false);
        g_flash_busy = false;
        return true;
    }
}

void audio_engine_poll_supervisor(void) {
    const uint32_t now_us     = timer_hw->timerawl;
    const uint32_t elapsed_us = now_us - g_load_win_start_us;
    if (elapsed_us >= 250000u) {
        const uint32_t irq  = save_and_disable_interrupts();
        const uint32_t busy = g_dsp_busy_us_acc;
        g_dsp_busy_us_acc   = 0u;
        restore_interrupts(irq);
        g_load_win_start_us = now_us;
        uint32_t pct = (uint32_t)(((uint64_t)busy * 100ULL) / (uint64_t)elapsed_us);
        if (pct > 100u) {
            pct = 100u;
        }
        g_cpu_load_pct = (uint8_t)pct;
        perf_diag_roll_window();
    }

    const bool siggen_on = (g_cfg.source == DFUNI_SRC_SIGGEN) &&
                           (g_siggen.cfg.wave != SIGGEN_WAVE_OFF);
    const bool is_i2s    = (g_cfg.source == DFUNI_SRC_I2S_SLAVE);
    const bool locked    = g_rx_locked;

    const uint32_t ur  = g_underruns;
    const uint32_t orr = g_overruns;
    if (ur != g_sup_underruns) {
        const uint32_t d = ur - g_sup_underruns;
        if (is_i2s && g_sup_fs_seen != 0u) {
            event_log_push(EVT_WARN, EVT_FIFO_UNDERRUN, (uint16_t)((d > 0xFFFFu) ? 0xFFFFu : d));
        }
        g_sup_underruns = ur;
    }
    if (orr != g_sup_overruns) {
        const uint32_t d = orr - g_sup_overruns;
        event_log_push(EVT_WARN, EVT_FIFO_OVERRUN, (uint16_t)((d > 0xFFFFu) ? 0xFFFFu : d));
        g_sup_overruns = orr;
    }

    if (is_i2s && locked && !g_sup_locked) {
        event_log_push(EVT_INFO, EVT_I2S_LOCKED, (uint16_t)audio_dma_rx_level_frames(&g_audio_dma));
    }
    g_sup_locked = locked;

    const uint32_t det_fs = g_detected_fs_hz;
    if (is_i2s && g_sup_fs_seen != 0u && det_fs == 0u) {
        event_log_push(EVT_WARN, EVT_I2S_LOST, 0u);
    }
    g_sup_fs_seen = is_i2s ? det_fs : 0u;

    const bool sig_ok = !g_flash_busy && !g_muted && (siggen_on || (is_i2s && locked));
    if (!sig_ok) {
        if (g_relay_on && !g_muted && !g_flash_busy) {
            g_auto_muted = true;
            event_log_push(EVT_WARN, EVT_MUTE_AUTO, 1u);
        }
        if (g_relay_on) {
            relay_drop();
        }
        g_sig_ok_prev = false;
        return;
    }
    if (!g_sig_ok_prev) {
        g_sig_ok_prev  = true;
        g_sig_ok_since = make_timeout_time_ms(RELAY_RELEASE_DELAY_MS);
    }
    if (!g_relay_on && time_reached(g_sig_ok_since)) {
        gpio_put(DSPMAX_MUTE_RELAY_PIN, true);
        g_relay_on = true;
        if (g_auto_muted) {
            g_auto_muted = false;
            event_log_push(EVT_INFO, EVT_MUTE_AUTO, 0u);
        }
    }
}

/* ============================================================================
 * Volume & Signal Generator API
 * ============================================================================ */
void audio_engine_set_volume_step(uint8_t step) {
    if (step > DSPMAX_VOL_STEPS_MAX) {
        step = DSPMAX_VOL_STEPS_MAX;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.volume_step = step;
    if (step > 0u) {
        g_muted     = false;
        g_cfg.muted = false;
    }
    restore_interrupts(save);
    if (use_chip_hw_volume(&g_cfg)) {
        const dfuni_runtime_config_t eff = effective_drv_cfg();
        (void)dfuni_drv_set_volume(dfuni_ctrl_bus_ops(), &eff, step, &g_drv_status);
    }
}

void audio_engine_adjust_volume(int8_t delta) {
    int32_t next = (int32_t)g_cfg.volume_step + (int32_t)delta;
    if (next < 0) next = 0;
    if (next > (int32_t)DSPMAX_VOL_STEPS_MAX) next = (int32_t)DSPMAX_VOL_STEPS_MAX;
    audio_engine_set_volume_step((uint8_t)next);
}

void audio_engine_set_volume_db(float db) {
    if (db <= DSPMAX_VOL_MIN_DB) {
        audio_engine_set_volume_step(0u);
        return;
    }
    const float iso_db   = audio_engine_is_iso_headroom_active() ? DSPMAX_ISO_HEADROOM_DB : 0.0f;
    const float target_c = db - iso_db;
    if (target_c >= 0.0f) {
        audio_engine_set_volume_step(DSPMAX_VOL_STEPS_MAX);
        return;
    }
    uint8_t best_step = 1u;
    float   best_err  = 1e9f;
    for (uint32_t s = 1u; s <= DSPMAX_VOL_STEPS_MAX; ++s) {
        const float err = fabsf(g_vol_db_lut[s] - target_c);
        if (err < best_err) {
            best_err  = err;
            best_step = (uint8_t)s;
        }
    }
    audio_engine_set_volume_step(best_step);
}

uint8_t audio_engine_get_volume_step(void) {
    const uint32_t save = save_and_disable_interrupts();
    const uint8_t s = g_cfg.volume_step;
    restore_interrupts(save);
    return s;
}

float audio_engine_get_volume_db(void) {
    const uint32_t save = save_and_disable_interrupts();
    const uint8_t s = (g_cfg.volume_step <= DSPMAX_VOL_STEPS_MAX)
                          ? g_cfg.volume_step
                          : DSPMAX_VOL_STEPS_MAX;
    float db = g_vol_db_lut[s];
    if (s > 0u && is_iso_headroom_active(&g_cfg)) {
        db += DSPMAX_ISO_HEADROOM_DB;
    }
    restore_interrupts(save);
    return db;
}

bool audio_engine_is_iso_headroom_active(void) {
    const uint32_t save = save_and_disable_interrupts();
    const bool active = is_iso_headroom_active(&g_cfg);
    restore_interrupts(save);
    return active;
}

void audio_engine_set_vol_curve(dspmax_vol_curve_t curve) {
    if ((uint8_t)curve > (uint8_t)DSPMAX_VOL_CURVE_LIN) {
        curve = DSPMAX_VOL_CURVE_PERC;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_curve = curve;
    restore_interrupts(save);
    rebuild_volume_lut(curve);
}

bool audio_engine_set_vol_ramp_ms(uint8_t ramp_ms) {
    if (ramp_ms != 12u && ramp_ms != 25u && ramp_ms != 50u) {
        return false;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_ramp_ms        = ramp_ms;
    const uint32_t osr_fs_hz = g_cfg.sample_rate_hz * (uint32_t)g_cfg.osr_factor;
    restore_interrupts(save);
    rebuild_gain_alpha(osr_fs_hz, ramp_ms);
    return true;
}

void audio_engine_set_vol_pot_enabled(bool enabled) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_pot_enabled = enabled;
    restore_interrupts(save);
}

void audio_engine_set_vol_pot_filter(dspmax_pot_flt_t filter) {
    if ((uint8_t)filter > (uint8_t)DSPMAX_POT_FLT_STEEP) {
        filter = DSPMAX_POT_FLT_STEEP;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_pot_filter = filter;
    restore_interrupts(save);
}

void audio_engine_get_siggen_config(siggen_config_t *out_cfg) {
    const uint32_t save = save_and_disable_interrupts();
    *out_cfg = g_siggen.cfg;
    restore_interrupts(save);
}

void audio_engine_set_siggen_wave(siggen_wave_t wave) {
    const uint32_t save = save_and_disable_interrupts();
    siggen_set_wave(&g_siggen, wave);
    if (wave != SIGGEN_WAVE_OFF || g_cfg.source == DFUNI_SRC_SIGGEN) {
        g_rx_locked      = false;
        g_vcxo_frame_acc = 0u;
    }
    dspmax_channel_reset_shaper(&g_ch_left);
    g_reset_right = true;
    if (wave == SIGGEN_WAVE_OFF) {
        if (g_cfg.source == DFUNI_SRC_SIGGEN) {
            g_cfg.source = DFUNI_SRC_I2S_SLAVE;
            g_rx_locked  = false;
            audio_dma_rx_reset_read_ptr(&g_audio_dma);
            soft_vcxo_reset(&g_vcxo);
        }
    } else {
        g_cfg.source = DFUNI_SRC_SIGGEN;
        soft_vcxo_reset(&g_vcxo);
    }
    restore_interrupts(save);
}

void audio_engine_set_siggen_freq(float freq_hz) {
    const uint32_t save = save_and_disable_interrupts();
    siggen_set_freq(&g_siggen, freq_hz);
    restore_interrupts(save);
}

void audio_engine_set_siggen_level_db(float level_dbfs) {
    const uint32_t save = save_and_disable_interrupts();
    siggen_set_level_db(&g_siggen, level_dbfs);
    restore_interrupts(save);
}

void audio_engine_set_siggen_channel(siggen_channel_t ch) {
    const uint32_t save = save_and_disable_interrupts();
    siggen_set_channel(&g_siggen, ch);
    restore_interrupts(save);
}

void audio_engine_get_status(audio_engine_status_t *out_status) {
    tcxo_status_t tcxo;
    tcxo_ctrl_get_status(&tcxo);

    const uint32_t save = save_and_disable_interrupts();
    const uint32_t             rx_lvl = audio_dma_rx_level_frames(&g_audio_dma);
    const uint32_t             fs_hz  = g_cfg.sample_rate_hz;
    const uint8_t              osr    = g_cfg.osr_factor;
    const dspmax_filter_mode_t flt    = g_cfg.filter_mode;
    const dfuni_source_t       in     = g_cfg.source;
    const uint32_t             blk_in = g_block_input_frames;

    out_status->dma_rx_level      = rx_lvl;
    out_status->dma_rx_capacity   = AUDIO_DMA_RX_RING_FRAMES;
    out_status->dma_rx_underruns  = g_underruns;
    out_status->dma_rx_overruns   = g_overruns;
    out_status->late_refills      = g_audio_dma.late_refills;
    out_status->core1_timeouts    = g_core1_timeouts;
    out_status->vcxo_trim_ppm     = g_vcxo.trim_ppm;
    out_status->detected_fs_hz    = g_detected_fs_hz;
    out_status->clk_family        = tcxo.active_family;
    out_status->ext_tcxo_detected = tcxo.ext_tcxo_detected;
    out_status->hw_mclk_active    = g_hw_mclk_active;
    out_status->rx_locked         = g_rx_locked;
    out_status->muted             = g_muted;
    out_status->relay_on          = g_relay_on;
    out_status->measured_tcxo_khz = tcxo.measured_gpin0_khz;
    out_status->cpu_load_pct      = g_cpu_load_pct;
    restore_interrupts(save);

    const uint32_t rx_tgt       = audio_dma_get_rx_target_frames(&g_audio_dma);
    const float    fifo_samples = (in == DFUNI_SRC_SIGGEN)
                                      ? 0.0f
                                      : (float)(out_status->rx_locked ? rx_lvl : rx_tgt);
    const float    fir_samples  = dspmax_filter_group_delay_samples(flt, osr);
    const float    tx_samples   = (2.0f * (float)blk_in) + (8.0f / (float)((osr > 0u) ? osr : 1u));
    out_status->latency_ms      = (fs_hz > 0u)
                                      ? (1000.0f * (fifo_samples + fir_samples + tx_samples)) / (float)fs_hz
                                      : 0.0f;
}

uint8_t audio_engine_get_cpu_load_pct(void) {
    return g_cpu_load_pct;
}
