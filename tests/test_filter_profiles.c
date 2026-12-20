/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <string.h>
#include "uart_parser.c"

static void run_parse(const char *s, uart_cmd_t *cmd) {
    char buf[UART_LINE_BUF_SIZE];
    strncpy(buf, s, sizeof(buf) - 1u);
    buf[sizeof(buf) - 1u] = '\0';
    (void)parse_line(buf, cmd);
}

int main(void) {
    const unsigned ids[] = {0, 1, 2, 3, 4, 5, 6};
    const char *commands[] = {
        "filter sharp", "filter slow", "filter apodizing",
        "filter min_sharp", "filter min_slow", "filter low_disp", "filter super_slow"
    };
    assert(FILTER_PROFILE_COUNT == 7);
    uart_cmd_t cmd;
    for (unsigned i = 0; i < FILTER_PROFILE_COUNT; ++i) {
        run_parse(commands[i], &cmd);
        assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == ids[i]);
        assert(filter_profiles[i].id == ids[i]);
    }
    /* DSPMax/DFMax aliases */
    run_parse("filter apod", &cmd);
    assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == DSPMAX_FILTER_APODIZING);
    run_parse("filter sd_sharp", &cmd);
    assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == DSPMAX_FILTER_MIN_SHARP);
    run_parse("filter ld", &cmd);
    assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == DSPMAX_FILTER_LOW_DISP);
    run_parse("filter sslow", &cmd);
    assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == DSPMAX_FILTER_SUPER_SLOW);
    run_parse("filter nos", &cmd);
    assert(cmd.id == UART_CMD_UNKNOWN);
    run_parse("osr nos", &cmd);
    assert(cmd.id == UART_CMD_SET_OSR && cmd.arg.osr == 1);

    /* DFUni numeric internal filter index */
    run_parse("filter 2", &cmd);
    assert(cmd.id == UART_CMD_SET_INT_FILTER && cmd.arg.u8_val == 2);
    run_parse("intflt 4", &cmd);
    assert(cmd.id == UART_CMD_SET_INT_FILTER && cmd.arg.u8_val == 4);

    /* Source / Target / DSP CLI grammar */
    run_parse("source siggen", &cmd);
    assert(cmd.id == UART_CMD_SET_INPUT && cmd.arg.input_src == DFUNI_SRC_SIGGEN);
    run_parse("target cs4398", &cmd);
    assert(cmd.id == UART_CMD_TARGET_SET_CHIP && cmd.arg.target_id == dfuni_dac_find_by_cli("cs4398")->id);
    run_parse("ctrl spi", &cmd);
    assert(cmd.id == UART_CMD_SET_CTRL_BUS && cmd.arg.ctrl_bus == DFUNI_CTRL_SPI);
    run_parse("audio lj", &cmd);
    assert(cmd.id == UART_CMD_SET_AUDIO_FMT && cmd.arg.audio_fmt == DFUNI_AUDIO_LJ);
    run_parse("mode mono", &cmd);
    assert(cmd.id == UART_CMD_SET_CHIP_MODE && cmd.arg.chip_mode == DFUNI_MODE_DUAL_MONO);
    run_parse("phase inv", &cmd);
    assert(cmd.id == UART_CMD_SET_PHASE && cmd.arg.flag == true);
    run_parse("dpll 9", &cmd);
    assert(cmd.id == UART_CMD_SET_DPLL && cmd.arg.u8_val == 9u);
    run_parse("sc 2", &cmd);
    assert(cmd.id == UART_CMD_SET_SC && cmd.arg.u8_val == 2u);
    run_parse("vol hw off", &cmd);
    assert(cmd.id == UART_CMD_SET_HW_VOL_SYNC && cmd.arg.flag == false);
    run_parse("slew lim", &cmd);
    assert(cmd.id == UART_CMD_SET_SLEW && cmd.arg.flag == true);
    run_parse("gen imd", &cmd);
    assert(cmd.id == UART_CMD_GEN_WAVE && cmd.arg.gen_wave == SIGGEN_WAVE_IMD);

    /* PCM179x / AD1955 extended non-volume CLI commands (serial I2C/SPI targets only) */
    run_parse("target pcm1791", &cmd);
    assert(cmd.id == UART_CMD_TARGET_SET_CHIP && cmd.arg.target_id == dfuni_dac_find_by_cli("pcm1791")->id);
    run_parse("target ad1955", &cmd);
    assert(cmd.id == UART_CMD_TARGET_SET_CHIP && cmd.arg.target_id == dfuni_dac_find_by_cli("ad1955")->id);
    run_parse("target pcm5122", &cmd);
    assert(cmd.id == UART_CMD_TARGET_SET_CHIP && cmd.arg.target_id == dfuni_dac_find_by_cli("pcm5122")->id);
    run_parse("target pcm5242", &cmd);
    assert(cmd.id == UART_CMD_TARGET_SET_CHIP && cmd.arg.target_id == dfuni_dac_find_by_cli("pcm5242")->id);
    run_parse("target pcm5102a", &cmd);
    assert(cmd.id == UART_CMD_UNKNOWN);
    run_parse("target pcm1794", &cmd);
    assert(cmd.id == UART_CMD_UNKNOWN);
    run_parse("ctrl hw", &cmd);
    assert(cmd.id == UART_CMD_UNKNOWN);
    run_parse("osrate 128", &cmd);
    assert(cmd.id == UART_CMD_SET_TI_OS && cmd.arg.u8_val == 1u);
    run_parse("ats 4", &cmd);
    assert(cmd.id == UART_CMD_SET_TI_ATS && cmd.arg.u8_val == 2u);
    run_parse("inzd on", &cmd);
    assert(cmd.id == UART_CMD_SET_TI_INZD && cmd.arg.flag == true);
    run_parse("dfms on", &cmd);
    assert(cmd.id == UART_CMD_SET_TI_DFMS && cmd.arg.flag == true);
    run_parse("pcmz off", &cmd);
    assert(cmd.id == UART_CMD_SET_TI_PCMZ && cmd.arg.flag == false);
    run_parse("dz 96h", &cmd);
    assert(cmd.id == UART_CMD_SET_TI_DZ && cmd.arg.u8_val == 2u);
    run_parse("pwrdn on", &cmd);
    assert(cmd.id == UART_CMD_SET_DAC_PWRDN && cmd.arg.flag == true);
    run_parse("i2caddr 4d", &cmd);
    assert(cmd.id == UART_CMD_SET_I2C_ADDR && cmd.arg.u8_val == 0x4Du);
    run_parse("mclkmode 512", &cmd);
    assert(cmd.id == UART_CMD_SET_AD_MCLK && cmd.arg.u8_val == 1u);
    run_parse("zflag lo", &cmd);
    assert(cmd.id == UART_CMD_SET_AD_ZFLAG && cmd.arg.flag == true);
    run_parse("sacd rate 128", &cmd);
    assert(cmd.id == UART_CMD_SET_AD_SACD && cmd.arg.sacd.mask == 0x20u && cmd.arg.sacd.val == 0x20u);
    run_parse("sacd role mst", &cmd);
    assert(cmd.id == UART_CMD_SET_AD_SACD && cmd.arg.sacd.mask == 0x40u && cmd.arg.sacd.val == 0x40u);
    run_parse("softreset", &cmd);
    assert(cmd.id == UART_CMD_SOFT_RESET_DAC);

    /* Restore / migrate legacy NOS (id=7) -> osr=1, sharp */
    for (unsigned id = 0; id <= 8; ++id) {
        dfuni_runtime_config_t cfg = DFUNI_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode = (dspmax_filter_mode_t)id;
        cfg.osr_factor = 4;
        cfg.sample_rate_hz = 96000;
        filter_restore(&cfg);
        assert(cfg.filter_mode == (id <= 6 ? id : 0));
        assert(cfg.osr_factor == (id == 7 ? 1 : 4));
        assert(cfg.sample_rate_hz == 96000);
    }
    puts("PASS: 7 FIR profiles, DFUni Delta-Sigma + DSPMax UART CLI and legacy migration");
    return 0;
}
