/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_AUDIO_PACK_H
#define DFUNI_AUDIO_PACK_H

#include <stdint.h>
#include <stdbool.h>
#include "pico.h"
#include "dfuni_config.h"

/* ============================================================================
 * DFUni - 1-Wire Stereo Serial Audio Bitstream Packer (64-BCK / 32-bit slots)
 *
 * Drives ONLY GP6 (DATA), GP14 (BCK), GP15 (LRCK) via PIO1 SM0 (*_se programs).
 * Strictly isolated from GP7 (SPI1_CS_R), GP10/11 (I2C1), GP22 (CS_L), GP26/27.
 * ============================================================================ */

static inline uint32_t dfuni_audio_cycles_per_sample(dfuni_audio_fmt_t fmt) {
    (void)fmt;
    return 128u; /* 64-BCK (32-bit Left + 32-bit Right) x 2 PIO cyc/BCK */
}

static inline uint32_t dfuni_audio_tx_block_words(uint32_t osr_samples) {
    return osr_samples * 2u; /* 1 Left + 1 Right 32-bit FIFO word per OSR sample */
}

static inline int32_t __not_in_flash_func(dfuni_apply_phase)(int32_t s24, bool invert) {
    if (!invert) {
        return s24;
    }
    if (s24 == (-2147483647 - 1)) {
        return 2147483647;
    }
    return -s24;
}

static inline uint32_t __not_in_flash_func(dfuni_pack_slot32)(int32_t s24,
                                                              dfuni_audio_fmt_t fmt,
                                                              uint8_t output_bits,
                                                              bool phase_invert) {
    const int32_t x = dfuni_apply_phase(s24, phase_invert);
    if (output_bits < 16u) {
        output_bits = 16u;
    } else if (output_bits > 24u) {
        output_bits = 24u;
    }

    if (fmt == DFUNI_AUDIO_RJ) {
        /* Right-aligned `output_bits`-bit signed sample at LSB of 32-bit slot. */
        const uint32_t shift = 24u - (uint32_t)output_bits;
        const int32_t  rj    = x / (int32_t)(1u << shift);
        return (uint32_t)rj;
    }

    /* I2S and LJ: 24-bit signed audio MSB-aligned in 32-bit slot (lower 8 bits zeroed). */
    const uint32_t mask24 = (output_bits == 24u)
                                ? 0x00FFFFFFu
                                : (((1u << output_bits) - 1u) << (24u - (uint32_t)output_bits));
    return ((uint32_t)x & mask24) << 8;
}

static inline void __not_in_flash_func(dfuni_pack_osr_block)(dfuni_audio_fmt_t fmt,
                                                             uint8_t output_bits,
                                                             bool phase_invert,
                                                             uint32_t osr_samples,
                                                             const int32_t *l_samples,
                                                             const int32_t *r_samples,
                                                             uint32_t *out_words) {
    if (fmt == DFUNI_AUDIO_DSD) {
        /* Native DoP/DSD TX PIO is not enabled yet; emit silence rather than invalid PCM. */
        for (uint32_t i = 0u; i < osr_samples; ++i) {
            out_words[2u * i]      = 0u;
            out_words[2u * i + 1u] = 0u;
        }
        return;
    }

    for (uint32_t i = 0u; i < osr_samples; ++i) {
        out_words[2u * i]      = dfuni_pack_slot32(l_samples[i], fmt, output_bits, phase_invert);
        out_words[2u * i + 1u] = dfuni_pack_slot32(r_samples[i], fmt, output_bits, phase_invert);
    }
}

#endif /* DFUNI_AUDIO_PACK_H */
