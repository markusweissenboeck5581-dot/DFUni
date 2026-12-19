/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "dfuni_audio_pack.h"

int main(void) {
    const int32_t l_in[4] = { 0, 0x007FFFFF, -0x00800000, 0x00123456 };
    const int32_t r_in[4] = { -1, -0x007FFFFF, 0x00400000, -0x00123456 };
    uint32_t out[8];

    assert(dfuni_audio_cycles_per_sample(DFUNI_AUDIO_I2S) == 128u);
    assert(dfuni_audio_tx_block_words(4u) == 8u);

    /* I2S 24-bit: MSB-aligned in 32-bit slot, lower 8 bits zero */
    dfuni_pack_osr_block(DFUNI_AUDIO_I2S, 24u, false, 4u, l_in, r_in, out);
    assert(out[0] == 0x00000000u);
    assert(out[2] == 0x7FFFFF00u);
    assert(out[4] == 0x80000000u);
    assert(out[6] == 0x12345600u);
    assert(out[1] == 0xFFFFFF00u);
    assert(out[3] == 0x80000100u);

    /* I2S 16-bit: lower 16 bits masked out */
    dfuni_pack_osr_block(DFUNI_AUDIO_LJ, 16u, false, 4u, l_in, r_in, out);
    assert(out[6] == 0x12340000u);
    assert((out[2] & 0x0000FFFFu) == 0u);

    /* RJ 24/20/16-bit right alignment */
    dfuni_pack_osr_block(DFUNI_AUDIO_RJ, 24u, false, 4u, l_in, r_in, out);
    assert(out[6] == 0x00123456u);
    dfuni_pack_osr_block(DFUNI_AUDIO_RJ, 16u, false, 4u, l_in, r_in, out);
    assert(out[6] == 0x00001234u);
    dfuni_pack_osr_block(DFUNI_AUDIO_RJ, 20u, false, 4u, l_in, r_in, out);
    assert(out[6] == 0x00012345u);

    /* Phase inversion + INT32_MIN safety */
    assert(dfuni_apply_phase((-2147483647 - 1), true) == 2147483647);
    dfuni_pack_osr_block(DFUNI_AUDIO_I2S, 24u, true, 4u, l_in, r_in, out);
    assert(out[2] == 0x80000100u);
    assert(out[6] == 0xEDCBA900u || out[6] == 0xEDCBAA00u);
    assert((int32_t)out[6] == -((int32_t)0x12345600));

    /* DSD fallback emits silence */
    dfuni_pack_osr_block(DFUNI_AUDIO_DSD, 24u, false, 4u, l_in, r_in, out);
    for (int i = 0; i < 8; ++i) {
        assert(out[i] == 0u);
    }

    printf("PASS: dfuni_audio_pack I2S/LJ/RJ 16/20/24-bit, phase invert, INT32_MIN & DSD mute\n");
    return 0;
}
