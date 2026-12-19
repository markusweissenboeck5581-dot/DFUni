/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DFUNI_DAC_CATALOG_H
#define DFUNI_DAC_CATALOG_H

/* ============================================================================
 * DFUni - Modern Delta-Sigma DAC Catalog (|THD+N| >= 100 dB, 56 targets)
 *
 * Pure const Flash (.rodata) catalog across 8 vendor groups (Cirrus / Crystal
 * combined). Encodes supported control interfaces (I2C1 / SPI1 / HW), audio
 * serial formats (I2S / LJ / RJ / DSD), default I2C addresses, max SPI clock,
 * prominent chip modes, and strict dfuni_enforce_spec() validation.
 * ============================================================================ */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <ctype.h>
#include "dfuni_config.h"

typedef enum {
    DFUNI_VENDOR_CIRRUS_CRYSTAL = 0, /* Combined Cirrus Logic / Crystal Semiconductor */
    DFUNI_VENDOR_AKM            = 1,
    DFUNI_VENDOR_ESS            = 2,
    DFUNI_VENDOR_TI_BB          = 3,
    DFUNI_VENDOR_ANALOG_DEV     = 4,
    DFUNI_VENDOR_WOLFSON        = 5,
    DFUNI_VENDOR_ROHM           = 6,
    DFUNI_VENDOR_NPC            = 7,
    DFUNI_VENDOR_COUNT          = 8
} dfuni_vendor_t;

/* Control bus capability flags */
#define DFUNI_CCAP_I2C          (1u << 0)
#define DFUNI_CCAP_SPI          (1u << 1)
#define DFUNI_CCAP_HW           (1u << 2)

/* Audio format capability flags */
#define DFUNI_ACAP_I2S          (1u << 4)
#define DFUNI_ACAP_LJ           (1u << 5)
#define DFUNI_ACAP_RJ           (1u << 6)
#define DFUNI_ACAP_DSD          (1u << 7)

/* Prominent chip operating mode capability flags */
#define DFUNI_MCAP_STEREO       (1u << 8)
#define DFUNI_MCAP_DUAL_MONO    (1u << 9)
#define DFUNI_MCAP_DF_BYPASS    (1u << 10)
#define DFUNI_MCAP_DIRECT_NOS   (1u << 11)
#define DFUNI_MCAP_INT_FILTER   (1u << 12)

typedef struct {
    uint16_t id;
    uint8_t  vendor;          /* dfuni_vendor_t */
    const char *cli_name;
    const char *oled_name;    /* <= 15 chars */
    uint8_t  thdn_neg_db;     /* e.g. 115 => -115 dB */
    uint8_t  default_ctrl;    /* dfuni_ctrl_bus_t */
    uint8_t  default_audio;   /* dfuni_audio_fmt_t */
    uint8_t  default_mode;    /* dfuni_chip_mode_t */
    uint8_t  i2c_addr_7bit;   /* 0 if SPI/HW-only */
    uint8_t  max_spi_mhz;     /* 0 if I2C/HW-only */
    uint8_t  int_filter_cnt;  /* # of internal filter bank presets */
    uint32_t max_fs_hz;       /* Max PCM input rate */
    uint32_t cap_flags;
} dfuni_dac_desc_t;

static const char *const g_dfuni_vendor_names[DFUNI_VENDOR_COUNT] = {
    "Cirrus/Crystal",
    "AKM",
    "ESS Sabre",
    "TI / Burr-Brown",
    "Analog Dev",
    "Wolfson",
    "ROHM",
    "NPC"
};

#define _I2C  DFUNI_CCAP_I2C
#define _SPI  DFUNI_CCAP_SPI
#define _HW   DFUNI_CCAP_HW
#define _I2S  DFUNI_ACAP_I2S
#define _LJ   DFUNI_ACAP_LJ
#define _RJ   DFUNI_ACAP_RJ
#define _DSD  DFUNI_ACAP_DSD
#define _ST   DFUNI_MCAP_STEREO
#define _DM   DFUNI_MCAP_DUAL_MONO
#define _DFB  DFUNI_MCAP_DF_BYPASS
#define _NOS  DFUNI_MCAP_DIRECT_NOS
#define _FLT  DFUNI_MCAP_INT_FILTER

static const dfuni_dac_desc_t g_dfuni_dacs[] = {
    /* --- Cirrus / Crystal (11) --- */
    {  0, 0, "cs4329",  "CS4329",   100, DFUNI_CTRL_HW,  DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 0, 1,  48000, _HW|_I2S|_LJ|_RJ|_ST },
    {  1, 0, "cs4390",  "CS4390",   100, DFUNI_CTRL_HW,  DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 0, 1,  48000, _HW|_I2S|_LJ|_RJ|_ST },
    {  2, 0, "cs4391a", "CS4391A",  100, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x18, 6, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    {  3, 0, "cs4392",  "CS4392",   100, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x18, 6, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    {  4, 0, "cs4396",  "CS4396",   100, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x18, 6, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    {  5, 0, "cs4397",  "CS4397",   102, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x18, 6, 2, 192000, _I2C|_SPI|_DSD|_I2S|_LJ|_RJ|_ST|_FLT },
    {  6, 0, "cs4398",  "CS4398",   107, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x48, 6, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_FLT },
    {  7, 0, "cs4399",  "CS4399",   108, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x30, 6, 5, 384000, _I2C|_SPI|_I2S|_LJ|_ST|_NOS|_FLT },
    {  8, 0, "cs43122", "CS43122",  102, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x18, 6, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    {  9, 0, "cs43131", "CS43131",  115, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x30, 6, 5, 384000, _I2C|_SPI|_I2S|_LJ|_DSD|_ST|_NOS|_FLT },
    { 10, 0, "cs43198", "CS43198",  115, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x30, 6, 5, 384000, _I2C|_SPI|_I2S|_LJ|_DSD|_ST|_DM|_NOS|_FLT },

    /* --- AKM (14) --- */
    { 11, 1, "ak4393",  "AK4393",   100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 5, 2,  96000, _SPI|_HW|_I2S|_LJ|_RJ|_ST|_FLT },
    { 12, 1, "ak4394",  "AK4394",   100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 5, 2, 192000, _SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    { 13, 1, "ak4395",  "AK4395",   100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 5, 2, 192000, _SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    { 14, 1, "ak4396",  "AK4396",   100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 5, 2, 192000, _SPI|_I2S|_LJ|_RJ|_DSD|_ST|_FLT },
    { 15, 1, "ak4397",  "AK4397",   102, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 5, 2, 192000, _SPI|_I2S|_LJ|_RJ|_DSD|_ST|_FLT },
    { 16, 1, "ak4399",  "AK4399",   107, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x00, 5, 4, 192000, _SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_FLT },
    { 17, 1, "ak4414",  "AK4414",   107, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 5, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_FLT },
    { 18, 1, "ak4452",  "AK4452",   107, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 5, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_FLT },
    { 19, 1, "ak4458",  "AK4458",   107, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 5, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_FLT },
    { 20, 1, "ak4490",  "AK4490EQ", 112, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 5, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_NOS|_FLT },
    { 21, 1, "ak4493",  "AK4493S",  115, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 6, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_NOS|_FLT },
    { 22, 1, "ak4495s", "AK4495S",  105, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 5, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_ST|_DM|_FLT },
    { 23, 1, "ak4497",  "AK4497EQ", 116, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO,    0x10, 5, 6, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_NOS|_FLT },
    { 24, 1, "ak4499",  "AK4499EQ", 124, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_DUAL_MONO, 0x10, 5, 6, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_NOS|_FLT },

    /* --- ESS Sabre (9) --- */
    { 25, 2, "es9018s",   "ES9018S",   120, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 3, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_DM|_FLT },
    { 26, 2, "es9018k2m", "ES9018K2M", 120, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 3, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_FLT },
    { 27, 2, "es9026pro", "ES9026PRO", 110, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 7, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_DM|_FLT },
    { 28, 2, "es9028pro", "ES9028PRO", 122, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 7, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_DM|_DFB|_FLT },
    { 29, 2, "es9038pro", "ES9038PRO", 122, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 7, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_DM|_DFB|_FLT },
    { 30, 2, "es9038q2m", "ES9038Q2M", 120, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 7, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_FLT },
    { 31, 2, "es9039pro", "ES9039PRO", 122, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 10, 8, 384000, _I2C|_SPI|_I2S|_LJ|_DSD|_ST|_DM|_DFB|_FLT },
    { 32, 2, "es9039q2m", "ES9039Q2M", 120, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 10, 8, 384000, _I2C|_SPI|_I2S|_LJ|_DSD|_ST|_FLT },
    { 33, 2, "es9068as",  "ES9068AS",  120, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x48, 0, 3, 384000, _I2C|_I2S|_LJ|_DSD|_ST|_FLT },

    /* --- TI / Burr-Brown Delta-Sigma (8) --- */
    { 34, 3, "pcm1730",  "PCM1730",  102, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 2, 192000, _SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    { 35, 3, "pcm1738",  "PCM1738",  104, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 2, 384000, _SPI|_I2S|_LJ|_RJ|_ST|_DM|_DFB|_FLT },
    { 36, 3, "pcm1791a", "PCM1791A", 101, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x4C, 10, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_ST|_DM|_FLT },
    { 37, 3, "pcm1792a", "PCM1792A", 108, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x4C, 10, 2, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_DFB|_FLT },
    { 38, 3, "pcm1794a", "PCM1794A", 108, DFUNI_CTRL_HW,  DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 0,  2, 384000, _HW|_I2S|_LJ|_RJ|_ST|_DM|_DFB|_FLT },
    { 39, 3, "pcm1795",  "PCM1795",  106, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x4C, 10, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_FLT },
    { 40, 3, "pcm1796",  "PCM1796",  102, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x4C, 10, 2, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_FLT },
    { 41, 3, "pcm1798",  "PCM1798",  102, DFUNI_CTRL_HW,  DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 0,  2, 192000, _HW|_I2S|_LJ|_RJ|_ST|_DM|_FLT },

    /* --- Analog Devices Delta-Sigma (5) --- */
    { 42, 4, "ad1852", "AD1852", 100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 2, 192000, _SPI|_I2S|_LJ|_RJ|_ST|_FLT },
    { 43, 4, "ad1853", "AD1853", 104, DFUNI_CTRL_HW,  DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 0,  1, 384000, _HW|_I2S|_LJ|_RJ|_ST|_DFB },
    { 44, 4, "ad1854", "AD1854", 101, DFUNI_CTRL_HW,  DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 0,  1,  96000, _HW|_I2S|_LJ|_RJ|_ST },
    { 45, 4, "ad1855", "AD1855", 100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 1,  96000, _SPI|_I2S|_LJ|_RJ|_ST },
    { 46, 4, "ad1955", "AD1955", 110, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 2, 384000, _SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_DFB|_FLT },

    /* --- Wolfson (4) --- */
    { 47, 5, "wm8716", "WM8716", 100, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 1, 192000, _SPI|_HW|_I2S|_LJ|_RJ|_ST },
    { 48, 5, "wm8740", "WM8740", 104, DFUNI_CTRL_SPI, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x00, 10, 2, 192000, _SPI|_HW|_I2S|_LJ|_RJ|_ST|_DM|_FLT },
    { 49, 5, "wm8741", "WM8741", 100, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x1A, 10, 5, 384000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_DFB|_FLT },
    { 50, 5, "wm8742", "WM8742", 100, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x1A, 10, 5, 192000, _I2C|_SPI|_I2S|_LJ|_RJ|_DSD|_ST|_DM|_FLT },

    /* --- ROHM (2) --- */
    { 51, 6, "bd34301", "BD34301EKV", 115, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x1C, 10, 2, 384000, _I2C|_SPI|_I2S|_LJ|_DSD|_ST|_DM|_FLT },
    { 52, 6, "bd34352", "BD34352EKV", 112, DFUNI_CTRL_I2C, DFUNI_AUDIO_I2S, DFUNI_MODE_STEREO, 0x1C, 10, 2, 384000, _I2C|_SPI|_I2S|_LJ|_DSD|_ST|_DM|_FLT },

    /* --- NPC (3, incl. SM5865CM for direct DFUni integration) --- */
    { 53, 7, "sm5861", "SM5861AP",  96, DFUNI_CTRL_HW, DFUNI_AUDIO_RJ, DFUNI_MODE_DF_BYPASS, 0x00, 0, 0, 384000, _HW|_RJ|_ST|_DFB },
    { 54, 7, "sm5864", "SM5864AP", 102, DFUNI_CTRL_HW, DFUNI_AUDIO_RJ, DFUNI_MODE_DF_BYPASS, 0x00, 0, 0, 384000, _HW|_RJ|_ST|_DFB },
    { 55, 7, "sm5865", "SM5865CM", 108, DFUNI_CTRL_HW, DFUNI_AUDIO_RJ, DFUNI_MODE_DF_BYPASS, 0x00, 0, 0, 384000, _HW|_RJ|_LJ|_ST|_DM|_DFB }
};

#undef _I2C
#undef _SPI
#undef _HW
#undef _I2S
#undef _LJ
#undef _RJ
#undef _DSD
#undef _ST
#undef _DM
#undef _DFB
#undef _NOS
#undef _FLT

#define DFUNI_DAC_COUNT (sizeof(g_dfuni_dacs) / sizeof(g_dfuni_dacs[0]))

static inline const dfuni_dac_desc_t *dfuni_dac_find(uint16_t id) {
    if (id < (uint16_t)DFUNI_DAC_COUNT) return &g_dfuni_dacs[id];
    return &g_dfuni_dacs[0];
}

static inline const dfuni_dac_desc_t *dfuni_dac_find_by_cli(const char *name) {
    if (!name || !name[0]) return NULL;
    char low[24];
    size_t i = 0u;
    for (; i < sizeof(low) - 1u && name[i] != '\0'; ++i) low[i] = (char)tolower((unsigned char)name[i]);
    low[i] = '\0';
    for (uint32_t k = 0u; k < DFUNI_DAC_COUNT; ++k) {
        if (strcmp(g_dfuni_dacs[k].cli_name, low) == 0) return &g_dfuni_dacs[k];
    }
    return NULL;
}

static inline bool dfuni_ctrl_allowed(const dfuni_dac_desc_t *d, dfuni_ctrl_bus_t bus) {
    if (!d) return false;
    if (bus == DFUNI_CTRL_I2C) return (d->cap_flags & DFUNI_CCAP_I2C) != 0u;
    if (bus == DFUNI_CTRL_SPI) return (d->cap_flags & DFUNI_CCAP_SPI) != 0u;
    if (bus == DFUNI_CTRL_HW)  return (d->cap_flags & DFUNI_CCAP_HW) != 0u;
    return false;
}

static inline bool dfuni_audio_allowed(const dfuni_dac_desc_t *d, dfuni_audio_fmt_t fmt) {
    if (!d) return false;
    if (fmt == DFUNI_AUDIO_I2S) return (d->cap_flags & DFUNI_ACAP_I2S) != 0u;
    if (fmt == DFUNI_AUDIO_LJ)  return (d->cap_flags & DFUNI_ACAP_LJ) != 0u;
    if (fmt == DFUNI_AUDIO_RJ)  return (d->cap_flags & DFUNI_ACAP_RJ) != 0u;
    if (fmt == DFUNI_AUDIO_DSD) return (d->cap_flags & DFUNI_ACAP_DSD) != 0u;
    return false;
}

static inline bool dfuni_mode_allowed(const dfuni_dac_desc_t *d, dfuni_chip_mode_t m) {
    if (!d) return false;
    if (m == DFUNI_MODE_STEREO)     return (d->cap_flags & DFUNI_MCAP_STEREO) != 0u;
    if (m == DFUNI_MODE_DUAL_MONO)  return (d->cap_flags & DFUNI_MCAP_DUAL_MONO) != 0u;
    if (m == DFUNI_MODE_DF_BYPASS)  return (d->cap_flags & DFUNI_MCAP_DF_BYPASS) != 0u;
    if (m == DFUNI_MODE_DIRECT_NOS) return (d->cap_flags & DFUNI_MCAP_DIRECT_NOS) != 0u;
    if (m == DFUNI_MODE_HW_FILTER)  return (d->cap_flags & DFUNI_MCAP_INT_FILTER) != 0u;
    return false;
}

static inline uint32_t dfuni_enforce_spec(dfuni_runtime_config_t *cfg) {
    uint32_t adj = 0u;
    if (cfg->target_dac_id >= (uint16_t)DFUNI_DAC_COUNT) {
        cfg->target_dac_id = 0u;
        adj |= 1u;
    }
    const dfuni_dac_desc_t *d = &g_dfuni_dacs[cfg->target_dac_id];
    if (!dfuni_ctrl_allowed(d, cfg->ctrl_bus)) {
        cfg->ctrl_bus = (dfuni_ctrl_bus_t)d->default_ctrl;
        adj |= 2u;
    }
    if (!dfuni_audio_allowed(d, cfg->audio_fmt)) {
        cfg->audio_fmt = (dfuni_audio_fmt_t)d->default_audio;
        adj |= 4u;
    }
    if (!dfuni_mode_allowed(d, cfg->chip_mode)) {
        cfg->chip_mode = (dfuni_chip_mode_t)d->default_mode;
        adj |= 8u;
    }
    if (cfg->sample_rate_hz > d->max_fs_hz) {
        cfg->sample_rate_hz = d->max_fs_hz;
        adj |= 16u;
    }
    if (d->int_filter_cnt > 0u && cfg->internal_filter_idx >= d->int_filter_cnt) {
        cfg->internal_filter_idx = 0u;
        adj |= 32u;
    }
    if (cfg->ctrl_bus == DFUNI_CTRL_I2C && cfg->i2c_addr_7bit == 0u) {
        cfg->i2c_addr_7bit = d->i2c_addr_7bit;
    }
    if (cfg->osr_factor != 1u && cfg->osr_factor != 2u &&
        cfg->osr_factor != 4u && cfg->osr_factor != 8u) {
        cfg->osr_factor = 1u;
    }
    while (cfg->osr_factor > 1u &&
           ((uint64_t)cfg->sample_rate_hz * (uint64_t)cfg->osr_factor) > (uint64_t)d->max_fs_hz) {
        cfg->osr_factor = (uint8_t)(cfg->osr_factor / 2u);
    }
    return adj;
}

static inline void dfuni_apply_target_defaults(dfuni_runtime_config_t *cfg, uint16_t id) {
    const dfuni_dac_desc_t *d = dfuni_dac_find(id);
    cfg->target_dac_id       = d->id;
    cfg->ctrl_bus            = (dfuni_ctrl_bus_t)d->default_ctrl;
    cfg->audio_fmt           = (dfuni_audio_fmt_t)d->default_audio;
    cfg->chip_mode           = (dfuni_chip_mode_t)d->default_mode;
    cfg->i2c_addr_7bit       = d->i2c_addr_7bit;
    cfg->internal_filter_idx = 0u;
    cfg->mclk_out_enabled    = true;
    (void)dfuni_enforce_spec(cfg);
}

static inline const char *dfuni_ctrl_name(dfuni_ctrl_bus_t b) {
    if (b == DFUNI_CTRL_I2C) return "I2C1";
    if (b == DFUNI_CTRL_SPI) return "SPI1";
    return "HW-Strap";
}

static inline const char *dfuni_audio_name(dfuni_audio_fmt_t f) {
    if (f == DFUNI_AUDIO_LJ)  return "LJ";
    if (f == DFUNI_AUDIO_RJ)  return "RJ";
    if (f == DFUNI_AUDIO_DSD) return "DSD";
    return "I2S";
}

static inline const char *dfuni_mode_name(dfuni_chip_mode_t m) {
    if (m == DFUNI_MODE_DUAL_MONO)  return "Dual-Mono";
    if (m == DFUNI_MODE_DF_BYPASS)  return "DF-Bypass";
    if (m == DFUNI_MODE_DIRECT_NOS) return "Direct/NOS";
    if (m == DFUNI_MODE_HW_FILTER)  return "Int Filter";
    return "Stereo";
}

#endif /* DFUNI_DAC_CATALOG_H */
