/**********************************************************/
/*  SPDX-License-Identifier: MIT                          */
/*  SPDX-FileCopyrightText: Copyright (c) 2023 sugoku     */
/*  https://github.com/sugoku/piuio-pico-brokeIO          */
/**********************************************************/

#ifndef _INPUT_MODE_H
#define _INPUT_MODE_H

#include <stdbool.h>
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "piuio_config.h"

#define CONFIG_MAGIC    0xB10Cu
#define CONFIG_VERSION  1u
#define MAX_DEBOUNCE_MS 50u

typedef struct __attribute__((packed)) {
    uint16_t magic;               // bytes 0..1 (CONFIG_MAGIC)
    uint8_t  version;             // byte 2 (CONFIG_VERSION)
    // The current input mode (eg: PIUIO, XInput, Switch, Gamecube, etc).
    uint8_t  input_mode;          // byte 3
    // For ITG dedicabs; swap 1P and 2P lights in non-PIUIO modes.
    uint8_t  swap_pad_lights;     // byte 4
    // Runtime-configurable debounce times in milliseconds (0..MAX_DEBOUNCE_MS).
    uint8_t  debounce_press_ms;     // byte 5
    uint8_t  debounce_release_ms;   // byte 6
    // In direct_lights modes, mirror 1P/2P arrow presses onto MARQ1..4 until host takes over.
    uint8_t  direct_marquee_lights; // byte 7 (0 = off, 1 = on)
    uint8_t  reserved[8];           // bytes 8..15 (reserved for future settings, zero-padded)
} mutable_config_t;

_Static_assert(sizeof(mutable_config_t) == 16u,
               "mutable_config_t must be 16 bytes");

extern mutable_config_t config;
extern bool config_loaded;

mutable_config_t* load_config();

static inline const mutable_config_t* get_config() {
    return config_loaded ? &config : load_config();
}

void update_config_ram(const mutable_config_t* new_config);
void write_config(const mutable_config_t* new_config);

#endif
