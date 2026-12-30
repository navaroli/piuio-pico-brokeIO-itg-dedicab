/**********************************************************/
/*  SPDX-License-Identifier: MIT                          */
/*  SPDX-FileCopyrightText: Copyright (c) 2023 sugoku     */
/*  https://github.com/sugoku/piuio-pico-brokeIO          */
/**********************************************************/

#include "input_mux4067.h"
#include "input_mode.h"

#include <string.h>
#include "bsp/board.h"

_Static_assert(MUX_S1_PIN == MUX_S0_PIN + 1 &&
               MUX_S2_PIN == MUX_S0_PIN + 2 &&
               MUX_S3_PIN == MUX_S0_PIN + 3,
               "MUX_S0..S3 pins must be contiguous for atomic gpio_put_masked");

uint32_t mux4067_vals[MUX_COUNT] = {0};
uint32_t mux4067_vals_db[MUX_COUNT] = {0};  // per-sensor debounced
mux4067_telemetry_t mux4067_telemetry = {0};

// debouncing helper arrays (per-sensor / global)
static uint32_t mux4067_vals_last[MUX_COUNT] = {0};
static uint64_t press_ts[MUX_COUNT][32] = {0};
static uint64_t release_ts[MUX_COUNT][32] = {0};

// panel-level merged pad debounce state (cross-sensor press + hold continuity)
static uint32_t mux4067_merged_pads_db = 0;
static uint32_t mux4067_merged_pads_last = 0;
static uint64_t merged_press_ts[32] = {0};
static uint64_t merged_release_ts[32] = {0};

// O(1) channel owner lookup: 0 = MUX_GLOBAL, 1 = P1 pad mux, 2 = P2 pad mux
static uint8_t chan_owner[32] = {0};

#define MUX_P1_INPUTS_SIZE 5
const uint8_t mux_p1_inputs[] = {
    MUX4067_P1_UPLEFT,
    MUX4067_P1_UPRIGHT,
    MUX4067_P1_CENTER,
    MUX4067_P1_DOWNLEFT,
    MUX4067_P1_DOWNRIGHT,
};
#define MUX_P2_INPUTS_SIZE 5
const uint8_t mux_p2_inputs[] = {
    MUX4067_P2_UPLEFT,
    MUX4067_P2_UPRIGHT,
    MUX4067_P2_CENTER,
    MUX4067_P2_DOWNLEFT,
    MUX4067_P2_DOWNRIGHT,
};

static inline void sat_inc_u16(uint16_t* counter) {
    if (*counter != UINT16_MAX) {
        (*counter)++;
    }
}

void mux4067_init() {
    memset(chan_owner, 0, sizeof(chan_owner));
    for (int j = 0; j < MUX_P1_INPUTS_SIZE; j++) {
        chan_owner[mux_p1_inputs[j]] = 1u;
    }
    for (int j = 0; j < MUX_P2_INPUTS_SIZE; j++) {
        chan_owner[mux_p2_inputs[j]] = 2u;
    }

    gpio_init(MUX_ENABLE_PIN);
    gpio_init(MUX1_IN_PIN);
    gpio_init(MUX2_IN_PIN);

    gpio_init(MUX_S0_PIN);
    gpio_init(MUX_S1_PIN);
    gpio_init(MUX_S2_PIN);
    gpio_init(MUX_S3_PIN);

    // set pinModes
    gpio_set_dir(MUX_ENABLE_PIN, true);  // set to output

    gpio_set_dir(MUX1_IN_PIN, false);  // set to input
    gpio_set_dir(MUX2_IN_PIN, false);  // set to input
    #ifdef PULLUP_IN
        gpio_pull_up(MUX1_IN_PIN);  // enable pull-up resistor
        gpio_pull_up(MUX2_IN_PIN);  // enable pull-up resistor
    #endif

    gpio_set_dir(MUX_S0_PIN, true);  // set to output
    gpio_set_dir(MUX_S1_PIN, true);  // set to output
    gpio_set_dir(MUX_S2_PIN, true);  // set to output
    gpio_set_dir(MUX_S3_PIN, true);  // set to output

    // make sure everything is low
    mux4067_reset();
    // enable MUXes
    mux4067_enable();
}

void mux4067_enable() {
    gpio_put(MUX_ENABLE_PIN, 0);
}

void mux4067_disable() {
    gpio_put(MUX_ENABLE_PIN, 1);
}

void mux4067_reset() {
    // set read inputs to 0
    for (int i = 0; i < MUX_COUNT; i++) {
        mux4067_vals[i] = 0;
        mux4067_vals_db[i] = 0;
        mux4067_vals_last[i] = 0;
    }
    mux4067_merged_pads_db = 0;
    mux4067_merged_pads_last = 0;
    mux4067_reset_telemetry();

    // clear all selector pins atomically
    gpio_put_masked(0xFu << MUX_S0_PIN, 0u);

    // disable MUX until enabled again
    mux4067_disable();
}

void mux4067_reset_telemetry(void) {
    memset(&mux4067_telemetry, 0, sizeof(mux4067_telemetry));
}

void mux4067_update(uint8_t mux_p1, uint8_t mux_p2) {
    const uint8_t mux_lookup[3] = { MUX_GLOBAL, mux_p1, mux_p2 };
    const uint32_t sel_mask = 0xFu << MUX_S0_PIN;

    for (int i = 15; i >= 0; i--) {
        // set all 4 selector pins atomically to avoid intermediate address glitches
        gpio_put_masked(sel_mask, ((uint32_t)i) << MUX_S0_PIN);

        busy_wait_us(WAIT_INPUT_MUX4067);  // wait for selector to settle

        uint8_t mux1 = mux_lookup[chan_owner[i]];
        uint8_t mux2 = mux_lookup[chan_owner[i + 16]];

        // read this value from BOTH muxes and store them in the ith bit and the (i+16)th bit respectively
        #ifdef PULLUP_IN
            SETORCLRBIT(mux4067_vals[mux1], i, !gpio_get(MUX1_IN_PIN));
            SETORCLRBIT(mux4067_vals[mux2], i + 16, !gpio_get(MUX2_IN_PIN));
        #else
            SETORCLRBIT(mux4067_vals[mux1], i, gpio_get(MUX1_IN_PIN));
            SETORCLRBIT(mux4067_vals[mux2], i + 16, gpio_get(MUX2_IN_PIN));
        #endif
    }
}

uint32_t mux4067_merged(uint32_t* vals) {
    return vals[0] | vals[1] | vals[2] | vals[3] | vals[4];
}

uint32_t mux4067_merged_debounced(void) {
    return mux4067_merged_pads_db | mux4067_vals_db[MUX_GLOBAL];
}

#if defined(DEBOUNCING)
static inline void debounce_bit(
    int mux,
    uint8_t bit,
    uint32_t raw_w,
    uint64_t current_ts,
    uint64_t debounce_press_us,
    uint64_t debounce_release_us,
    uint16_t* hits,
    uint16_t* glitches) {
    bool state = GETBIT(raw_w, bit) != 0u;
    bool db_state = GETBIT(mux4067_vals_db[mux], bit) != 0u;
    bool last_state = GETBIT(mux4067_vals_last[mux], bit) != 0u;

    if (state != last_state) {
        if (state) {
            press_ts[mux][bit] = current_ts;
        } else {
            release_ts[mux][bit] = current_ts;
            if (!db_state && glitches != NULL) {
                sat_inc_u16(glitches);
            }
        }
    }

    if (state && !db_state && (current_ts - press_ts[mux][bit]) >= debounce_press_us) {
        SETBIT(mux4067_vals_db[mux], bit);
        if (hits != NULL) {
            sat_inc_u16(hits);
        }
    } else if (!state && db_state && (current_ts - release_ts[mux][bit]) >= debounce_release_us) {
        CLRBIT(mux4067_vals_db[mux], bit);
    }

    SETORCLRBIT(mux4067_vals_last[mux], bit, state);
}
#endif

void mux4067_debounce() {
    #if defined(DEBOUNCING)
    uint64_t current_ts = time_us_64();
    const mutable_config_t* cfg = get_config();
    uint64_t debounce_press_us = (uint64_t)cfg->debounce_press_ms * 1000ull;
    uint64_t debounce_release_us = (uint64_t)cfg->debounce_release_ms * 1000ull;

    // 1. Strictly per-sensor debounce for mux 0..3 (accurate diagnostics + telemetry)
    for (int mux = 0; mux < 4; mux++) {
        uint32_t raw_w = mux4067_vals[mux];
        uint32_t work = (raw_w ^ mux4067_vals_db[mux]) | (raw_w ^ mux4067_vals_last[mux]);
        if (work == 0u) {
            continue;
        }
        for (uint8_t p = 0; p < BROKEIO_NUM_PAD_PANELS; p++) {
            uint8_t p1_bit = mux_p1_inputs[p];
            if (GETBIT(work, p1_bit)) {
                debounce_bit(mux, p1_bit, raw_w, current_ts,
                             debounce_press_us, debounce_release_us,
                             &mux4067_telemetry.p1_hits[p][mux],
                             &mux4067_telemetry.p1_glitches[p][mux]);
            }
            uint8_t p2_bit = mux_p2_inputs[p];
            if (GETBIT(work, p2_bit)) {
                debounce_bit(mux, p2_bit, raw_w, current_ts,
                             debounce_press_us, debounce_release_us,
                             &mux4067_telemetry.p2_hits[p][mux],
                             &mux4067_telemetry.p2_glitches[p][mux]);
            }
        }
    }

    // 2. Panel-level merged pad debounce (cross-sensor roll-across press & hold continuity)
    uint32_t raw_pads = mux4067_vals[0] | mux4067_vals[1] | mux4067_vals[2] | mux4067_vals[3];
    uint32_t mwork = (raw_pads ^ mux4067_merged_pads_db) | (raw_pads ^ mux4067_merged_pads_last);
    while (mwork != 0u) {
        uint8_t bit = (uint8_t)__builtin_ctz(mwork);
        mwork &= mwork - 1u;

        bool state = GETBIT(raw_pads, bit) != 0u;
        bool db_state = GETBIT(mux4067_merged_pads_db, bit) != 0u;
        bool last_state = GETBIT(mux4067_merged_pads_last, bit) != 0u;

        if (state != last_state) {
            if (state) {
                merged_press_ts[bit] = current_ts;
            } else {
                merged_release_ts[bit] = current_ts;
            }
        }

        if (state && !db_state && (current_ts - merged_press_ts[bit]) >= debounce_press_us) {
            SETBIT(mux4067_merged_pads_db, bit);
        } else if (!state && db_state && (current_ts - merged_release_ts[bit]) >= debounce_release_us) {
            CLRBIT(mux4067_merged_pads_db, bit);
        }
        SETORCLRBIT(mux4067_merged_pads_last, bit, state);
    }

    // 3. Cabinet / global buttons (MUX_GLOBAL) with minimum mechanical-switch debounce floor
    uint32_t graw = mux4067_vals[MUX_GLOBAL];
    uint32_t gwork = (graw ^ mux4067_vals_db[MUX_GLOBAL]) | (graw ^ mux4067_vals_last[MUX_GLOBAL]);
    if (gwork != 0u) {
        uint8_t cab_press_ms = (cfg->debounce_press_ms > CABINET_MIN_DEBOUNCE_PRESS_MS)
                               ? cfg->debounce_press_ms
                               : CABINET_MIN_DEBOUNCE_PRESS_MS;
        uint8_t cab_release_ms = (cfg->debounce_release_ms > CABINET_MIN_DEBOUNCE_RELEASE_MS)
                                 ? cfg->debounce_release_ms
                                 : CABINET_MIN_DEBOUNCE_RELEASE_MS;
        uint64_t cab_press_us = (uint64_t)cab_press_ms * 1000ull;
        uint64_t cab_release_us = (uint64_t)cab_release_ms * 1000ull;

        while (gwork != 0u) {
            uint8_t bit = (uint8_t)__builtin_ctz(gwork);
            gwork &= gwork - 1u;
            debounce_bit(MUX_GLOBAL, bit, graw, current_ts,
                         cab_press_us, cab_release_us, NULL, NULL);
        }
    }
    #else
    memcpy(mux4067_vals_db, mux4067_vals, sizeof(mux4067_vals));
    mux4067_merged_pads_db = mux4067_vals[0] | mux4067_vals[1] | mux4067_vals[2] | mux4067_vals[3];
    #endif
}
