/**********************************************************/
/*  SPDX-License-Identifier: MIT                          */
/*  SPDX-FileCopyrightText: Copyright (c) 2023 sugoku     */
/*  https://github.com/sugoku/piuio-pico-brokeIO          */
/**********************************************************/

#ifndef _INPUT_MUX4067_H
#define _INPUT_MUX4067_H

#include <stdint.h>
#include "piuio_config.h"
#include "piuio_structs.h"

#define BROKEIO_NUM_PAD_PANELS 5u

typedef struct {
    uint16_t p1_hits[BROKEIO_NUM_PAD_PANELS][4];
    uint16_t p2_hits[BROKEIO_NUM_PAD_PANELS][4];
    uint16_t p1_glitches[BROKEIO_NUM_PAD_PANELS][4];
    uint16_t p2_glitches[BROKEIO_NUM_PAD_PANELS][4];
} mux4067_telemetry_t;

extern uint32_t mux4067_vals[MUX_COUNT];  // 1 for each MUX state + global, we are caching them so we can poll faster even when the PC isn't asking
extern uint32_t mux4067_vals_db[MUX_COUNT];  // per-sensor debounced
extern mux4067_telemetry_t mux4067_telemetry;

extern const uint8_t mux_p1_inputs[];
extern const uint8_t mux_p2_inputs[];

void mux4067_init();
void mux4067_update(uint8_t mux_p1, uint8_t mux_p2);  // read from multiplexers and take in a value `mux` which determines which sensor we are reading from
void mux4067_enable();  // enable the multiplexer
void mux4067_disable();  // disable the multiplexer
void mux4067_reset();  // set all read inputs to an off state, reset all selector pins, disable the multiplexer
uint32_t mux4067_merged(uint32_t* vals);
uint32_t mux4067_merged_debounced(void);
void mux4067_reset_telemetry(void);

void mux4067_debounce();

#endif