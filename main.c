/*******************************************************************************************/
/*  SPDX-License-Identifier: MIT                                                           */
/*  SPDX-FileCopyrightText: Copyright (c) 2023 48productions, therathatter, dj505, sugoku  */
/*  https://github.com/sugoku/piuio-pico-brokeIO                                           */
/*******************************************************************************************/

#include <stdlib.h>
#include <stdio.h>

#include "bsp/board.h"
#include "device/usbd.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/uart.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/multicore.h"

#include "piuio_structs.h"
#include "piuio_config.h"
#include "input_mode.h"

// #include "uart_structs.h"

#include "input_mux4067.h"
#include "lights_latch32.h"
#include "usb_control.h"

#include "reports/hid_report.h"
#include "reports/keyboard_report.h"
#include "reports/lxio_report.h"
#include "reports/switch_report.h"
#include "reports/xinput_report.h"
#include "reports/gamecube_report.h"

// please fix all of this CDC code
enum
{
  ITF_NUM_CDC_0 = 0,
  ITF_NUM_CDC_0_DATA,
  ITF_NUM_TOTAL_SERIAL
};

#include "xinput_driver.h"
#include "device/usbd_pvt.h"

#ifdef ENABLE_WS2812_SUPPORT
#include "piuio_ws2812.h"
#endif

// const uint8_t pos[] = { 3, 0, 2, 1, 4 }; // don't touch this
// i touched it

bool config_mode = false;
bool config_switched = false;
bool swap_sweep_active = false;
uint32_t last_swap_toggle_ts = 0;
bool marquee_anim_active = false;
uint32_t last_marquee_toggle_ts = 0;
bool watchdog_reboot_flag = false;
bool coin_guard_tripped = false;
uint32_t last_loop_us = 0;
uint32_t min_loop_us = UINT32_MAX;
uint32_t max_loop_us = 0;
uint32_t stats_epoch_ms = 0;
uint8_t usb_reset_count = 0;
bool usb_mounted_once = false;
bool force_send_report = false;

mutable_config_t config_tmp;

// set pad lights based on whether an arrow is pressed or not, bypassing the host
// automatically enabled for all modes besides PIUIO and LXIO
bool direct_lights = false;

// have brokeIO automatically switch mux between reads instead of waiting for
// host signal (required for everything except PIUIO)
bool auto_mux = false;

// merge all sensors for a panel, so that the host receives all sensor readings
// ORed together (stepping on at least one sensor always triggers the arrow)
bool merge_mux = false;

// this mode is used to confirm the functionality of a brokeIO
// it maps each input in the 4067 mux to its corresponding output on the latch
const bool factory_test_mode = false;

// is JAMMA_Q toggled on or off
bool q_toggle = false;

bool last_q = false;

bool jamma_w = false;
bool jamma_x = false;
bool jamma_y = false;
bool jamma_z = false;

// used for auto mux mode
uint8_t current_mux = 0;

uint32_t serial_lights_buf;

uint32_t last_service_ts;
uint32_t last_p1_cn_ts;
uint32_t last_p2_cn_ts;
uint8_t hid_rx_buf[32];

extern uint8_t xinput_out_buffer[XINPUT_OUT_SIZE];

// PIUIO input and output data
// note that inputs are ACTIVE LOW
struct inputArray input = {
    .data = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}
};

struct inputArray last_input = {
    .data = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}
};

// use this array for PIUIO when all inputs should be off
const uint8_t all_inputs_off[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct inputArray input_mux[MUX_COUNT];

// note that lights array are ACTIVE HIGH
struct lightsArray lights = {
    .data = {0x00}
};
// this is a lights array that gets written to when data is still being transferred.
// once data is finished transferring it should copy its contents to the real lights array
struct lightsArray temp_lights = {
    .data = {0x00}
};

extern uint32_t mux4067_vals_db[MUX_COUNT];

void update_input_mux() {
    uint32_t buf_mux_global;
    uint32_t buf_mux_p1;
    uint32_t buf_mux_p2;
    
    if (merge_mux || config_mode) {
        uint32_t merged = mux4067_merged_debounced();
        buf_mux_global = merged;
        buf_mux_p1 = merged;
        buf_mux_p2 = merged;
    } else {
        buf_mux_global = mux4067_vals_db[MUX_GLOBAL];
        buf_mux_p1 = mux4067_vals_db[lights.p1_mux];
        buf_mux_p2 = mux4067_vals_db[lights.p2_mux];
    }
    
    // logic is negative
    input.p1_ul = !GETBIT(buf_mux_p1, MUX4067_P1_UPLEFT);
    input.p1_ur = !GETBIT(buf_mux_p1, MUX4067_P1_UPRIGHT);
    input.p1_cn = !GETBIT(buf_mux_p1, MUX4067_P1_CENTER);
    input.p1_dl = !GETBIT(buf_mux_p1, MUX4067_P1_DOWNLEFT);
    input.p1_dr = !GETBIT(buf_mux_p1, MUX4067_P1_DOWNRIGHT);

    input.p2_ul = !GETBIT(buf_mux_p2, MUX4067_P2_UPLEFT);
    input.p2_ur = !GETBIT(buf_mux_p2, MUX4067_P2_UPRIGHT);
    input.p2_cn = !GETBIT(buf_mux_p2, MUX4067_P2_CENTER);
    input.p2_dl = !GETBIT(buf_mux_p2, MUX4067_P2_DOWNLEFT);
    input.p2_dr = !GETBIT(buf_mux_p2, MUX4067_P2_DOWNRIGHT);

    // Menu buttons specific to ITG dedicab.
    // PX_DOWNRIGHT is the menu start for P1/P2.
    input.p1_select = !GETBIT(buf_mux_global, MUX4067_JAMMA_W);
    input.p1_menu_l = !GETBIT(buf_mux_global, MUX4067_JAMMA_X);
    input.p1_menu_r = !GETBIT(buf_mux_global, MUX4067_JAMMA_Y);
    input.p2_select = !GETBIT(buf_mux_global, MUX4067_P2_SELECT);
    input.p2_menu_l = !GETBIT(buf_mux_global, MUX4067_P2_MENU_L);
    input.p2_menu_r = !GETBIT(buf_mux_global, MUX4067_P2_MENU_R);

    input.p1_coin = !GETBIT(buf_mux_global, MUX4067_P1_COIN);
    input.p2_coin = !GETBIT(buf_mux_global, MUX4067_P2_COIN);

    input.test = !GETBIT(buf_mux_global, MUX4067_TEST);
    input.service = !GETBIT(buf_mux_global, MUX4067_SERVICE);
    input.clear = !GETBIT(buf_mux_global, MUX4067_CLEAR);

    if (get_config()->input_mode == INPUT_MODE_LXIO) {
        for (int i = 0; i < MUX_COUNT; i++) {
            // logic is negative
            input_mux[i].p1_ul = !GETBIT(mux4067_vals_db[i], MUX4067_P1_UPLEFT);
            input_mux[i].p1_ur = !GETBIT(mux4067_vals_db[i], MUX4067_P1_UPRIGHT);
            input_mux[i].p1_cn = !GETBIT(mux4067_vals_db[i], MUX4067_P1_CENTER);
            input_mux[i].p1_dl = !GETBIT(mux4067_vals_db[i], MUX4067_P1_DOWNLEFT);
            input_mux[i].p1_dr = !GETBIT(mux4067_vals_db[i], MUX4067_P1_DOWNRIGHT);
            input_mux[i].p1_select = !GETBIT(mux4067_vals_db[i], MUX4067_JAMMA_W);
            input_mux[i].p1_menu_l = !GETBIT(mux4067_vals_db[i], MUX4067_JAMMA_X);
            input_mux[i].p1_menu_r = !GETBIT(mux4067_vals_db[i], MUX4067_JAMMA_Y);

            input_mux[i].p2_ul = !GETBIT(mux4067_vals_db[i], MUX4067_P2_UPLEFT);
            input_mux[i].p2_ur = !GETBIT(mux4067_vals_db[i], MUX4067_P2_UPRIGHT);
            input_mux[i].p2_cn = !GETBIT(mux4067_vals_db[i], MUX4067_P2_CENTER);
            input_mux[i].p2_dl = !GETBIT(mux4067_vals_db[i], MUX4067_P2_DOWNLEFT);
            input_mux[i].p2_dr = !GETBIT(mux4067_vals_db[i], MUX4067_P2_DOWNRIGHT);
            input_mux[i].p2_select = !GETBIT(mux4067_vals_db[i], MUX4067_P2_SELECT);
            input_mux[i].p2_menu_l = !GETBIT(mux4067_vals_db[i], MUX4067_P2_MENU_L);
            input_mux[i].p2_menu_r = !GETBIT(mux4067_vals_db[i], MUX4067_P2_MENU_R);

            input_mux[i].p1_coin = !GETBIT(mux4067_vals_db[i], MUX4067_P1_COIN);
            input_mux[i].p2_coin = !GETBIT(mux4067_vals_db[i], MUX4067_P2_COIN);

            input_mux[i].test = !GETBIT(mux4067_vals_db[i], MUX4067_TEST);
            input_mux[i].service = !GETBIT(mux4067_vals_db[i], MUX4067_SERVICE);
            input_mux[i].clear = !GETBIT(mux4067_vals_db[i], MUX4067_CLEAR);
        }
    }
}

void input_task() {
    uint32_t current_ts = board_millis();

    mux4067_update(lights.p1_mux, lights.p2_mux);
    mux4067_debounce();

    update_input_mux();

    uint32_t merged = mux4067_merged_debounced();

    // read extra unused I/O for supported modes
    bool q = GETBIT(merged, MUX4067_JAMMA_17);
    if (q && !last_q) {
        q_toggle = !q_toggle;
    }

    jamma_w = GETBIT(merged, MUX4067_JAMMA_W);
    jamma_x = GETBIT(merged, MUX4067_JAMMA_X);
    jamma_y = GETBIT(merged, MUX4067_JAMMA_Y);
    jamma_z = GETBIT(merged, MUX4067_JAMMA_Z);

    if (config_mode) {
        // Toggle input mode.
        if ((!input.p1_dl && last_input.p1_dl) || (!input.p2_dl && last_input.p2_dl)) {
            if (config_tmp.input_mode > 0)
                config_tmp.input_mode--;
        } else if ((!input.p1_dr && last_input.p1_dr) || (!input.p2_dr && last_input.p2_dr)) {
            if (config_tmp.input_mode < INPUT_MODE_COUNT - 1)
                config_tmp.input_mode++;
        } else if (!input.test && last_input.test) {
            config_tmp.input_mode = (config_tmp.input_mode + 1) % INPUT_MODE_COUNT;
        }

        // Toggle swapping of 1P and 2P lights for ITG dedicabs (1P Up + 2P Up / P1 UL + P2 UL).
        if ((!input.p1_ul && !input.p2_ul) && (last_input.p1_ul || last_input.p2_ul)) {
            config_tmp.swap_pad_lights = config_tmp.swap_pad_lights > 0 ? 0 : 1;
            last_swap_toggle_ts = current_ts;
            swap_sweep_active = true;
        }

        // Toggle reactive marquee lights in direct_lights modes (1P Down + 2P Down / P1 UR + P2 UR).
        if ((!input.p1_ur && !input.p2_ur) && (last_input.p1_ur || last_input.p2_ur)) {
            config_tmp.direct_marquee_lights = config_tmp.direct_marquee_lights > 0 ? 0 : 1;
            last_marquee_toggle_ts = current_ts;
            marquee_anim_active = true;
        }
    }

    // keep track of last time service button was held down
    // also don't do this if test is also pressed down
    if (last_input.service && !input.service && input.test) {
        last_service_ts = current_ts;
        config_switched = true;
    }
    // if button held down long enough, enter or exit config mode
    if (config_switched && !input.service && current_ts - last_service_ts > SETTINGS_THRESHOLD && input.test) {
        if (!config_mode) {
            config_tmp = *get_config();
            swap_sweep_active = false;
            marquee_anim_active = false;
            config_mode = true;
        } else {
            config_mode = false;
            swap_sweep_active = false;
            marquee_anim_active = false;
            bool mode_changed = (config_tmp.input_mode != get_config()->input_mode);
            // save changes to flash memory
            write_config(&config_tmp);
            if (mode_changed) {
                // turn all outputs off before intentional reboot
                uint32_t all_off = 0;
                lights_send(&all_off);
                // trigger intentional reboot (clears watchdog scratch magic so it is not flagged as a hang)
                watchdog_reboot(0, 0, 1);
                while(1);
            }
        }
        config_switched = false;
        // use config_switched to make sure that when we enter config_mode
        // we don't instantly exit it (requiring another button press to switch config_mode)
    }

    // enter usb bootloader mode (be careful using in production!)
    if ((config_mode || ALWAYS_BOOTLOADER) && !input.p2_ul && !input.p2_ur && !input.p2_dr) {
        // Disable watchdog before entering BOOTSEL so it does not reset out of USB bootloader
        watchdog_disable();
        uint32_t all_off = 0;
        lights_send(&all_off);
        reset_usb_boot(0, 0);
    }

    last_input = input;
    last_q = q;
}

void config_mode_led_update(uint32_t* buf) {
    uint32_t time = board_millis();
    uint8_t blink_count = (time / SERVICE_BLINK_INTERVAL) % (config_tmp.input_mode + 2);
    // blink for BLINK_LENGTH every BLINK_INTERVAL ms for (config_tmp.input_mode + 1) times on the cab,
    // then leave an empty spot at the end to separate the next blinking cycle
    bool pad_state = (time % SERVICE_BLINK_INTERVAL <= SERVICE_BLINK_LENGTH);
    bool state = (blink_count <= config_tmp.input_mode) && pad_state;

    SETORCLRBIT(*buf, LATCH_JAMMA_LED, state);

    if (swap_sweep_active && (time - last_swap_toggle_ts < 600)) {
        // Sweep across the 8 ITG pad panels in order: 1P (Left, Down, Up, Right) -> 2P (Left, Down, Up, Right)
        static const uint8_t p1_ldur[4] = { LATCH_P1L_CENTER, LATCH_P1L_UPRIGHT, LATCH_P1L_UPLEFT, LATCH_P1L_DOWNLEFT };
        static const uint8_t p2_ldur[4] = { LATCH_P2L_CENTER, LATCH_P2L_UPRIGHT, LATCH_P2L_UPLEFT, LATCH_P2L_DOWNLEFT };
        uint32_t step = (time - last_swap_toggle_ts) / 75;
        bool second_pad = (step >= 4);
        const uint8_t* pad = (second_pad ^ (config_tmp.swap_pad_lights != 0)) ? p2_ldur : p1_ldur;
        CLRBIT(*buf, LATCH_P1L_DOWNLEFT);
        CLRBIT(*buf, LATCH_P2L_DOWNLEFT);
        SETBIT(*buf, pad[step % 4]);
    } else {
        swap_sweep_active = false;
        SETORCLRBIT(*buf, LATCH_P1L_UPLEFT, pad_state && (config_tmp.input_mode & 0b100));
        SETORCLRBIT(*buf, LATCH_P1L_CENTER, pad_state && (config_tmp.input_mode & 0b10));
        SETORCLRBIT(*buf, LATCH_P1L_UPRIGHT, pad_state && (config_tmp.input_mode & 0b1));

        SETORCLRBIT(*buf, LATCH_P2L_UPLEFT, pad_state && (config_tmp.input_mode & 0b100));
        SETORCLRBIT(*buf, LATCH_P2L_CENTER, pad_state && (config_tmp.input_mode & 0b10));
        SETORCLRBIT(*buf, LATCH_P2L_UPRIGHT, pad_state && (config_tmp.input_mode & 0b1));
    }

    if (marquee_anim_active && (time - last_marquee_toggle_ts < 600u)) {
        // 600 ms confirmation on MARQ1..4: fill (1->4) when enabled, drain (4->0) when disabled
        static const uint8_t marq_order[4] = {
            LATCH_CABL_MARQ1, LATCH_CABL_MARQ2, LATCH_CABL_MARQ3, LATCH_CABL_MARQ4
        };
        uint32_t elapsed = time - last_marquee_toggle_ts;
        uint32_t lit_count = config_tmp.direct_marquee_lights
            ? ((elapsed / 150u) + 1u)
            : (4u - (elapsed / 120u));
        for (uint32_t k = 0; k < 4u; k++) {
            SETORCLRBIT(*buf, marq_order[k], k < lit_count);
        }
    } else {
        marquee_anim_active = false;
        SETORCLRBIT(*buf, LATCH_CABL_MARQ1, state && (config_tmp.input_mode & 0b100));
        SETORCLRBIT(*buf, LATCH_CABL_MARQ2, state && (config_tmp.input_mode & 0b10));
        SETORCLRBIT(*buf, LATCH_CABL_MARQ3, state && (config_tmp.input_mode & 0b1));
    }
}

void lights_task() {
    if (auto_mux || config_mode) {
        current_mux = (current_mux + 1) % 4;
        lights.p1_mux = current_mux;
        lights.p2_mux = current_mux;
    }

    #ifdef ENABLE_WS2812_SUPPORT
    ws2812_lock_mtx();
    #endif

    uint32_t buf = 0;

    if (config_mode) {
        // force direct_lights behavior
        uint32_t in_buf = mux4067_merged_debounced();
        
        SETORCLRBIT(buf, LATCH_P1L_DOWNLEFT, GETBIT(in_buf, MUX4067_P1_DOWNLEFT));
        SETORCLRBIT(buf, LATCH_P1L_DOWNRIGHT, GETBIT(in_buf, MUX4067_P1_DOWNRIGHT));

        SETORCLRBIT(buf, LATCH_P2L_DOWNLEFT, GETBIT(in_buf, MUX4067_P2_DOWNLEFT));
        SETORCLRBIT(buf, LATCH_P2L_DOWNRIGHT, GETBIT(in_buf, MUX4067_P2_DOWNRIGHT));

        SETORCLRBIT(buf, LATCH_P1_S0, lights.p1_mux & 0b1);
        SETORCLRBIT(buf, LATCH_P1_S1, lights.p1_mux & 0b10);
        SETORCLRBIT(buf, LATCH_P2_S0, lights.p2_mux & 0b1);
        SETORCLRBIT(buf, LATCH_P2_S1, lights.p2_mux & 0b10);

        SETBIT(buf, LATCH_CABL_MARQ4);
        SETBIT(buf, LATCH_CABL_NEON);

        SETBIT(buf, LATCH_ALWAYS_ON);

        config_mode_led_update(&buf);
        
    } else if (factory_test_mode) {
        buf = mux4067_merged(mux4067_vals_db);
    } else if (get_config()->input_mode == INPUT_MODE_SERIAL) {
        buf = serial_lights_buf;
    } else if (direct_lights) {  // technically it could be direct_lights && !merge_mux
        uint32_t in_buf = mux4067_merged_debounced();

        if (get_config()->swap_pad_lights && get_config()->input_mode != INPUT_MODE_PIUIO) {
            SETORCLRBIT(buf, LATCH_P1L_UPLEFT, GETBIT(in_buf, MUX4067_P2_UPLEFT));
            SETORCLRBIT(buf, LATCH_P1L_UPRIGHT, GETBIT(in_buf, MUX4067_P2_UPRIGHT));
            SETORCLRBIT(buf, LATCH_P1L_CENTER, GETBIT(in_buf, MUX4067_P2_CENTER));
            SETORCLRBIT(buf, LATCH_P1L_DOWNLEFT, GETBIT(in_buf, MUX4067_P2_DOWNLEFT));
            SETORCLRBIT(buf, LATCH_P1L_DOWNRIGHT, GETBIT(in_buf, MUX4067_P2_DOWNRIGHT));

            SETORCLRBIT(buf, LATCH_P2L_UPLEFT, GETBIT(in_buf, MUX4067_P1_UPLEFT));
            SETORCLRBIT(buf, LATCH_P2L_UPRIGHT, GETBIT(in_buf, MUX4067_P1_UPRIGHT));
            SETORCLRBIT(buf, LATCH_P2L_CENTER, GETBIT(in_buf, MUX4067_P1_CENTER));
            SETORCLRBIT(buf, LATCH_P2L_DOWNLEFT, GETBIT(in_buf, MUX4067_P1_DOWNLEFT));
            SETORCLRBIT(buf, LATCH_P2L_DOWNRIGHT, GETBIT(in_buf, MUX4067_P1_DOWNRIGHT));
        } else {
            SETORCLRBIT(buf, LATCH_P1L_UPLEFT, GETBIT(in_buf, MUX4067_P1_UPLEFT));
            SETORCLRBIT(buf, LATCH_P1L_UPRIGHT, GETBIT(in_buf, MUX4067_P1_UPRIGHT));
            SETORCLRBIT(buf, LATCH_P1L_CENTER, GETBIT(in_buf, MUX4067_P1_CENTER));
            SETORCLRBIT(buf, LATCH_P1L_DOWNLEFT, GETBIT(in_buf, MUX4067_P1_DOWNLEFT));
            SETORCLRBIT(buf, LATCH_P1L_DOWNRIGHT, GETBIT(in_buf, MUX4067_P1_DOWNRIGHT));

            SETORCLRBIT(buf, LATCH_P2L_UPLEFT, GETBIT(in_buf, MUX4067_P2_UPLEFT));
            SETORCLRBIT(buf, LATCH_P2L_UPRIGHT, GETBIT(in_buf, MUX4067_P2_UPRIGHT));
            SETORCLRBIT(buf, LATCH_P2L_CENTER, GETBIT(in_buf, MUX4067_P2_CENTER));
            SETORCLRBIT(buf, LATCH_P2L_DOWNLEFT, GETBIT(in_buf, MUX4067_P2_DOWNLEFT));
            SETORCLRBIT(buf, LATCH_P2L_DOWNRIGHT, GETBIT(in_buf, MUX4067_P2_DOWNRIGHT));
        }

        SETORCLRBIT(buf, LATCH_P1_S0, lights.p1_mux & 0b1);
        SETORCLRBIT(buf, LATCH_P1_S1, lights.p1_mux & 0b10);
        SETORCLRBIT(buf, LATCH_P2_S0, lights.p2_mux & 0b1);
        SETORCLRBIT(buf, LATCH_P2_S1, lights.p2_mux & 0b10);
        
        if (get_config()->direct_marquee_lights) {
            SETORCLRBIT(buf, LATCH_CABL_MARQ1, GETBIT(in_buf, MUX4067_P1_CENTER)   || GETBIT(in_buf, MUX4067_P2_CENTER));
            SETORCLRBIT(buf, LATCH_CABL_MARQ2, GETBIT(in_buf, MUX4067_P1_UPRIGHT)  || GETBIT(in_buf, MUX4067_P2_UPRIGHT));
            SETORCLRBIT(buf, LATCH_CABL_MARQ3, GETBIT(in_buf, MUX4067_P1_UPLEFT)   || GETBIT(in_buf, MUX4067_P2_UPLEFT));
            SETORCLRBIT(buf, LATCH_CABL_MARQ4, GETBIT(in_buf, MUX4067_P1_DOWNLEFT) || GETBIT(in_buf, MUX4067_P2_DOWNLEFT));
        } else {
            SETORCLRBIT(buf, LATCH_CABL_MARQ1, lights.l1_halo);
            SETORCLRBIT(buf, LATCH_CABL_MARQ2, lights.l2_halo);
            SETORCLRBIT(buf, LATCH_CABL_MARQ3, lights.r1_halo);
            SETORCLRBIT(buf, LATCH_CABL_MARQ4, lights.r2_halo);
        }
        SETORCLRBIT(buf, LATCH_CABL_NEON, lights.bass_light);

        SETBIT(buf, LATCH_ALWAYS_ON);
        SETORCLRBIT(buf, LATCH_COIN_COUNTER, lights.coin_pulse);
        SETBIT(buf, LATCH_JAMMA_LED);
    } else {
        if (get_config()->swap_pad_lights && get_config()->input_mode != INPUT_MODE_PIUIO) {
            SETORCLRBIT(buf, LATCH_P1L_UPLEFT, lights.p2_ul_light);
            SETORCLRBIT(buf, LATCH_P1L_UPRIGHT, lights.p2_ur_light);
            SETORCLRBIT(buf, LATCH_P1L_CENTER, lights.p2_cn_light);
            SETORCLRBIT(buf, LATCH_P1L_DOWNLEFT, lights.p2_dl_light);
            SETORCLRBIT(buf, LATCH_P1L_DOWNRIGHT, lights.p2_dr_light);

            SETORCLRBIT(buf, LATCH_P2L_UPLEFT, lights.p1_ul_light);
            SETORCLRBIT(buf, LATCH_P2L_UPRIGHT, lights.p1_ur_light);
            SETORCLRBIT(buf, LATCH_P2L_CENTER, lights.p1_cn_light);
            SETORCLRBIT(buf, LATCH_P2L_DOWNLEFT, lights.p1_dl_light);
            SETORCLRBIT(buf, LATCH_P2L_DOWNRIGHT, lights.p1_dr_light);
        } else {
            SETORCLRBIT(buf, LATCH_P1L_UPLEFT, lights.p1_ul_light);
            SETORCLRBIT(buf, LATCH_P1L_UPRIGHT, lights.p1_ur_light);
            SETORCLRBIT(buf, LATCH_P1L_CENTER, lights.p1_cn_light);
            SETORCLRBIT(buf, LATCH_P1L_DOWNLEFT, lights.p1_dl_light);
            SETORCLRBIT(buf, LATCH_P1L_DOWNRIGHT, lights.p1_dr_light);

            SETORCLRBIT(buf, LATCH_P2L_UPLEFT, lights.p2_ul_light);
            SETORCLRBIT(buf, LATCH_P2L_UPRIGHT, lights.p2_ur_light);
            SETORCLRBIT(buf, LATCH_P2L_CENTER, lights.p2_cn_light);
            SETORCLRBIT(buf, LATCH_P2L_DOWNLEFT, lights.p2_dl_light);
            SETORCLRBIT(buf, LATCH_P2L_DOWNRIGHT, lights.p2_dr_light);
        }

        SETORCLRBIT(buf, LATCH_P1_S0, lights.p1_mux & 0b1);
        SETORCLRBIT(buf, LATCH_P1_S1, lights.p1_mux & 0b10);
        SETORCLRBIT(buf, LATCH_P2_S0, lights.p2_mux & 0b1);
        SETORCLRBIT(buf, LATCH_P2_S1, lights.p2_mux & 0b10);

        SETORCLRBIT(buf, LATCH_CABL_MARQ1, lights.l1_halo);
        SETORCLRBIT(buf, LATCH_CABL_MARQ2, lights.l2_halo);
        SETORCLRBIT(buf, LATCH_CABL_MARQ3, lights.r1_halo);
        SETORCLRBIT(buf, LATCH_CABL_MARQ4, lights.r2_halo);
        SETORCLRBIT(buf, LATCH_CABL_NEON, lights.bass_light);

        SETBIT(buf, LATCH_ALWAYS_ON);
        SETORCLRBIT(buf, LATCH_COIN_COUNTER, lights.coin_pulse);
        SETBIT(buf, LATCH_JAMMA_LED);
    }

    // Allow on-demand pad orientation sweep via USB control even outside config_mode
    if (!config_mode && swap_sweep_active) {
        uint32_t time = board_millis();
        if (time - last_swap_toggle_ts < 600u) {
            static const uint8_t p1_ldur[4] = { LATCH_P1L_CENTER, LATCH_P1L_UPRIGHT, LATCH_P1L_UPLEFT, LATCH_P1L_DOWNLEFT };
            static const uint8_t p2_ldur[4] = { LATCH_P2L_CENTER, LATCH_P2L_UPRIGHT, LATCH_P2L_UPLEFT, LATCH_P2L_DOWNLEFT };
            uint32_t step = (time - last_swap_toggle_ts) / 75u;
            bool second_pad = (step >= 4u);
            const uint8_t* pad = (second_pad ^ (get_config()->swap_pad_lights != 0)) ? p2_ldur : p1_ldur;
            for (int k = 0; k < 4; k++) {
                CLRBIT(buf, p1_ldur[k]);
                CLRBIT(buf, p2_ldur[k]);
            }
            SETBIT(buf, pad[step % 4u]);
        } else {
            swap_sweep_active = false;
        }
    }

    // Safety guard: never allow LATCH_COIN_COUNTER to stay energized longer than COIN_COUNTER_MAX_ON_MS
    static bool coin_counter_active = false;
    static uint32_t coin_counter_start_ms = 0;
    if (GETBIT(buf, LATCH_COIN_COUNTER)) {
        uint32_t now_ms = board_millis();
        if (!coin_counter_active) {
            coin_counter_active = true;
            coin_counter_start_ms = now_ms;
        } else if ((now_ms - coin_counter_start_ms) >= COIN_COUNTER_MAX_ON_MS) {
            CLRBIT(buf, LATCH_COIN_COUNTER);
            coin_guard_tripped = true;
        }
    } else {
        coin_counter_active = false;
    }

    lights_send(&buf);
    

    #ifdef ENABLE_WS2812_SUPPORT
    ws2812_unlock_mtx();
    #endif
}

void receive_report(uint8_t *buffer) {
    if (get_config()->input_mode == INPUT_MODE_XINPUT) {
        receive_xinput_report();
        memcpy(buffer, xinput_out_buffer, XINPUT_OUT_SIZE);
    }
}

void send_report(void *report, uint16_t report_size) {
    static uint8_t previous_report[CFG_TUD_ENDPOINT0_SIZE] = { };

    if (report_size == 0 || report == NULL || report_size > sizeof(previous_report))
        return;

    if (tud_suspended())
        tud_remote_wakeup();

    if (force_send_report || memcmp(previous_report, report, report_size) != 0 || ((get_config()->input_mode == INPUT_MODE_LXIO) && LXIO_ALWAYS_SEND_REPORT)) {
        bool sent = false;
        switch (get_config()->input_mode) {
            case INPUT_MODE_XINPUT:
                sent = send_xinput_report(report, report_size);
                break;

            default:
                if (tud_hid_ready())
                    sent = tud_hid_report(0, report, report_size);
                break;
        }

        if (sent) {
            memcpy(previous_report, report, report_size);
            force_send_report = false;
        }
    }
}

// returns size, sets pointer to report pointer
// we need double pointers to ensure that we change the address of void*
// and that this change persists outside this function
uint16_t get_report_for_input(void** report, struct inputArray* in, struct inputArray* in_mux) {
    switch (get_config()->input_mode) {
        case INPUT_MODE_GAMEPAD:
            return hid_get_report((HIDReport**)report, in);

        case INPUT_MODE_LXIO:
            return lxio_get_report((uint8_t**)report, in, in_mux);

        case INPUT_MODE_KEYBOARD:
            return keyboard_get_report((KeyboardReport**)report, in);

        case INPUT_MODE_XINPUT:
            return xinput_get_report((XInputReport**)report, in);

        case INPUT_MODE_SWITCH:
            return switch_get_report((SwitchReport**)report, in, q_toggle, jamma_w, jamma_x, jamma_y, jamma_z);

        case INPUT_MODE_GAMECUBE:
            return gamecube_get_report((GameCubeReport**)report, in, &last_input, q_toggle, jamma_w, jamma_x, jamma_y, jamma_z);

        default:
            return 0;
    }
}

uint16_t get_report(void** report) {
    return get_report_for_input(report, &input, input_mux);
}

void hid_task() {
    if (get_config()->input_mode == INPUT_MODE_PIUIO)
        return;

    if (config_mode) {
        // Send an all-released report so the held SERVICE button does not stay stuck on the host
        if (get_config()->input_mode != INPUT_MODE_SERIAL) {
            static struct inputArray off_input = {
                .data = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}
            };
            static struct inputArray off_mux[MUX_COUNT];
            static bool off_mux_init = false;
            if (!off_mux_init) {
                memset(off_mux, 0xFF, sizeof(off_mux));
                off_mux_init = true;
            }
            void* report = NULL;
            uint16_t size = get_report_for_input(&report, &off_input, off_mux);
            send_report(report, size);
        }
        return;
    }

    // move to cdc_task
    if (get_config()->input_mode == INPUT_MODE_SERIAL) {
        if (tud_cdc_n_available(ITF_NUM_CDC_0)) {
            char buf[64] = {0};
            uint32_t count = tud_cdc_n_read(ITF_NUM_CDC_0, buf, sizeof(buf) - 1);

            if (count > 0) {
                int bit = atoi(buf);
                if (bit >= 0 && bit < 32) {
                    SETORCLRBIT(serial_lights_buf, (uint32_t)bit, !GETBIT(serial_lights_buf, (uint32_t)bit));
                }
            }
        }

        if (tud_cdc_n_connected(ITF_NUM_CDC_0)) {
            uint32_t merged = mux4067_merged_debounced();
            for (int i = 31; i >= 0; i--) {
                tud_cdc_n_write_char(ITF_NUM_CDC_0, '0' + ((merged >> i) & 1));
                if (i % 8 == 0) {
                    tud_cdc_n_write_char(ITF_NUM_CDC_0, ',');
                }
            }
            tud_cdc_n_write_char(ITF_NUM_CDC_0, '\n');
            tud_cdc_n_write_flush(ITF_NUM_CDC_0);
        }
        return;
    }

    // USB FEATURES : Send/Get USB Features (including Player LEDs on X-Input)
    void* report = NULL;
    uint16_t size = get_report(&report);
    send_report(report, size);
    receive_report(hid_rx_buf);
}

void init() {
    switch (get_config()->input_mode) {
        case INPUT_MODE_PIUIO:
            direct_lights = false;
            auto_mux = false;
            merge_mux = MERGE_MUX_PIUIO;
            break;

        case INPUT_MODE_GAMEPAD:
            direct_lights = true;
            auto_mux = true;
            merge_mux = true;
            break;

        case INPUT_MODE_LXIO:
            direct_lights = false;
            auto_mux = true;
            merge_mux = false;
            break;

        case INPUT_MODE_KEYBOARD:
            direct_lights = true;
            auto_mux = true;
            merge_mux = true;
            break;

        case INPUT_MODE_XINPUT:
            direct_lights = true;
            auto_mux = true;
            merge_mux = true;
            break;

        case INPUT_MODE_SWITCH:
            direct_lights = true;
            auto_mux = true;
            merge_mux = true;
            break;

        case INPUT_MODE_GAMECUBE:
            direct_lights = true;
            auto_mux = true;
            merge_mux = true;
            break;

        case INPUT_MODE_SERIAL:
            direct_lights = true;
            auto_mux = true;
            merge_mux = true;
            break;
    }

    #ifdef BENCHMARK
    gpio_init(BENCHMARK_PIN_1);
    gpio_init(BENCHMARK_PIN_2);
    gpio_init(BENCHMARK_PIN_3);
    gpio_init(BENCHMARK_PIN_4);

    gpio_set_dir(BENCHMARK_PIN_1, true);  // set benchmark pin as output
    gpio_set_dir(BENCHMARK_PIN_2, true);  // set benchmark pin as output
    gpio_set_dir(BENCHMARK_PIN_3, true);  // set benchmark pin as output
    gpio_set_dir(BENCHMARK_PIN_4, true);  // set benchmark pin as output
    #endif
}

int main() {
    board_init();

    // multicore_launch_core1(core1_entry);

    // Init WS2812B
    #ifdef ENABLE_WS2812_SUPPORT
    ws2812_init(&lights);
    #endif

    // this is a delay added in case any components are not ready to start yet
    sleep_ms(100);

    mux4067_init();
    lights_init();

    init();

    // this is a delay added in case USB is not ready to start yet
    sleep_ms(100);

    tusb_init();

    watchdog_reboot_flag = watchdog_enable_caused_reboot();
    watchdog_enable(WATCHDOG_TIMEOUT_MS, 1);
    stats_epoch_ms = board_millis();

    #ifdef BENCHMARK
    uint8_t loop_toggle = 0x00;
    #endif

    // Main loop
    while (true) {
        watchdog_update();
        uint32_t loop_start_us = time_us_32();

        #ifdef BENCHMARK
        // every loop, toggle the benchmark pin
        // we can then monitor the time each loop takes using an oscilloscope
        loop_toggle ^= 0x01;
        gpio_put(BENCHMARK_PIN_1, loop_toggle);
        #endif

        tud_task(); // tinyusb device task

        brokeio_control_actions_t ctl_actions;
        usb_control_process_pending(&ctl_actions);
        if (ctl_actions.reset_stats) {
            mux4067_reset_telemetry();
            min_loop_us = UINT32_MAX;
            max_loop_us = 0;
            usb_reset_count = 0;
            stats_epoch_ms = board_millis();
        }
        if (ctl_actions.trigger_sweep) {
            last_swap_toggle_ts = board_millis();
            swap_sweep_active = true;
        }
        if (ctl_actions.set_direct_lights) {
            if (ctl_actions.direct_lights_val) {
                memset(lights.data, 0, sizeof(lights.data));
            }
            direct_lights = ctl_actions.direct_lights_val;
        }
        if (ctl_actions.reboot_bootsel) {
            watchdog_disable();
            uint32_t all_off = 0;
            lights_send(&all_off);
            reset_usb_boot(0, 0);
        }
        if (ctl_actions.reboot_normal) {
            uint32_t all_off = 0;
            lights_send(&all_off);
            watchdog_reboot(0, 0, 1);
            while (1);
        }

        lights_task();  // update mux before reading in input
        input_task();

        hid_task();

        // uart_task();
        last_loop_us = time_us_32() - loop_start_us;
        if (!ctl_actions.flash_written) {
            if (last_loop_us < min_loop_us) min_loop_us = last_loop_us;
            if (last_loop_us > max_loop_us) max_loop_us = last_loop_us;
        }
    }

    return 0;
}


// ------------ tinyusb callbacks ------------

static void reset_host_lights() {
    memset(lights.data, 0, sizeof(lights.data));
    uint8_t mode = get_config()->input_mode;
    if (mode != INPUT_MODE_PIUIO && mode != INPUT_MODE_LXIO) {
        direct_lights = true;
    }
}

void tud_mount_cb(void) {
    force_send_report = true;
    if (usb_mounted_once) {
        if (usb_reset_count != UINT8_MAX) {
            usb_reset_count++;
        }
    } else {
        usb_mounted_once = true;
    }
}

void tud_umount_cb(void) {
    reset_host_lights();
}

void tud_suspend_cb(bool remote_wakeup_en) {
    (void)remote_wakeup_en;
    reset_host_lights();
}

void tud_resume_cb(void) {
    force_send_report = true;
}

const usbd_class_driver_t *usbd_app_driver_get_cb(uint8_t *driver_count)
{
    // only switch the driver when we are using xinput; otherwise, use defaults and do nothing

    if (get_config()->input_mode == INPUT_MODE_XINPUT) {
        *driver_count = 1;
        return &xinput_driver;
    }

    *driver_count = 0;
    return NULL;
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const * request) {
    // nothing to with DATA & ACK stage
    if (get_config()->input_mode == INPUT_MODE_PIUIO) {
        
        #ifdef BENCHMARK
        static uint8_t loop_toggle_out = 0x00;
        static uint8_t loop_toggle_in = 0x00;
        #endif

        // Request 0xAE = IO Time
        if (request->bRequest == 0xAE) {
            switch (request->bmRequestType_bit.direction) {
                case TUSB_DIR_OUT:  // lights

                    #ifdef BENCHMARK
                    if (stage == CONTROL_STAGE_SETUP) {
                        loop_toggle_out ^= 0x01;
                        gpio_put(BENCHMARK_PIN_2, loop_toggle_out);
                    }
                    #endif

                    if (config_mode)
                        return false;
                    if (stage == CONTROL_STAGE_SETUP)
                        return tud_control_xfer(rhport, request, (void *)&temp_lights.data, sizeof(temp_lights.data));
                    if (stage == CONTROL_STAGE_DATA) {
                        memcpy(&lights.data, &temp_lights.data, sizeof(temp_lights.data));
                        return true;
                    }
                    if (stage == CONTROL_STAGE_ACK)
                        return true;
                    return false;

                case TUSB_DIR_IN:  // input

                    #ifdef BENCHMARK
                    if (stage == CONTROL_STAGE_SETUP) {
                        loop_toggle_in ^= 0x01;
                        gpio_put(BENCHMARK_PIN_3, loop_toggle_in);
                    }
                    #endif

                    if (stage == CONTROL_STAGE_SETUP) {
                        // if in config mode, make sure that we turn all inputs off or inputs will get stuck!
                        if (config_mode)
                            return tud_control_xfer(rhport, request, (void *)all_inputs_off, sizeof(input.data));
                        return tud_control_xfer(rhport, request, (void *)&input.data, sizeof(input.data));
                    }
                    if (stage == CONTROL_STAGE_DATA || stage == CONTROL_STAGE_ACK)
                        return true;
                default:
                    return false;
            }
        }

        return false;
    }

    return false;
}

uint16_t tud_hid_get_report_cb(uint8_t itf, uint8_t report_id, hid_report_type_t report_type, uint8_t *buffer, uint16_t reqlen)
{
    (void)itf;
    (void)report_id;

    if (report_type == HID_REPORT_TYPE_FEATURE && get_config()->input_mode == INPUT_MODE_GAMEPAD) {
        uint8_t status_flags = 0;
        if (direct_lights)        status_flags |= BROKEIO_STATUS_DIRECT_LIGHTS;
        if (watchdog_reboot_flag) status_flags |= BROKEIO_STATUS_WATCHDOG_REBOOT;
        if (config_mode)          status_flags |= BROKEIO_STATUS_CONFIG_MODE;
        if (coin_guard_tripped)   status_flags |= BROKEIO_STATUS_COIN_GUARD;
        brokeio_runtime_stats_t rt_stats = {
            .status_flags = status_flags,
            .usb_reset_count = usb_reset_count,
            .loop_us = last_loop_us,
            .min_loop_us = min_loop_us,
            .max_loop_us = max_loop_us,
            .stats_epoch_ms = stats_epoch_ms,
        };
        return usb_control_get_report(buffer, reqlen, &rt_stats);
    }
    if (config_mode || get_config()->input_mode == INPUT_MODE_PIUIO) return 0;

    void* report = NULL;
    uint16_t size = get_report(&report);

    if (size == 0 || report == NULL)
        return 0;

    if (size > reqlen)
        size = reqlen;

    memcpy(buffer, report, size);

    return size;
}

// set_report needed here for HID lights, LXIO, and control feature reports
void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t const* buffer, uint16_t bufsize) {
    (void) instance;
    (void) report_id;

    if (report_type == HID_REPORT_TYPE_FEATURE && get_config()->input_mode == INPUT_MODE_GAMEPAD) {
        usb_control_handle_set(buffer, bufsize);
        return;
    }

    if (!config_mode) {
        if (get_config()->input_mode == INPUT_MODE_LXIO) {
            // if (report_type == HID_REPORT_TYPE_OUTPUT) {
            // do not consider the report type at all! tinyusb ignores it and sets it to HID_REPORT_TYPE_INVALID (0)
            // also note that no report ID is specified in the LXIO's device descriptor
            lxio_set_report(buffer, bufsize, &lights);
        } else if (get_config()->input_mode == INPUT_MODE_GAMECUBE) {
            // rumble
        } else if (get_config()->input_mode == INPUT_MODE_GAMEPAD && report_type != HID_REPORT_TYPE_FEATURE) {
            if (hid_set_report(buffer, bufsize, &lights)) {
                direct_lights = false;
            }
        }
    }
}