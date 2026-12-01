/**********************************************************/
/*  SPDX-License-Identifier: MIT                          */
/*  SPDX-FileCopyrightText: Copyright (c) 2026 navaroli   */
/*  https://github.com/sugoku/piuio-pico-brokeIO          */
/**********************************************************/

#include "usb_control.h"

#include <string.h>
#include "bsp/board.h"
#include "input_mode.h"
#include "input_mux4067.h"

static bool pending_save_flash = false;
static mutable_config_t pending_flash_cfg;
static bool pending_trigger_sweep = false;
static bool pending_set_direct_lights = false;
static bool pending_direct_lights_val = false;
static bool pending_reboot_normal = false;
static bool pending_reboot_bootsel = false;
static uint32_t pending_reboot_ts = 0;

uint16_t usb_control_get_status(uint8_t* buffer, uint16_t reqlen, uint8_t status_flags, uint32_t loop_us) {
    if (buffer == NULL || reqlen == 0) {
        return 0;
    }

    brokeio_status_report_t report;
    memset(&report, 0, sizeof(report));

    const mutable_config_t* cfg = get_config();
    report.magic[0] = 'B';
    report.magic[1] = 'K';
    report.magic[2] = 'I';
    report.magic[3] = 'O';
    report.proto_version = BROKEIO_CTL_PROTO_VERSION;
    report.fw_major = BROKEIO_FW_VER_MAJOR;
    report.fw_minor = BROKEIO_FW_VER_MINOR;
    report.fw_patch = BROKEIO_FW_VER_PATCH;

    report.input_mode = cfg->input_mode;
    report.swap_pad_lights = cfg->swap_pad_lights;
    report.debounce_press_ms = cfg->debounce_press_ms;
    report.debounce_release_ms = cfg->debounce_release_ms;

    #if defined(IDC_FLIP_REV)
    status_flags |= BROKEIO_STATUS_IDC_FLIP_REV;
    #endif
    report.status_flags = status_flags;

    for (int i = 0; i < 4; i++) {
        report.raw_mux[i] = mux4067_vals[i];
        report.db_mux[i] = mux4067_vals_db[i];
    }
    report.global_raw = mux4067_vals[MUX_GLOBAL];
    report.uptime_ms = board_millis();
    report.loop_us = loop_us;

    uint16_t copy_len = sizeof(report);
    if (copy_len > reqlen) {
        copy_len = reqlen;
    }
    memcpy(buffer, &report, copy_len);
    return copy_len;
}

void usb_control_handle_set(const uint8_t* buffer, uint16_t bufsize) {
    if (buffer == NULL || bufsize < 2) {
        return;
    }

    uint8_t cmd = buffer[0];
    switch (cmd) {
        case BROKEIO_CMD_SET_CONFIG: {
            if (bufsize < 6) {
                return;
            }
            uint8_t flags = buffer[1];
            uint8_t new_mode = buffer[2];
            uint8_t new_swap = buffer[3];
            uint8_t new_press = buffer[4];
            uint8_t new_release = buffer[5];

            const mutable_config_t* cur = get_config();
            mutable_config_t next = *cur;
            uint8_t prev_mode = cur->input_mode;

            if (new_mode != 0xFFu && new_mode < INPUT_MODE_COUNT) {
                next.input_mode = new_mode;
            }
            if (new_swap != 0xFFu && new_swap <= 1u) {
                next.swap_pad_lights = new_swap;
            }
            if (new_press != 0xFFu && new_press <= MAX_DEBOUNCE_MS) {
                next.debounce_press_ms = new_press;
            }
            if (new_release != 0xFFu && new_release <= MAX_DEBOUNCE_MS) {
                next.debounce_release_ms = new_release;
            }

            // Apply RAM-safe fields immediately; defer mode change until reboot if requested
            mutable_config_t ram_next = next;
            if (ram_next.input_mode != prev_mode) {
                // Keep active USB descriptors consistent until device resets
                ram_next.input_mode = prev_mode;
            }
            update_config_ram(&ram_next);

            if (flags & BROKEIO_CFG_FLAG_SAVE_FLASH) {
                pending_flash_cfg = next;
                pending_save_flash = true;
            }
            if ((flags & BROKEIO_CFG_FLAG_REBOOT_MODE) && (next.input_mode != prev_mode)) {
                pending_reboot_normal = true;
                pending_reboot_ts = board_millis();
            }
            break;
        }

        case BROKEIO_CMD_TRIGGER_SWEEP:
            pending_trigger_sweep = true;
            break;

        case BROKEIO_CMD_SET_DIRECT_LIGHTS:
            pending_set_direct_lights = true;
            pending_direct_lights_val = (buffer[1] != 0);
            break;

        case BROKEIO_CMD_REBOOT_NORMAL:
            pending_reboot_normal = true;
            pending_reboot_ts = board_millis();
            break;

        case BROKEIO_CMD_REBOOT_BOOTSEL:
            if (bufsize >= 5 &&
                buffer[1] == 'B' &&
                buffer[2] == 'O' &&
                buffer[3] == 'O' &&
                buffer[4] == 'T') {
                pending_reboot_bootsel = true;
                pending_reboot_ts = board_millis();
            }
            break;

        default:
            break;
    }
}

void usb_control_process_pending(brokeio_control_actions_t* actions) {
    memset(actions, 0, sizeof(*actions));

    if (pending_save_flash) {
        pending_save_flash = false;
        mutable_config_t to_save = pending_flash_cfg;
        uint8_t active_mode = get_config()->input_mode;
        write_config(&to_save);
        if (!pending_reboot_normal && to_save.input_mode != active_mode) {
            // Keep active RAM input_mode aligned with currently enumerated USB descriptors
            to_save.input_mode = active_mode;
            update_config_ram(&to_save);
        }
    }

    if (pending_trigger_sweep) {
        pending_trigger_sweep = false;
        actions->trigger_sweep = true;
    }

    if (pending_set_direct_lights) {
        pending_set_direct_lights = false;
        actions->set_direct_lights = true;
        actions->direct_lights_val = pending_direct_lights_val;
    }

    // Give TinyUSB ~25 ms to finish ACKing the control transfer before resetting/detaching USB
    if (pending_reboot_bootsel && (board_millis() - pending_reboot_ts >= 25u)) {
        pending_reboot_bootsel = false;
        actions->reboot_bootsel = true;
    } else if (pending_reboot_normal && (board_millis() - pending_reboot_ts >= 25u)) {
        pending_reboot_normal = false;
        actions->reboot_normal = true;
    }
}
