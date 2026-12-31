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

#define BROKEIO_FLASH_SAVE_DELAY_MS 10u
#define BROKEIO_REBOOT_DELAY_MS     25u
#define BROKEIO_PAGE_TIMEOUT_MS     250u

static bool pending_save_flash = false;
static uint32_t pending_save_flash_ts = 0;
static mutable_config_t pending_flash_cfg;
static bool pending_trigger_sweep = false;
static bool pending_set_direct_lights = false;
static bool pending_direct_lights_val = false;
static bool pending_reset_stats = false;
static bool pending_reboot_normal = false;
static bool pending_reboot_bootsel = false;
static uint32_t pending_reboot_ts = 0;

static uint8_t pending_report_page = BROKEIO_STATS_PAGE_STATUS;
static uint32_t pending_report_page_ts = 0;

static uint16_t pack_stats_page(uint8_t* buffer, uint16_t reqlen, uint8_t page, const brokeio_runtime_stats_t* stats) {
    brokeio_stats_page_t report;
    memset(&report, 0, sizeof(report));

    report.magic[0] = 'B';
    report.magic[1] = 'K';
    report.magic[2] = 'S';
    report.magic[3] = 'T';
    report.proto_version = BROKEIO_CTL_PROTO_VERSION;
    report.page = page;
    report.usb_reset_count = stats->usb_reset_count;
    #if defined(IDC_FLIP_REV)
    report.flags = 1u;
    #else
    report.flags = 0u;
    #endif
    report.uptime_ms = board_millis();
    report.max_loop_us = stats->max_loop_us;
    report.min_loop_us = (stats->min_loop_us == UINT32_MAX) ? 0u : stats->min_loop_us;
    report.stats_epoch_ms = stats->stats_epoch_ms;

    const uint16_t (*src)[4] = NULL;
    switch (page) {
        case BROKEIO_STATS_PAGE_P1_HITS:
            src = mux4067_telemetry.p1_hits;
            break;
        case BROKEIO_STATS_PAGE_P2_HITS:
            src = mux4067_telemetry.p2_hits;
            break;
        case BROKEIO_STATS_PAGE_P1_GLITCHES:
            src = mux4067_telemetry.p1_glitches;
            break;
        case BROKEIO_STATS_PAGE_P2_GLITCHES:
            src = mux4067_telemetry.p2_glitches;
            break;
        default:
            break;
    }

    if (src != NULL) {
        for (uint8_t p = 0; p < BROKEIO_NUM_PAD_PANELS; p++) {
            for (uint8_t m = 0; m < 4; m++) {
                report.values[p * 4u + m] = src[p][m];
            }
        }
    }

    uint16_t copy_len = sizeof(report);
    if (copy_len > reqlen) {
        copy_len = reqlen;
    }
    memcpy(buffer, &report, copy_len);
    return copy_len;
}

uint16_t usb_control_get_report(uint8_t* buffer, uint16_t reqlen, const brokeio_runtime_stats_t* stats) {
    if (buffer == NULL || reqlen == 0 || stats == NULL) {
        return 0;
    }

    uint32_t now_ms = board_millis();
    if (pending_report_page != BROKEIO_STATS_PAGE_STATUS) {
        uint8_t page = pending_report_page;
        pending_report_page = BROKEIO_STATS_PAGE_STATUS;
        if ((now_ms - pending_report_page_ts) < BROKEIO_PAGE_TIMEOUT_MS) {
            return pack_stats_page(buffer, reqlen, page, stats);
        }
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

    uint8_t status_flags = stats->status_flags;
    #if defined(IDC_FLIP_REV)
    status_flags |= BROKEIO_STATUS_IDC_FLIP_REV;
    #endif
    report.status_flags = status_flags;
    report.direct_marquee_lights = cfg->direct_marquee_lights;

    for (int i = 0; i < 4; i++) {
        report.raw_mux[i] = mux4067_vals[i];
        report.db_mux[i] = mux4067_vals_db[i];
    }
    report.global_raw = mux4067_vals[MUX_GLOBAL];
    report.uptime_ms = now_ms;
    report.loop_us = stats->loop_us;
    report.max_loop_us = stats->max_loop_us;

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

    uint32_t now_ms = board_millis();
    uint8_t cmd = buffer[0];
    switch (cmd) {
        case BROKEIO_CMD_SET_CONFIG: {
            if (bufsize < 7) {
                return;
            }
            uint8_t flags = buffer[1];
            uint8_t new_mode = buffer[2];
            uint8_t new_swap = buffer[3];
            uint8_t new_press = buffer[4];
            uint8_t new_release = buffer[5];
            uint8_t new_direct_marquee = buffer[6];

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
            if (new_direct_marquee != 0xFFu && new_direct_marquee <= 1u) {
                next.direct_marquee_lights = new_direct_marquee;
            }

            bool mode_changed = (next.input_mode != prev_mode);

            // Apply RAM-safe fields immediately; defer mode change until reboot
            mutable_config_t ram_next = next;
            if (mode_changed) {
                // Keep active USB descriptors consistent until device resets
                ram_next.input_mode = prev_mode;
            }
            update_config_ram(&ram_next);

            bool should_reboot = ((flags & BROKEIO_CFG_FLAG_REBOOT_MODE) != 0u) && mode_changed;
            bool should_save = ((flags & BROKEIO_CFG_FLAG_SAVE_FLASH) != 0u) || should_reboot;

            if (should_save) {
                pending_flash_cfg = next;
                pending_save_flash = true;
                pending_save_flash_ts = now_ms;
            }
            if (should_reboot) {
                pending_reboot_normal = true;
                pending_reboot_ts = now_ms;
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

        case BROKEIO_CMD_SELECT_PAGE: {
            uint8_t page = buffer[1];
            if (page >= BROKEIO_STATS_PAGE_P1_HITS && page <= BROKEIO_STATS_PAGE_P2_GLITCHES) {
                pending_report_page = page;
                pending_report_page_ts = now_ms;
            } else {
                pending_report_page = BROKEIO_STATS_PAGE_STATUS;
            }
            break;
        }

        case BROKEIO_CMD_RESET_STATS:
            pending_reset_stats = true;
            break;

        case BROKEIO_CMD_REBOOT_NORMAL:
            pending_reboot_normal = true;
            pending_reboot_ts = now_ms;
            break;

        case BROKEIO_CMD_REBOOT_BOOTSEL:
            if (bufsize >= 5 &&
                buffer[1] == 'B' &&
                buffer[2] == 'O' &&
                buffer[3] == 'O' &&
                buffer[4] == 'T') {
                pending_reboot_bootsel = true;
                pending_reboot_ts = now_ms;
            }
            break;

        default:
            break;
    }
}

void usb_control_process_pending(brokeio_control_actions_t* actions) {
    memset(actions, 0, sizeof(*actions));
    uint32_t now_ms = board_millis();

    if (pending_reset_stats) {
        pending_reset_stats = false;
        actions->reset_stats = true;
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

    // Wait briefly so TinyUSB completes the control STATUS stage before disabling IRQs for flash write
    if (pending_save_flash) {
        if ((now_ms - pending_save_flash_ts) >= BROKEIO_FLASH_SAVE_DELAY_MS) {
            pending_save_flash = false;
            mutable_config_t to_save = pending_flash_cfg;
            uint8_t active_mode = get_config()->input_mode;
            write_config(&to_save);
            actions->flash_written = true;
            if (to_save.input_mode != active_mode) {
                // Keep active RAM input_mode aligned with currently enumerated USB descriptors until reboot
                to_save.input_mode = active_mode;
                update_config_ram(&to_save);
            }
            // Re-stamp reboot timer after flash write completes so tud_task() gets full settle window
            if (pending_reboot_normal || pending_reboot_bootsel) {
                pending_reboot_ts = board_millis();
            }
        }
        return;
    }

    // Give TinyUSB ~25 ms to finish ACKing the control transfer before resetting/detaching USB
    if (pending_reboot_bootsel && (now_ms - pending_reboot_ts >= BROKEIO_REBOOT_DELAY_MS)) {
        pending_reboot_bootsel = false;
        actions->reboot_bootsel = true;
    } else if (pending_reboot_normal && (now_ms - pending_reboot_ts >= BROKEIO_REBOOT_DELAY_MS)) {
        pending_reboot_normal = false;
        actions->reboot_normal = true;
    }
}
