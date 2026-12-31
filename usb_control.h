/**********************************************************/
/*  SPDX-License-Identifier: MIT                          */
/*  SPDX-FileCopyrightText: Copyright (c) 2026 navaroli   */
/*  https://github.com/sugoku/piuio-pico-brokeIO          */
/**********************************************************/

#ifndef _USB_CONTROL_H
#define _USB_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#define BROKEIO_CTL_REPORT_SIZE    64u
#define BROKEIO_CTL_PROTO_VERSION  1u
#define BROKEIO_FW_VER_MAJOR       2u
#define BROKEIO_FW_VER_MINOR       3u
#define BROKEIO_FW_VER_PATCH       0u

#define BROKEIO_BCD_DEVICE_LO      (((BROKEIO_FW_VER_MINOR & 0x0Fu) << 4) | (BROKEIO_FW_VER_PATCH & 0x0Fu))
#define BROKEIO_BCD_DEVICE_HI      (BROKEIO_FW_VER_MAJOR & 0x0Fu)

// Feature report command opcodes (byte 0 of SET_REPORT Feature payload)
#define BROKEIO_CMD_SET_CONFIG        0x01u
#define BROKEIO_CMD_TRIGGER_SWEEP     0x02u
#define BROKEIO_CMD_SET_DIRECT_LIGHTS 0x03u
#define BROKEIO_CMD_SELECT_PAGE       0x04u
#define BROKEIO_CMD_RESET_STATS       0x05u
#define BROKEIO_CMD_REBOOT_NORMAL     0xFEu
#define BROKEIO_CMD_REBOOT_BOOTSEL    0xFFu

// Telemetry page IDs for BROKEIO_CMD_SELECT_PAGE (byte 1)
#define BROKEIO_STATS_PAGE_STATUS      0u
#define BROKEIO_STATS_PAGE_P1_HITS     1u
#define BROKEIO_STATS_PAGE_P2_HITS     2u
#define BROKEIO_STATS_PAGE_P1_GLITCHES 3u
#define BROKEIO_STATS_PAGE_P2_GLITCHES 4u

// Flags for BROKEIO_CMD_SET_CONFIG (byte 1)
#define BROKEIO_CFG_FLAG_SAVE_FLASH   (1u << 0)
#define BROKEIO_CFG_FLAG_REBOOT_MODE  (1u << 1)

// Status flags (byte 12 of GET_REPORT Feature payload)
#define BROKEIO_STATUS_DIRECT_LIGHTS   (1u << 0)
#define BROKEIO_STATUS_WATCHDOG_REBOOT (1u << 1)
#define BROKEIO_STATUS_CONFIG_MODE     (1u << 2)
#define BROKEIO_STATUS_COIN_GUARD      (1u << 3)
#define BROKEIO_STATUS_IDC_FLIP_REV    (1u << 4)

typedef struct __attribute__((packed)) {
    uint8_t  magic[4];            // 0..3:   "BKIO"
    uint8_t  proto_version;       // 4:      BROKEIO_CTL_PROTO_VERSION
    uint8_t  fw_major;            // 5:      firmware major
    uint8_t  fw_minor;            // 6:      firmware minor
    uint8_t  fw_patch;            // 7:      firmware patch
    uint8_t  input_mode;          // 8:      active input_mode
    uint8_t  swap_pad_lights;     // 9:      0 or 1
    uint8_t  debounce_press_ms;   // 10:     0..MAX_DEBOUNCE_MS
    uint8_t  debounce_release_ms; // 11:     0..MAX_DEBOUNCE_MS
    uint8_t  status_flags;          // 12:     BROKEIO_STATUS_* bitmask
    uint8_t  direct_marquee_lights; // 13:     0 or 1
    uint8_t  reserved0[2];          // 14..15: 0
    uint32_t raw_mux[4];          // 16..31: raw sensor bits for mux 0..3
    uint32_t db_mux[4];           // 32..47: per-sensor debounced bits for mux 0..3
    uint32_t global_raw;          // 48..51: raw bits for MUX_GLOBAL
    uint32_t uptime_ms;           // 52..55: board_millis()
    uint32_t loop_us;             // 56..59: measured main loop duration in us
    uint32_t max_loop_us;         // 60..63: peak main loop duration in us
} brokeio_status_report_t;

_Static_assert(sizeof(brokeio_status_report_t) == BROKEIO_CTL_REPORT_SIZE,
               "brokeio_status_report_t must be exactly 64 bytes");

typedef struct __attribute__((packed)) {
    uint8_t  magic[4];            // 0..3:   "BKST"
    uint8_t  proto_version;       // 4:      BROKEIO_CTL_PROTO_VERSION
    uint8_t  page;                // 5:      BROKEIO_STATS_PAGE_* (1..4)
    uint8_t  usb_reset_count;     // 6:      saturating USB re-mount counter
    uint8_t  flags;               // 7:      bit 0 = IDC_FLIP_REV
    uint32_t uptime_ms;           // 8..11:  board_millis()
    uint32_t max_loop_us;         // 12..15: peak main loop duration in us
    uint32_t min_loop_us;         // 16..19: minimum main loop duration in us
    uint16_t values[20];          // 20..59: [panel 0..4 (UL,UR,CN,DL,DR)][mux 0..3]
    uint32_t stats_epoch_ms;      // 60..63: board_millis() of last stats reset
} brokeio_stats_page_t;

_Static_assert(sizeof(brokeio_stats_page_t) == BROKEIO_CTL_REPORT_SIZE,
               "brokeio_stats_page_t must be exactly 64 bytes");

typedef struct {
    uint8_t  status_flags;
    uint8_t  usb_reset_count;
    uint32_t loop_us;
    uint32_t min_loop_us;
    uint32_t max_loop_us;
    uint32_t stats_epoch_ms;
} brokeio_runtime_stats_t;

typedef struct {
    bool trigger_sweep;
    bool set_direct_lights;
    bool direct_lights_val;
    bool reset_stats;
    bool flash_written;
    bool reboot_normal;
    bool reboot_bootsel;
} brokeio_control_actions_t;

uint16_t usb_control_get_report(uint8_t* buffer, uint16_t reqlen, const brokeio_runtime_stats_t* stats);
void usb_control_handle_set(const uint8_t* buffer, uint16_t bufsize);
void usb_control_process_pending(brokeio_control_actions_t* actions);

#endif
