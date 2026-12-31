/**********************************************************/
/*  SPDX-License-Identifier: MIT                          */
/*  SPDX-FileCopyrightText: Copyright (c) 2023 sugoku     */
/*  https://github.com/sugoku/piuio-pico-brokeIO          */
/**********************************************************/

#include "input_mode.h"
#include "hardware/watchdog.h"
#include <string.h>

mutable_config_t config;
bool config_loaded = false;

static void set_default_config(mutable_config_t* cfg) {
    cfg->magic = CONFIG_MAGIC;
    cfg->version = CONFIG_VERSION;
    cfg->input_mode = DEFAULT_INPUT_MODE;
    cfg->swap_pad_lights = 0;
    cfg->debounce_press_ms = DEBOUNCE_PRESS_TIME;
    cfg->debounce_release_ms = DEBOUNCE_RELEASE_TIME;
    cfg->direct_marquee_lights = 0;
    memset(cfg->reserved, 0, sizeof(cfg->reserved));
}

static void sanitize_config(mutable_config_t* cfg) {
    cfg->magic = CONFIG_MAGIC;
    cfg->version = CONFIG_VERSION;
    if (cfg->input_mode >= INPUT_MODE_COUNT)
        cfg->input_mode = DEFAULT_INPUT_MODE;
    if (cfg->swap_pad_lights > 1)
        cfg->swap_pad_lights = 0;
    if (cfg->debounce_press_ms > MAX_DEBOUNCE_MS)
        cfg->debounce_press_ms = DEBOUNCE_PRESS_TIME;
    if (cfg->debounce_release_ms > MAX_DEBOUNCE_MS)
        cfg->debounce_release_ms = DEBOUNCE_RELEASE_TIME;
    if (cfg->direct_marquee_lights > 1)
        cfg->direct_marquee_lights = 0;
    memset(cfg->reserved, 0, sizeof(cfg->reserved));
}

mutable_config_t* load_config() {
    if (!config_loaded) {
        #if defined(ALWAYS_DEFAULT_INPUT_MODE)
            set_default_config(&config);
        #else
            // read from flash memory directly into struct
            memcpy(&config, (const void *)(XIP_BASE + INPUT_MODE_OFFSET), sizeof(mutable_config_t));

            if (config.magic != CONFIG_MAGIC || config.version != CONFIG_VERSION) {
                set_default_config(&config);
            } else {
                sanitize_config(&config);
            }
        #endif
        config_loaded = true;
    }

    return &config;
}

void update_config_ram(const mutable_config_t* new_config) {
    get_config();
    mutable_config_t sanitized = *new_config;
    sanitize_config(&sanitized);
    memcpy(&config, &sanitized, sizeof(mutable_config_t));
}

// thanks to Kevin Boone for the helpful information!
// https://kevinboone.me/picoflash.html

void write_config(const mutable_config_t* new_config) {
    #ifndef ALWAYS_DEFAULT_INPUT_MODE
    get_config();
    mutable_config_t sanitized = *new_config;
    sanitize_config(&sanitized);

    // Compare against flash directly (RAM config may already hold unsaved updates from update_config_ram)
    if (memcmp((const void *)(XIP_BASE + INPUT_MODE_OFFSET), &sanitized, sizeof(mutable_config_t)) == 0) {
        memcpy(&config, &sanitized, sizeof(mutable_config_t));
        return;
    }

    // at minimum we have to write FLASH_PAGE_SIZE bytes (256)
    // this sets the values in the array and the rest should be 0
    uint8_t buf[FLASH_PAGE_SIZE] = {0};
    memcpy(buf, &sanitized, sizeof(mutable_config_t));

    // feed watchdog before disabling interrupts for flash erase/program
    watchdog_update();

    // disabling interrupts is required before writing to flash!
    uint32_t ints = save_and_disable_interrupts();

    // we erase the sector before we write to it
    flash_range_erase(INPUT_MODE_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(INPUT_MODE_OFFSET, buf, FLASH_PAGE_SIZE);

    // we can restore interrupts afterwards
    restore_interrupts(ints);
    watchdog_update();

    // update cached config
    memcpy(&config, &sanitized, sizeof(mutable_config_t));
    #endif
}
