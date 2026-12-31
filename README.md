# piuio-pico (brokeIO edition - ITG Dedicab Support)

This is a Pump it Up IO board (PIUIO) clone based on the RP2040 microcontroller. This is compatible with both Pump It Up cabinets and In The Groove dedicabs.

Note: This is a temporary repo - branches here are intended to be merged into [sugoku/piuio-pico-brokeIO](https://github.com/sugoku/piuio-pico-brokeIO), and may change based on feedback in those PRs.

## Fork Changes & Improvements (TL;DR)

The default [`cabinet`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/cabinet) branch integrates all of the feature branches below on top of [`sugoku/piuio-pico-brokeIO`](https://github.com/sugoku/piuio-pico-brokeIO) (`main`).

### Upstream PRs Open

| Change | Branch | Upstream PR | Summary |
| --- | --- | --- | --- |
| **ITG dedicab menu buttons** | [`add-itg-button-board`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/add-itg-button-board) | [#4](https://github.com/sugoku/piuio-pico-brokeIO/pull/4) | Adds ITG dedicab menu button inputs (`Select`, `Menu Left`, `Menu Right`, alongside `Start` on `DR`) across PIUIO, LXIO, Gamepad (DInput), and Keyboard modes, plus missing pin definitions. |
| **Coin counter increments** | [`coin-counter-increment`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/coin-counter-increment) | [#5](https://github.com/sugoku/piuio-pico-brokeIO/pull/5) | Drives the mechanical coin counter pulse output via the light signal in PIUIO and LXIO modes. |
| **Gamepad mode lights (ITGMania)** | [`gamepad-lights`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/gamepad-lights) | [#7](https://github.com/sugoku/piuio-pico-brokeIO/pull/7) | Adds a 16-byte HID Output Report so ITGMania can control pad, marquee, bass neon, and coin counter outputs in Gamepad (DInput) mode; fixes bitfield truncation and guards `direct_lights` on report length. |
| **1P/2P pad light swap** | [`itg-pad-lights-swap`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/itg-pad-lights-swap) | [#8](https://github.com/sugoku/piuio-pico-brokeIO/pull/8) | Adds a flash-persisted config-mode toggle (`1P Up + 2P Up`, confirmed via a `1P Left → 2P Right` light sweep) to swap 1P/2P pad lights in Gamepad and LXIO modes, and documents ITG dedicab config/BOOTSEL notes in `USERGUIDE.md`. |

### Fork-Only Improvements (No Upstream PR Yet)

| Change | Branch | Upstream PR | Summary |
| --- | --- | --- | --- |
| **Asymmetric debouncing, safety guards & core bug fixes** | [`firmware-fixes-and-debounce`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/firmware-fixes-and-debounce) | None yet | Uses asymmetric deferring debouncing with 64-bit microsecond timestamps (`time_us_64`, default `5 ms` press / `15 ms` release), decoupled per-sensor vs. panel-level merged debouncing (roll-across press & hold continuity without diagnostic ghosting), and a `5/15 ms` minimum floor for cabinet buttons. Adds a `1000 ms` hardware watchdog (cleanly disabled before BOOTSEL), `250 ms` coin-counter coil safety cap, glitch-free 74HC595 boot reset, PIO idle wait, USB unmount/suspend/resume handling, and Gamepad Interrupt OUT lights endpoint. Fixes 74HC595 `auto_mux` latch order, unsigned bit-mask macros, stuck config-mode HID inputs, PIUIO control-stage handling, JAMMA LED blink gap, USB callback returns, descriptor bounds checks, and default input mode. |
| **USB HID control channel, live config, telemetry & remote flashing** | [`usb-hid-control`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/usb-hid-control) | None yet | Adds a 64-byte HID Feature Report control channel (proto v1) and zero-dependency Python 3.9+ CLI ([`tools/brokeio_ctl.py`](tools/brokeio_ctl.py)) for Gamepad mode on Linux: live status & loop timing (including peak `max_loop_us`), runtime press/release debounce tuning (RAM or flash), pad light swap/sweep/direct control, real-time 40-sensor diagnostics, 40-sensor hit & filtered-glitch telemetry (`stats`), and remote `BOOTSEL` `.uf2` flashing. Adds a `0xB10C` magic-header flash config struct (preserving debounce across flashes and avoiding redundant flash writes), keeps the active USB mode until reboot, and exposes the RP2040 unique board ID as the Gamepad USB `iSerialNumber` plus firmware version in `bcdDevice`. |
| **Reactive pre-game marquee lights** | [`direct-marquee-lights`](https://github.com/navaroli/piuio-pico-brokeIO-itg-dedicab/tree/direct-marquee-lights) | None yet | Adds a flash-persisted `direct_marquee_lights` setting (v2.3.0, default OFF, toggled in config mode via `1P Down + 2P Down` with a 600 ms marquee fill/drain animation or via `brokeio_ctl.py set --direct-marquee 0\|1`) that mirrors `1P OR 2P` arrow presses (`Left/Down/Up/Right` → `MARQ1..4`) while `direct_lights` is active and hands over exclusively to the game on the first HID Output report. |

---

This has been adapted for the RP2040 variant of the brokeIO, **B**edrock's **r**eplacement for **o**bsolete **K**orean hardwar**e IO**.

If you are looking to set up your brokeIO, check out the [user guide](docs/USERGUIDE.md).

You can find a demo video of the brokeIO in action [here](https://www.youtube.com/watch?v=F3n8xwk3XgE).
I haven't had time to update the video, but it at least shows the novelty.

## brokeIO Features

- Drop-in PIUIO replacement
- Multiple USB modes: PIUIO, Gamepad (DInput), LXIO, Keyboard, XInput, Nintendo Switch
- Built-in microsecond-precision debouncing (default `5 ms` press / `15 ms` release, runtime-configurable via USB HID)
- 1000Hz polling rate
- Hardware watchdog (`1000 ms`) and coin-counter coil safety cap (`250 ms` max continuous pulse)
- Updatable through USB, including remote SSH flashing via `tools/brokeio_ctl.py` (in Gamepad mode)

## USB Control Utility (`tools/brokeio_ctl.py`)

When running in **Gamepad (DInput)** mode on Linux, [`tools/brokeio_ctl.py`](tools/brokeio_ctl.py) (zero-dependency Python 3 using `/dev/hidraw*` HID Feature Reports) can inspect and configure the board without recompiling or opening the cabinet:

```bash
# Query live firmware version, debounce settings, loop time, and watchdog/coin-guard flags
python3 tools/brokeio_ctl.py status
python3 tools/brokeio_ctl.py status --json

# Live-tune debounce (RAM only for quick testing, or add --save to persist to RP2040 flash)
python3 tools/brokeio_ctl.py set --debounce-press 3 --debounce-release 15
python3 tools/brokeio_ctl.py set --debounce-press 5 --debounce-release 15 --save

# Monitor all 4 individual sensors per panel (raw + debounced) while still in Gamepad mode
python3 tools/brokeio_ctl.py sensors

# Inspect (or reset) per-sensor debounced hit counts, filtered sub-debounce glitches, and loop min/max timing
python3 tools/brokeio_ctl.py stats
python3 tools/brokeio_ctl.py stats --reset

# Toggle reactive pre-game marquee lights (1P OR 2P arrows -> MARQ1..4 until game starts)
python3 tools/brokeio_ctl.py set --direct-marquee 1 --save

# Trigger 1P -> 2P pad light orientation sweep or restore direct step-reactive lights
python3 tools/brokeio_ctl.py sweep
python3 tools/brokeio_ctl.py lights --direct

# Remote firmware update (reboots into RPI-RP2 BOOTSEL, mounts, flashes .uf2, verifies re-enumeration)
sudo python3 tools/brokeio_ctl.py flash build/piuio_pico.uf2
```

> **First-time upgrade note:** Firmware v2.1.0 introduces a magic-header flash config struct (`0xB10C`) so debounce settings persist alongside `input_mode` and `swap_pad_lights`. When upgrading from older firmware, re-select your input mode (e.g. Gamepad) and 1P/2P pad light swap once in config mode; subsequent updates preserve all settings automatically.

## Disclaimers

I do not condone the use of brokeIO to enable playing pirated or unlicensed games, including simulators with songs you don't own or have licensed in some way, so do not expect me to provide support for these games.

Also, using a hand controller with games connected to the official Pump it Up online service is considered cheating by Andamiro and may lead to actions being taken against your account.

## Firmware Setup

Steps tested on WSL and thus should work on Linux also:

- Add the SDK via your method of choice (see the [pico-sdk](https://github.com/raspberrypi/pico-sdk) repo, though by default the below steps should download the SDK)
- (If downloading the SDK separately from a Git repository) Run `git submodule update --init` inside the SDK directory to set up the other required libraries (namely tinyusb)
- Create the "build" folder inside the "piuio-pico" folder.
- Inside the build folder, run `cmake ..`, then run `` make -j`nproc` ``. You'll get a .UF2 file in the build folder that you can upload!
- With the brokeIO unplugged from the PC, hold the "BOOT" button on the brokeIO, then plug in the brokeIO (or while plugged in, press the "RESET" button).
- The brokeIO will now show up as a removable drive in your OS (RPI-RP2). Copy the .UF2 file onto the drive, and the code will be uploaded!

The last two steps can be done to upload new firmware to a brokeIO on most devices that can read and write to USB flash drives.

## Credits

This project is based off of the [tinyusb device USB examples](https://github.com/hathach/tinyusb/tree/master/examples/device) (specifically webusb_serial and hid_generic_input).
To support different device modes, a large amount of code was repurposed from the tinyusb drivers, HID code and descriptors found in [GP2040-CE](https://github.com/OpenStickCommunity/GP2040-CE).
In addition, the st7789_lcd example from Raspberry Pi's [pico-examples](https://github.com/raspberrypi/pico-examples/tree/master/pio/st7789_lcd) repository were used for software SPI.

Protocol information from the [PIUIO_Arduino](https://github.com/ckdur/PIUIO_Arduino/) and [piuio_clone](https://github.com/racerxdl/piuio_clone/) repositories.
A few short snippets of code were also derived from piuio_clone, which is under the GPLv3 license but express permission has been granted by racerxdl to relicense these snippets under MIT.
Thank you to DinsFire64 for your reverse engineering work on the LXIO!

## License Notice

All code is licensed under the MIT License unless otherwise indicated, such as the .pio files, which are under the BSD-3 license. `usb_hid_keys.h` is under public domain.
