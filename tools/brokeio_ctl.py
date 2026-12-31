#!/usr/bin/env python3
"""
brokeio_ctl.py - Zero-dependency Linux CLI for brokeIO RP2040 (Gamepad HID mode).

Communicates over /dev/hidraw* using the 64-byte HID Feature Report channel
(report_id=0) without disrupting ITGMania's 8-byte Input or 16-byte Output reports.

Commands:
  status  [--json]
  set     [--debounce-press MS] [--debounce-release MS] [--swap 0|1]
          [--direct-marquee 0|1] [--mode NAME|NUM] [--save] [--reboot]
  sweep
  lights  (--direct | --host)
  sensors [--interval MS] [--piu]
  stats   [--reset] [--json] [--piu]
  reboot
  bootsel
  flash   <path/to/piuio_pico.uf2> [--mount-dir DIR] [--timeout SEC]
"""

import argparse
import fcntl
import glob
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from typing import Optional, Tuple

VENDOR_ID = 0x1D50
PRODUCT_ID_GAMEPAD = 0x6181

REPORT_SIZE = 64
STATUS_MAGIC = b"BKIO"
STATS_MAGIC = b"BKST"
PROTO_VERSION = 1
MAX_DEBOUNCE_MS = 50

CMD_SET_CONFIG = 0x01
CMD_TRIGGER_SWEEP = 0x02
CMD_SET_DIRECT_LIGHTS = 0x03
CMD_SELECT_PAGE = 0x04
CMD_RESET_STATS = 0x05
CMD_REBOOT_NORMAL = 0xFE
CMD_REBOOT_BOOTSEL = 0xFF

STATS_PAGE_P1_HITS = 1
STATS_PAGE_P2_HITS = 2
STATS_PAGE_P1_GLITCHES = 3
STATS_PAGE_P2_GLITCHES = 4

CFG_FLAG_SAVE_FLASH = 1 << 0
CFG_FLAG_REBOOT_MODE = 1 << 1

STATUS_DIRECT_LIGHTS = 1 << 0
STATUS_WATCHDOG_REBOOT = 1 << 1
STATUS_CONFIG_MODE = 1 << 2
STATUS_COIN_GUARD = 1 << 3
STATUS_IDC_FLIP_REV = 1 << 4

INPUT_MODE_NAMES = {
    0: "piuio",
    1: "gamepad",
    2: "lxio",
    3: "keyboard",
    4: "xinput",
    5: "switch",
    6: "gamecube",
    7: "serial",
}
INPUT_MODE_BY_NAME = {v: k for k, v in INPUT_MODE_NAMES.items()}

# Matches brokeio_status_report_t in usb_control.h (64 bytes, little-endian, packed)
STATUS_STRUCT = struct.Struct("<4s10B2s4I4I4I")
assert STATUS_STRUCT.size == REPORT_SIZE

# Matches brokeio_stats_page_t in usb_control.h (64 bytes, little-endian, packed)
STATS_PAGE_STRUCT = struct.Struct("<4s4B3I20HI")
assert STATS_PAGE_STRUCT.size == REPORT_SIZE

# Firmware panel array order is [UL, UR, CN, DL, DR]; display ITG in L/D/U/R/Start order
STATS_PANELS_ITG = [
    ("Left",  2),
    ("Down",  1),
    ("Up",    0),
    ("Right", 3),
    ("Start", 4),
]
STATS_PANELS_PIU = [
    ("UL", 0),
    ("UR", 1),
    ("CN", 2),
    ("DL", 3),
    ("DR", 4),
]

# Pin bit positions in mux4067_vals[0..3] / mux4067_vals[4] (from piuio_config.h)
PINMAP_STANDARD = {
    "P1 Left":  21,  # MUX4067_P1_CENTER
    "P1 Down":  22,  # MUX4067_P1_UPRIGHT
    "P1 Up":    23,  # MUX4067_P1_UPLEFT
    "P1 Right": 20,  # MUX4067_P1_DOWNLEFT
    "P1 Start": 19,  # MUX4067_P1_DOWNRIGHT
    "P2 Left":   2,  # MUX4067_P2_CENTER
    "P2 Down":   3,  # MUX4067_P2_UPRIGHT
    "P2 Up":     4,  # MUX4067_P2_UPLEFT
    "P2 Right":  1,  # MUX4067_P2_DOWNLEFT
    "P2 Start":  0,  # MUX4067_P2_DOWNRIGHT
}

PINMAP_STANDARD_PIU = {
    "P1 UL": 23, "P1 UR": 22, "P1 CN": 21, "P1 DL": 20, "P1 DR": 19,
    "P2 UL":  4, "P2 UR":  3, "P2 CN":  2, "P2 DL":  1, "P2 DR":  0,
}

PINMAP_IDC_FLIP = {
    "P1 Left":   5, "P1 Down":   6, "P1 Up":     7, "P1 Right":  4, "P1 Start":  3,
    "P2 Left":  18, "P2 Down":  19, "P2 Up":    20, "P2 Right": 17, "P2 Start": 16,
}

PINMAP_IDC_FLIP_PIU = {
    "P1 UL":  7, "P1 UR":  6, "P1 CN":  5, "P1 DL":  4, "P1 DR":  3,
    "P2 UL": 20, "P2 UR": 19, "P2 CN": 18, "P2 DL": 17, "P2 DR": 16,
}

GLOBAL_BITS_STANDARD = {
    "P1 Coin": 29, "P2 Coin": 10, "Test": 30, "Service": 25, "Clear": 24,
    "P1 Sel": 18, "P1 ML": 17, "P1 MR": 16, "P2 Sel": 7, "P2 ML": 6, "P2 MR": 5,
}
GLOBAL_BITS_IDC_FLIP = {
    "P1 Coin": 10, "P2 Coin": 29, "Test": 9, "Service": 14, "Clear": 15,
    "P1 Sel": 2, "P1 ML": 1, "P1 MR": 0, "P2 Sel": 23, "P2 ML": 22, "P2 MR": 21,
}


def _ioc(direction: int, ioc_type: str, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (ord(ioc_type) << 8) | nr


def hidiocsfeature(length: int) -> int:
    return _ioc(3, "H", 0x06, length)


def hidiocgfeature(length: int) -> int:
    return _ioc(3, "H", 0x07, length)


def find_brokeio_hidraw() -> Optional[str]:
    """Locate the /dev/hidrawX node matching brokeIO Gamepad VID:PID."""
    target_hex = f"{VENDOR_ID:08X}:{PRODUCT_ID_GAMEPAD:08X}"
    for sys_path in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
        uevent_path = os.path.join(sys_path, "device", "uevent")
        if not os.path.isfile(uevent_path):
            continue
        try:
            with open(uevent_path, "r", encoding="utf-8", errors="ignore") as f:
                content = f.read()
        except OSError:
            continue
        for line in content.splitlines():
            if line.startswith("HID_ID="):
                # Format: HID_ID=0003:00001D50:00006181
                parts = line.split("=", 1)[1].split(":")
                if len(parts) == 3 and f"{parts[1].upper()}:{parts[2].upper()}" == target_hex:
                    return os.path.join("/dev", os.path.basename(sys_path))
    return None


def unpack_status(payload: bytes) -> dict:
    if len(payload) < REPORT_SIZE:
        raise ValueError(f"Short status payload: {len(payload)} bytes")
    (
        magic,
        proto_version,
        fw_major,
        fw_minor,
        fw_patch,
        input_mode,
        swap_pad_lights,
        debounce_press_ms,
        debounce_release_ms,
        status_flags,
        direct_marquee_lights,
        _res0,
        raw0, raw1, raw2, raw3,
        db0, db1, db2, db3,
        global_raw,
        uptime_ms,
        loop_us,
        max_loop_us,
    ) = STATUS_STRUCT.unpack_from(payload, 0)
    if magic != STATUS_MAGIC:
        raise ValueError(f"Invalid brokeIO status magic: {magic!r}")
    return {
        "protocol_version": proto_version,
        "firmware_version": f"{fw_major}.{fw_minor}.{fw_patch}",
        "input_mode": input_mode,
        "input_mode_name": INPUT_MODE_NAMES.get(input_mode, f"unknown({input_mode})"),
        "swap_pad_lights": bool(swap_pad_lights),
        "direct_marquee_lights": bool(direct_marquee_lights),
        "debounce_press_ms": debounce_press_ms,
        "debounce_release_ms": debounce_release_ms,
        "status_flags": status_flags,
        "direct_lights": bool(status_flags & STATUS_DIRECT_LIGHTS),
        "watchdog_caused_reboot": bool(status_flags & STATUS_WATCHDOG_REBOOT),
        "config_mode": bool(status_flags & STATUS_CONFIG_MODE),
        "coin_guard_tripped": bool(status_flags & STATUS_COIN_GUARD),
        "idc_flip_rev": bool(status_flags & STATUS_IDC_FLIP_REV),
        "raw_mux": [raw0, raw1, raw2, raw3],
        "db_mux": [db0, db1, db2, db3],
        "global_raw": global_raw,
        "uptime_ms": uptime_ms,
        "loop_us": loop_us,
        "max_loop_us": max_loop_us,
    }


def unpack_stats_page(payload: bytes) -> dict:
    if len(payload) < REPORT_SIZE:
        raise ValueError(f"Short stats payload: {len(payload)} bytes")
    unpacked = STATS_PAGE_STRUCT.unpack_from(payload, 0)
    magic = unpacked[0]
    if magic != STATS_MAGIC:
        raise ValueError(f"Invalid brokeIO stats magic: {magic!r}")
    proto_version, page, usb_reset_count, flags = unpacked[1:5]
    uptime_ms, max_loop_us, min_loop_us = unpacked[5:8]
    values = list(unpacked[8:28])
    stats_epoch_ms = unpacked[28]
    return {
        "protocol_version": proto_version,
        "page": page,
        "usb_reset_count": usb_reset_count,
        "idc_flip_rev": bool(flags & 1),
        "uptime_ms": uptime_ms,
        "max_loop_us": max_loop_us,
        "min_loop_us": min_loop_us,
        "values": [values[p * 4 : (p + 1) * 4] for p in range(5)],
        "stats_epoch_ms": stats_epoch_ms,
    }


def pack_set_config(
    *,
    input_mode: Optional[int] = None,
    swap_pad_lights: Optional[int] = None,
    debounce_press_ms: Optional[int] = None,
    debounce_release_ms: Optional[int] = None,
    direct_marquee_lights: Optional[int] = None,
    save_flash: bool = False,
    reboot_on_mode_change: bool = False,
) -> bytes:
    buf = bytearray(REPORT_SIZE)
    flags = 0
    if save_flash:
        flags |= CFG_FLAG_SAVE_FLASH
    if reboot_on_mode_change:
        flags |= CFG_FLAG_REBOOT_MODE

    def _u8_opt(val: Optional[int], hi: int, name: str) -> int:
        if val is None:
            return 0xFF
        if not (0 <= val <= hi):
            raise ValueError(f"{name} out of range (0..{hi}): {val}")
        return val

    buf[0] = CMD_SET_CONFIG
    buf[1] = flags
    buf[2] = _u8_opt(input_mode, 7, "input_mode")
    buf[3] = _u8_opt(swap_pad_lights, 1, "swap_pad_lights")
    buf[4] = _u8_opt(debounce_press_ms, MAX_DEBOUNCE_MS, "debounce_press_ms")
    buf[5] = _u8_opt(debounce_release_ms, MAX_DEBOUNCE_MS, "debounce_release_ms")
    buf[6] = _u8_opt(direct_marquee_lights, 1, "direct_marquee_lights")
    return bytes(buf)


def pack_simple_cmd(opcode: int, extra: bytes = b"") -> bytes:
    buf = bytearray(REPORT_SIZE)
    buf[0] = opcode
    buf[1 : 1 + len(extra)] = extra
    return bytes(buf)


def get_feature(fd: int) -> bytes:
    # Linux hidraw requires a leading Report ID byte (0x00 when no Report IDs exist)
    buf = bytearray(REPORT_SIZE + 1)
    buf[0] = 0x00
    fcntl.ioctl(fd, hidiocgfeature(len(buf)), buf)
    return bytes(buf[1:])


def set_feature(fd: int, payload: bytes) -> None:
    if len(payload) != REPORT_SIZE:
        raise ValueError(f"Feature payload must be {REPORT_SIZE} bytes, got {len(payload)}")
    buf = bytearray(REPORT_SIZE + 1)
    buf[0] = 0x00
    buf[1:] = payload
    fcntl.ioctl(fd, hidiocsfeature(len(buf)), buf)


def read_hidraw_serial(
    device_path: str, *, sys_hidraw_root: str = "/sys/class/hidraw"
) -> Optional[str]:
    """Read the USB iSerial string for a /dev/hidrawX node via Linux sysfs."""
    dev_name = os.path.basename(device_path)
    if not dev_name:
        return None
    dev_dir = os.path.join(sys_hidraw_root, dev_name, "device")

    # 1. Check HID_UNIQ in hidraw device uevent (set by usbhid when iSerial is present).
    uevent_path = os.path.join(dev_dir, "uevent")
    if os.path.isfile(uevent_path):
        try:
            with open(uevent_path, "r", encoding="utf-8", errors="ignore") as f:
                for line in f:
                    if line.startswith("HID_UNIQ="):
                        uniq = line.split("=", 1)[1].strip()
                        if uniq:
                            return uniq
        except OSError:
            pass

    # 2. Walk up parent sysfs directories from the resolved device path to find the USB
    #    device node matching brokeIO's VID, and read its `serial` attribute only if present.
    #    Never fall back to a parent USB hub/controller (e.g. root hub PCI address 0000:00:14.0).
    try:
        cur = os.path.realpath(dev_dir)
    except OSError:
        return None

    target_vid = f"{VENDOR_ID:04x}"
    for _ in range(6):
        vid_path = os.path.join(cur, "idVendor")
        if os.path.isfile(vid_path):
            try:
                with open(vid_path, "r", encoding="utf-8", errors="ignore") as vf:
                    vid = vf.read().strip().lower()
            except OSError:
                vid = ""
            if vid == target_vid:
                serial_path = os.path.join(cur, "serial")
                if os.path.isfile(serial_path):
                    try:
                        with open(serial_path, "r", encoding="utf-8", errors="ignore") as f:
                            val = f.read().strip()
                    except OSError:
                        val = ""
                    return val or None
                # Found the brokeIO USB device node itself, and it exposes no iSerial.
                return None
        parent = os.path.dirname(cur)
        if not parent or parent == cur:
            break
        cur = parent

    return None


def open_device(device_path: Optional[str]) -> Tuple[int, str]:
    path = device_path or find_brokeio_hidraw()
    if not path:
        raise RuntimeError(
            f"No brokeIO Gamepad HID device ({VENDOR_ID:04x}:{PRODUCT_ID_GAMEPAD:04x}) found under /dev/hidraw*."
        )
    fd = os.open(path, os.O_RDWR)
    return fd, path


def print_status(
    st: dict,
    device_path: str,
    as_json: bool = False,
    serial: Optional[str] = None,
) -> None:
    if serial is None:
        serial = read_hidraw_serial(device_path)
    if as_json:
        out = {k: v for k, v in st.items() if k not in ("raw_mux", "db_mux", "global_raw")}
        out["device"] = device_path
        out["serial"] = serial
        print(json.dumps(out, indent=2))
        return

    print(f"Device:           {device_path}")
    if serial:
        print(f"Serial:           {serial}")
    print(f"Firmware:         v{st['firmware_version']} (proto v{st['protocol_version']})")
    print(f"Input Mode:       {st['input_mode_name']} ({st['input_mode']})")
    print(f"Swap Pad Lights:  {'ON' if st['swap_pad_lights'] else 'OFF'}")
    print(f"Direct Marquee:   {'ON' if st['direct_marquee_lights'] else 'OFF'}")
    print(f"Debounce:         {st['debounce_press_ms']} ms press / {st['debounce_release_ms']} ms release")
    print(f"Direct Lights:    {'ON' if st['direct_lights'] else 'OFF (host-controlled)'}")
    print(f"Config Mode:      {'ACTIVE' if st['config_mode'] else 'no'}")
    print(f"Watchdog Reboot:  {'YES' if st['watchdog_caused_reboot'] else 'no'}")
    print(f"Coin Guard Trip:  {'YES' if st['coin_guard_tripped'] else 'no'}")
    print(f"Uptime:           {st['uptime_ms'] / 1000.0:.1f} s")
    if st.get("max_loop_us"):
        print(f"Scan Loop Time:   {st['loop_us']} us (peak {st['max_loop_us']} us)")
    else:
        print(f"Scan Loop Time:   {st['loop_us']} us")


def read_stats_page(fd: int, page: int, retries: int = 3) -> dict:
    for _ in range(retries):
        set_feature(fd, pack_simple_cmd(CMD_SELECT_PAGE, bytes([page])))
        payload = get_feature(fd)
        if payload[:4] == STATS_MAGIC:
            parsed = unpack_stats_page(payload)
            if parsed["page"] == page:
                return parsed
        elif payload[:4] == STATUS_MAGIC:
            # Older firmware ignores CMD_SELECT_PAGE, or another poller consumed the oneshot page
            continue
    raise RuntimeError(
        "brokeIO did not return a BKST telemetry page (requires firmware v2.2.0+)."
    )


def cmd_stats(
    fd: int,
    device_path: str,
    as_json: bool = False,
    piu_labels: bool = False,
    do_reset: bool = False,
) -> None:
    if do_reset:
        set_feature(fd, pack_simple_cmd(CMD_RESET_STATS))
        print("Reset brokeIO 40-sensor telemetry counters.")
        return

    p1_hits = read_stats_page(fd, STATS_PAGE_P1_HITS)
    p2_hits = read_stats_page(fd, STATS_PAGE_P2_HITS)
    p1_glitches = read_stats_page(fd, STATS_PAGE_P1_GLITCHES)
    p2_glitches = read_stats_page(fd, STATS_PAGE_P2_GLITCHES)

    panel_spec = STATS_PANELS_PIU if piu_labels else STATS_PANELS_ITG
    window_ms = (p1_hits["uptime_ms"] - p1_hits["stats_epoch_ms"]) & 0xFFFFFFFF

    if as_json:
        panels_out = {}
        for player_lbl, hits_pg, glitch_pg in (
            ("P1", p1_hits["values"], p1_glitches["values"]),
            ("P2", p2_hits["values"], p2_glitches["values"]),
        ):
            for name, idx in panel_spec:
                key = f"{player_lbl} {name}"
                panels_out[key] = {
                    "hits": hits_pg[idx],
                    "hits_total": sum(hits_pg[idx]),
                    "glitches": glitch_pg[idx],
                    "glitches_total": sum(glitch_pg[idx]),
                }
        out = {
            "device": device_path,
            "uptime_ms": p1_hits["uptime_ms"],
            "window_ms": window_ms,
            "min_loop_us": p1_hits["min_loop_us"],
            "max_loop_us": p1_hits["max_loop_us"],
            "usb_reset_count": p1_hits["usb_reset_count"],
            "panels": panels_out,
        }
        print(json.dumps(out, indent=2))
        return

    print(
        f"brokeIO 40-Sensor Telemetry ({device_path})  "
        f"Window: {window_ms / 1000.0:.1f} s  "
        f"Loop: {p1_hits['min_loop_us']}..{p1_hits['max_loop_us']} us  "
        f"USB Resets: {p1_hits['usb_reset_count']}"
    )
    print("")
    print(
        f"{'Panel':<10}  {'Hits (M0   M1   M2   M3)':<26}  {'Total':>6}  "
        f"{'Glitches (M0  M1  M2  M3)':<25}  {'Total':>6}"
    )
    print("-" * 82)
    for player_lbl, hits_pg, glitch_pg in (
        ("P1", p1_hits["values"], p1_glitches["values"]),
        ("P2", p2_hits["values"], p2_glitches["values"]),
    ):
        for name, idx in panel_spec:
            h = hits_pg[idx]
            g = glitch_pg[idx]
            h_str = " ".join(f"{v:5d}" for v in h)
            g_str = " ".join(f"{v:4d}" for v in g)
            print(
                f"{player_lbl + ' ' + name:<10}  {h_str:<26}  {sum(h):>6d}  "
                f"{g_str:<25}  {sum(g):>6d}"
            )


def cmd_sensors(fd: int, device_path: str, interval_ms: int, piu_labels: bool) -> None:
    try:
        while True:
            st = unpack_status(get_feature(fd))
            idc_flip = st["idc_flip_rev"]
            if piu_labels:
                panel_map = PINMAP_IDC_FLIP_PIU if idc_flip else PINMAP_STANDARD_PIU
            else:
                panel_map = PINMAP_IDC_FLIP if idc_flip else PINMAP_STANDARD
            global_map = GLOBAL_BITS_IDC_FLIP if idc_flip else GLOBAL_BITS_STANDARD

            lines = [
                "\033[H\033[J",
                f"brokeIO Live 40-Sensor Monitor ({device_path})  "
                f"Debounce: {st['debounce_press_ms']}/{st['debounce_release_ms']}ms  "
                f"Loop: {st['loop_us']}us  [Ctrl+C to exit]",
                "",
                f"{'Panel':<10}  {'Raw (M0 M1 M2 M3)':<19}  {'Debounced (M0 M1 M2 M3)':<23}  {'Merged'}",
                "-" * 66,
            ]
            for label, bit in panel_map.items():
                mask = 1 << bit
                raw_cells = ["#" if (st["raw_mux"][m] & mask) else "." for m in range(4)]
                db_cells = ["#" if (st["db_mux"][m] & mask) else "." for m in range(4)]
                merged = "ACTIVE" if any(c == "#" for c in db_cells) else ""
                lines.append(
                    f"{label:<10}  {'  '.join(raw_cells):<19}  {'  '.join(db_cells):<23}  {merged}"
                )

            active_globals = [
                name for name, bit in global_map.items() if (st["global_raw"] & (1 << bit))
            ]
            lines.append("")
            lines.append(
                "Cabinet Buttons: " + (", ".join(active_globals) if active_globals else "(none)")
            )
            sys.stdout.write("\n".join(lines) + "\n")
            sys.stdout.flush()
            time.sleep(max(0.01, interval_ms / 1000.0))
    except KeyboardInterrupt:
        print("\nStopped.")


def _find_rpi_rp2_mount() -> Optional[str]:
    try:
        with open("/proc/mounts", "r", encoding="utf-8") as f:
            for line in f:
                parts = line.split()
                if len(parts) >= 2 and "RPI-RP2" in parts[1]:
                    return parts[1]
    except OSError:
        pass
    return None


def cmd_flash(device_path: Optional[str], uf2_path: str, mount_dir: Optional[str], timeout_sec: float) -> None:
    if not os.path.isfile(uf2_path):
        raise FileNotFoundError(f"UF2 file not found: {uf2_path}")

    fd, path = open_device(device_path)
    try:
        st = unpack_status(get_feature(fd))
        print(f"Found brokeIO v{st['firmware_version']} on {path}; requesting BOOTSEL...")
        set_feature(fd, pack_simple_cmd(CMD_REBOOT_BOOTSEL, b"BOOT"))
    finally:
        os.close(fd)

    by_label = "/dev/disk/by-label/RPI-RP2"
    print(f"Waiting up to {timeout_sec:.0f}s for {by_label} ...")
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if os.path.exists(by_label) or _find_rpi_rp2_mount():
            break
        time.sleep(0.25)
    else:
        raise TimeoutError(f"Timed out waiting for {by_label} to appear.")

    existing_mount = _find_rpi_rp2_mount()
    temp_dir = None
    mounted_by_us = False
    target_mount = existing_mount

    try:
        if not target_mount:
            if mount_dir:
                os.makedirs(mount_dir, exist_ok=True)
                target_mount = mount_dir
            else:
                temp_dir = tempfile.mkdtemp(prefix="brokeio_rp2_")
                target_mount = temp_dir
            subprocess.run(["mount", by_label, target_mount], check=True)
            mounted_by_us = True

        dst = os.path.join(target_mount, os.path.basename(uf2_path))
        print(f"Copying {uf2_path} -> {dst} ...")
        shutil.copyfile(uf2_path, dst)
        try:
            os.sync()
        except OSError:
            pass
    finally:
        if mounted_by_us and target_mount:
            subprocess.run(["umount", target_mount], check=False)
        if temp_dir and os.path.isdir(temp_dir):
            try:
                os.rmdir(temp_dir)
            except OSError:
                pass

    print("Firmware copied! Waiting for brokeIO to re-enumerate ...")
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        new_path = find_brokeio_hidraw()
        if new_path:
            time.sleep(0.3)
            try:
                fd2, path2 = open_device(new_path)
                try:
                    st2 = unpack_status(get_feature(fd2))
                finally:
                    os.close(fd2)
                print("Re-enumerated successfully:")
                print_status(st2, path2)
                return
            except OSError:
                pass
        time.sleep(0.25)
    print("Flash completed, but brokeIO did not re-enumerate in Gamepad HID mode (may be in PIUIO or another mode).")


def _self_test() -> None:
    # Verify status struct packing/unpacking matches usb_control.h byte layout
    sample = STATUS_STRUCT.pack(
        STATUS_MAGIC,
        PROTO_VERSION,
        2, 3, 0,
        1,  # gamepad
        1,  # swap_pad_lights
        5,  # press
        15, # release
        STATUS_DIRECT_LIGHTS | STATUS_WATCHDOG_REBOOT,
        1,  # direct_marquee_lights
        b"\x00\x00",
        1 << 23, 1 << 22, 1 << 21, 1 << 20,
        1 << 23, 0, 0, 0,
        1 << 25,
        123456,
        375,
        412,
    )
    assert len(sample) == 64
    st = unpack_status(sample)
    assert st["firmware_version"] == "2.3.0"
    assert st["input_mode_name"] == "gamepad"
    assert st["swap_pad_lights"] is True
    assert st["direct_marquee_lights"] is True
    assert st["debounce_press_ms"] == 5
    assert st["debounce_release_ms"] == 15
    assert st["direct_lights"] is True
    assert st["watchdog_caused_reboot"] is True
    assert st["coin_guard_tripped"] is False
    assert st["raw_mux"][0] == (1 << 23)
    assert st["uptime_ms"] == 123456
    assert st["loop_us"] == 375
    assert st["max_loop_us"] == 412

    # Verify stats page struct packing/unpacking matches usb_control.h byte layout
    vals = [100 + i for i in range(20)]
    stats_sample = STATS_PAGE_STRUCT.pack(
        STATS_MAGIC,
        PROTO_VERSION,
        STATS_PAGE_P1_HITS,
        2,  # usb_reset_count
        0,  # flags
        50000,
        410,
        365,
        *vals,
        1000,
    )
    assert len(stats_sample) == 64
    sp = unpack_stats_page(stats_sample)
    assert sp["page"] == STATS_PAGE_P1_HITS
    assert sp["usb_reset_count"] == 2
    assert sp["min_loop_us"] == 365
    assert sp["max_loop_us"] == 410
    assert sp["stats_epoch_ms"] == 1000
    assert sp["values"][0] == [100, 101, 102, 103]
    assert sp["values"][4] == [116, 117, 118, 119]

    # Verify SELECT_PAGE and RESET_STATS packets
    sel_pkt = pack_simple_cmd(CMD_SELECT_PAGE, bytes([STATS_PAGE_P2_GLITCHES]))
    assert len(sel_pkt) == 64 and sel_pkt[0] == CMD_SELECT_PAGE and sel_pkt[1] == 4
    rst_pkt = pack_simple_cmd(CMD_RESET_STATS)
    assert len(rst_pkt) == 64 and rst_pkt[0] == CMD_RESET_STATS

    # Verify SET_CONFIG command packet
    pkt = pack_set_config(debounce_press_ms=4, debounce_release_ms=16, save_flash=True)
    assert len(pkt) == 64
    assert pkt[0] == CMD_SET_CONFIG
    assert pkt[1] == CFG_FLAG_SAVE_FLASH
    assert pkt[2] == 0xFF
    assert pkt[3] == 0xFF
    assert pkt[4] == 4
    assert pkt[5] == 16
    assert pkt[6] == 0xFF

    pkt_mq = pack_set_config(direct_marquee_lights=1, save_flash=True)
    assert len(pkt_mq) == 64
    assert pkt_mq[0] == CMD_SET_CONFIG
    assert pkt_mq[1] == CFG_FLAG_SAVE_FLASH
    assert pkt_mq[2:6] == b"\xFF\xFF\xFF\xFF"
    assert pkt_mq[6] == 1

    # Verify BOOTSEL packet
    boot_pkt = pack_simple_cmd(CMD_REBOOT_BOOTSEL, b"BOOT")
    assert len(boot_pkt) == 64
    assert boot_pkt[0] == 0xFF and boot_pkt[1:5] == b"BOOT"

    # Verify Linux ioctl numbers for 65-byte Feature Report buffer
    assert hidiocsfeature(65) == 0xC0414806
    assert hidiocgfeature(65) == 0xC0414807

    # Verify sysfs serial extraction (both HID_UNIQ and parent USB serial fallback)
    with tempfile.TemporaryDirectory(prefix="brokeio_selftest_") as td:
        hid_root = os.path.join(td, "hidraw")
        # Case 1: HID_UNIQ present in uevent
        u_dir = os.path.join(hid_root, "hidraw7", "device")
        os.makedirs(u_dir, exist_ok=True)
        with open(os.path.join(u_dir, "uevent"), "w", encoding="utf-8") as f:
            f.write("HID_ID=0003:00001D50:00006181\nHID_UNIQ=E6614103E7345227\n")
        assert read_hidraw_serial("/dev/hidraw7", sys_hidraw_root=hid_root) == "E6614103E7345227"

        # Case 2: Blank HID_UNIQ -> walks up symlink to parent USB device serial
        usb_dir = os.path.join(td, "usb1", "1-2")
        iface_dir = os.path.join(usb_dir, "1-2:1.0", "0003:1D50:6181.0001")
        os.makedirs(iface_dir, exist_ok=True)
        with open(os.path.join(usb_dir, "idVendor"), "w", encoding="utf-8") as f:
            f.write("1d50\n")
        with open(os.path.join(usb_dir, "serial"), "w", encoding="utf-8") as f:
            f.write("E661998877665544\n")
        with open(os.path.join(iface_dir, "uevent"), "w", encoding="utf-8") as f:
            f.write("HID_ID=0003:00001D50:00006181\nHID_UNIQ=\n")
        os.makedirs(os.path.join(hid_root, "hidraw8"), exist_ok=True)
        os.symlink(iface_dir, os.path.join(hid_root, "hidraw8", "device"))
        assert read_hidraw_serial("/dev/hidraw8", sys_hidraw_root=hid_root) == "E661998877665544"

        # Case 3: Device has no iSerial -> must NOT inherit parent USB root hub PCI address
        hub_dir = os.path.join(td, "usb2")
        noser_dev = os.path.join(hub_dir, "2-1")
        noser_iface = os.path.join(noser_dev, "2-1:1.0", "0003:1D50:6181.0002")
        os.makedirs(noser_iface, exist_ok=True)
        with open(os.path.join(hub_dir, "idVendor"), "w", encoding="utf-8") as f:
            f.write("1d6b\n")
        with open(os.path.join(hub_dir, "serial"), "w", encoding="utf-8") as f:
            f.write("0000:00:14.0\n")
        with open(os.path.join(noser_dev, "idVendor"), "w", encoding="utf-8") as f:
            f.write("1d50\n")
        with open(os.path.join(noser_iface, "uevent"), "w", encoding="utf-8") as f:
            f.write("HID_ID=0003:00001D50:00006181\nHID_UNIQ=\n")
        os.makedirs(os.path.join(hid_root, "hidraw9"), exist_ok=True)
        os.symlink(noser_iface, os.path.join(hid_root, "hidraw9", "device"))
        assert read_hidraw_serial("/dev/hidraw9", sys_hidraw_root=hid_root) is None

    print("Self-test passed (64-byte status struct, commands, sysfs serial, and Linux hidraw ioctl numbers verified).")


def main() -> int:
    parser = argparse.ArgumentParser(description="brokeIO RP2040 USB HID control utility")
    parser.add_argument("-d", "--device", help="Explicit /dev/hidrawX path")
    parser.add_argument("--self-test", action="store_true", help="Run internal protocol unit tests")

    sub = parser.add_subparsers(dest="cmd")

    p_status = sub.add_parser("status", help="Read live firmware status and config")
    p_status.add_argument("--json", action="store_true", help="Output JSON")

    p_set = sub.add_parser("set", help="Update runtime config (optionally save to flash)")
    p_set.add_argument("--debounce-press", type=int, help="Press debounce in ms (0..50)")
    p_set.add_argument("--debounce-release", type=int, help="Release debounce in ms (0..50)")
    p_set.add_argument("--swap", type=int, choices=[0, 1], help="Swap 1P/2P pad lights (0 or 1)")
    p_set.add_argument(
        "--direct-marquee",
        type=int,
        choices=[0, 1],
        help="Mirror 1P/2P arrow presses onto MARQ1..4 in direct_lights modes (0 or 1)",
    )
    p_set.add_argument("--mode", help="Input mode name or number (0..7)")
    p_set.add_argument("--save", action="store_true", help="Persist changes to RP2040 flash")
    p_set.add_argument("--reboot", action="store_true", help="Reboot immediately if input mode changed")

    sub.add_parser("sweep", help="Trigger 1P->2P pad light orientation sweep")

    p_lights = sub.add_parser("lights", help="Switch pad lights between direct and host-controlled")
    lg = p_lights.add_mutually_exclusive_group(required=True)
    lg.add_argument("--direct", action="store_true", help="Clear host lights and enable step-responsive direct lights")
    lg.add_argument("--host", action="store_true", help="Switch back to host-controlled lights")

    p_sensors = sub.add_parser("sensors", help="Live 40-sensor monitor (all 4 sensors per panel)")
    p_sensors.add_argument("--interval", type=int, default=30, help="Refresh interval in ms (default: 30)")
    p_sensors.add_argument("--piu", action="store_true", help="Use PIU panel names (UL/UR/CN/DL/DR)")

    p_stats = sub.add_parser("stats", help="Read (or reset) 40-sensor hit/glitch telemetry and loop timing stats")
    p_stats.add_argument("--reset", action="store_true", help="Reset all telemetry counters")
    p_stats.add_argument("--json", action="store_true", help="Output JSON")
    p_stats.add_argument("--piu", action="store_true", help="Use PIU panel names (UL/UR/CN/DL/DR)")

    sub.add_parser("reboot", help="Reboot the brokeIO cleanly")
    sub.add_parser("bootsel", help="Reboot the brokeIO into RP2040 UF2 bootloader (RPI-RP2)")

    p_flash = sub.add_parser("flash", help="Reboot into BOOTSEL, mount RPI-RP2, and flash a .uf2 file")
    p_flash.add_argument("uf2", help="Path to piuio_pico.uf2")
    p_flash.add_argument("--mount-dir", help="Optional mount directory for RPI-RP2")
    p_flash.add_argument("--timeout", type=float, default=15.0, help="Wait timeout in seconds")

    args = parser.parse_args()

    if args.self_test:
        _self_test()
        return 0

    if not args.cmd:
        parser.print_help()
        return 1

    if args.cmd == "flash":
        cmd_flash(args.device, args.uf2, args.mount_dir, args.timeout)
        return 0

    fd, path = open_device(args.device)
    try:
        if args.cmd == "status":
            st = unpack_status(get_feature(fd))
            print_status(st, path, as_json=args.json)
        elif args.cmd == "set":
            mode_val = None
            if args.mode is not None:
                low = args.mode.strip().lower()
                if low in INPUT_MODE_BY_NAME:
                    mode_val = INPUT_MODE_BY_NAME[low]
                else:
                    mode_val = int(low)
            save_flag = args.save or (args.reboot and mode_val is not None)
            pkt = pack_set_config(
                input_mode=mode_val,
                swap_pad_lights=args.swap,
                debounce_press_ms=args.debounce_press,
                debounce_release_ms=args.debounce_release,
                direct_marquee_lights=args.direct_marquee,
                save_flash=save_flag,
                reboot_on_mode_change=args.reboot,
            )
            set_feature(fd, pkt)
            if not (args.reboot and mode_val is not None):
                time.sleep(0.08 if save_flag else 0.01)
                st = unpack_status(get_feature(fd))
                print_status(st, path)
            else:
                print("Config saved; rebooting brokeIO into new input mode...")
        elif args.cmd == "sweep":
            set_feature(fd, pack_simple_cmd(CMD_TRIGGER_SWEEP))
            print("Triggered 1P -> 2P pad light orientation sweep.")
        elif args.cmd == "lights":
            val = b"\x01" if args.direct else b"\x00"
            set_feature(fd, pack_simple_cmd(CMD_SET_DIRECT_LIGHTS, val))
            print("Enabled direct lights." if args.direct else "Enabled host-controlled lights.")
        elif args.cmd == "sensors":
            cmd_sensors(fd, path, args.interval, args.piu)
        elif args.cmd == "stats":
            cmd_stats(fd, path, as_json=args.json, piu_labels=args.piu, do_reset=args.reset)
        elif args.cmd == "reboot":
            set_feature(fd, pack_simple_cmd(CMD_REBOOT_NORMAL))
            print("Rebooting brokeIO...")
        elif args.cmd == "bootsel":
            set_feature(fd, pack_simple_cmd(CMD_REBOOT_BOOTSEL, b"BOOT"))
            print("Rebooting brokeIO into UF2 BOOTSEL mode (RPI-RP2)...")
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)
