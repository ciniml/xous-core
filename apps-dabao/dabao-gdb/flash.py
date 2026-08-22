#!/usr/bin/env python3
"""One-shot flash-and-run automation for the dabao board.

Resets the board into the boot1 bootloader (via an FT232H whose RTS# pin is
wired to the reset button), streams one or more UF2 images over the
bootloader's USB-CDC console, then boots the application.

Prerequisites:
  - `bootwait` enabled in boot1 (one-time: enter the bootloader with PROG held
    and type `bootwait`), so a plain reset parks the board in the bootloader.
  - FT232H RTS# (ADBUS2) -> reset line, GND -> GND. RTS asserted drives the
    pin low, which is electrically the same as holding the reset button.
  - python3 + pyserial. No other dependencies.

Typical use:
  ./flash.py target/riscv32imac-unknown-xous-elf/release/apps.uf2
  ./flash.py --no-reset loader.uf2 xous.uf2 apps.uf2   # already in bootloader
"""

import argparse
import base64
import glob
import re
import struct
import sys
import time

import serial

BOOT1_GLOB = "/dev/serial/by-id/usb-Baochip_Baochip-1x_*"
APP_GLOB = "/dev/serial/by-id/usb-Baochip_Dabao_*"
UF2_MAGIC_START = 0x0A324655
UF2_MAGIC_END = 0x0AB16F30
RETRIES_PER_BLOCK = 3
RESPONSE_TIMEOUT = 1.0


def pulse_reset(ftdi_port):
    """Pulse the reset line low via the FT232H's RTS# pin."""
    f = serial.Serial()
    f.port = ftdi_port
    # preset both modem lines deasserted so open() doesn't glitch reset
    f.rts = False
    f.dtr = False
    f.open()
    f.rts = True  # RTS# pin low = reset asserted
    time.sleep(0.1)
    f.rts = False
    f.close()


def wait_for_port(pattern, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        hits = glob.glob(pattern)
        if hits:
            time.sleep(1.0)  # let udev finish setting up the node
            return hits[0]
        time.sleep(0.2)
    return None


def wait_wrote_response(ser, size, addr):
    """Wait for boot1's 'Wrote <size> to <addr>' confirmation."""
    t0 = time.time()
    buf = b""
    while time.time() - t0 < RESPONSE_TIMEOUT:
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            m = re.search(rb"Wrote\s+(\d+)\s+to\s+(0x[0-9a-fA-F]+)", buf)
            if m:
                got = (int(m.group(1)), int(m.group(2), 16))
                return got == (size, addr), f"got {got[0]}B@{got[1]:#x}"
    return False, "timeout"


def send_uf2(ser, path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) % 512 != 0:
        raise ValueError(f"{path}: size {len(data)} is not a multiple of 512")
    blocks = [data[i : i + 512] for i in range(0, len(data), 512)]
    print(f"sending {path}: {len(blocks)} blocks")
    t_start = time.time()
    for i, block in enumerate(blocks):
        magic_start, = struct.unpack("<I", block[0:4])
        magic_end, = struct.unpack("<I", block[508:512])
        if magic_start != UF2_MAGIC_START or magic_end != UF2_MAGIC_END:
            raise ValueError(f"{path}: bad UF2 magic in block {i}")
        addr, size = struct.unpack("<II", block[12:20])
        # boot1's repl takes blocks as a base64-encoded `uf2` command
        message = b"uf2 " + base64.b64encode(block) + b"\r"
        for attempt in range(RETRIES_PER_BLOCK):
            ser.reset_input_buffer()
            ser.write(message)
            ser.flush()
            ok, detail = wait_wrote_response(ser, size, addr)
            if ok:
                break
            print(f"\nblock {i} attempt {attempt + 1} failed: {detail}")
        else:
            raise RuntimeError(f"{path}: block {i} failed after {RETRIES_PER_BLOCK} attempts")
        done = i + 1
        if done % 25 == 0 or done == len(blocks):
            rate = done * 512 / (time.time() - t_start) / 1024
            print(f"\r  {done}/{len(blocks)} blocks ({rate:.0f} KiB/s)", end="", flush=True)
    print()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("uf2", nargs="+", help="UF2 file(s) to flash, in order")
    ap.add_argument("--ftdi", default="/dev/serial/by-id/usb-0403_6014-if00-port0", help="FT232H serial port (reset control)")
    ap.add_argument("--no-reset", action="store_true", help="skip reset (already in bootloader)")
    ap.add_argument("--no-boot", action="store_true", help="stay in bootloader after flashing")
    ap.add_argument("--timeout", type=float, default=20.0, help="enumeration wait in seconds")
    args = ap.parse_args()

    if not args.no_reset:
        print(f"pulsing reset via {args.ftdi} RTS#")
        pulse_reset(args.ftdi)

    port = wait_for_port(BOOT1_GLOB, args.timeout)
    if not port:
        sys.exit("error: bootloader CDC did not enumerate (is bootwait enabled?)")
    print(f"bootloader console: {port}")

    with serial.Serial(port, 115200, timeout=0.05) as ser:
        # echo interferes with response parsing; send twice like uf2send.py does
        for _ in range(2):
            ser.write(b"localecho off\r")
            ser.flush()
            time.sleep(0.1)
        ser.reset_input_buffer()
        for path in args.uf2:
            send_uf2(ser, path)
        if not args.no_boot:
            print("booting application")
            ser.write(b"boot\r")
            ser.flush()

    if not args.no_boot:
        app = wait_for_port(APP_GLOB, args.timeout)
        if not app:
            sys.exit("error: application did not enumerate after boot")
        print(f"application up: {app}")


if __name__ == "__main__":
    main()
