# dabao-gdb

Turns a dabao board into a standalone SWD debug probe that speaks the GDB
Remote Serial Protocol over its USB CDC-ACM port. GDB attaches to it directly —
no OpenOCD or probe-rs in between.

## Wiring

| dabao pin | SWD signal |
|---|---|
| PB1 | SWCLK |
| PB2 | SWDIO |
| PB3 | nRESET |
| GND | GND |

The pins are defined at the top of [src/main.rs](src/main.rs); change the
constants there to move them. PB13/PB14 (console UART) and PC13 (USB SE0 /
`PROG`) are reserved by the bootloader and must not be used.

## Building

This app depends on the [rust-dap](https://github.com/ciniml/rust-dap) tree
being checked out next to `xous-core` on the `gdb-server-core-extract` branch
(the `gdb-server-core` crate is not on `main` yet), since the debugger stack
(`rust-dap`, `arm-debug`, `gdb-server-core`) is consumed through relative path
dependencies.

```shell
cargo xtask dabao dabao-gdb
```

Copy the resulting `loader.uf2`, `xous.uf2`, and `apps.uf2` from
`target/riscv32imac-unknown-xous-elf/release/` onto the `BAOCHIP` volume.

Target chip families are selected by cargo feature. The default build enables
auto-detection across all of them (RP2040, nRF52, nRF54L); build with e.g.
`--no-default-features --features gdb-target-nrf52` for a single-family probe.

## Using

```shell
gdb-multiarch -ex 'target remote /dev/ttyACM0' \
              -ex 'set architecture armv4t' \
              -ex 'info registers'
```

The probe connects and halts the target before the first session, so GDB
attaches to a stopped core. `monitor help` lists the available monitor
commands (target reset, RTT bridging, nRF approtect/erase_all).

### RTT

The board's USB stack has no spare endpoint for a second CDC port (the
bao1x core has 4 IN + 4 OUT endpoints, all taken by HID + the RSP port), so
the RTT terminal is carried on the RSP channel instead: while the target
runs, up-channel text is forwarded to GDB as console output (`O` packets)
and shows up in the GDB window in real time.

```
(gdb) monitor rtt scan              # find the control block in target RAM
(gdb) monitor rtt attach 0x20000408
(gdb) continue                      # RTT lines print here while running
(gdb) monitor rtt dump              # while halted: drain what accumulated
```

Only target -> host is bridged; there is no down channel on this board.

## Flashing automatically

[flash.py](flash.py) reflashes and reboots the board in one shot — no button
presses, no MSC mounting:

```shell
./flash.py ../../target/riscv32imac-unknown-xous-elf/release/apps.uf2
```

It pulses the board's reset line via an FT232H (RTS# / ADBUS2 wired to the
reset button, common GND), waits for the boot1 bootloader to enumerate,
streams the UF2 over the bootloader's USB-CDC console (`uf2` command,
base64 blocks with per-block acks), then issues `boot`. Requires `bootwait`
to be enabled once in boot1 (enter the bootloader with PROG held, type
`bootwait`), so that a plain reset parks the board in the bootloader.
Only needs python3 + pyserial. `--no-reset` / `--no-boot` skip either end
of the cycle.

## Console

The RSP channel claims the USB serial port exclusively, so the Xous log console
cannot use USB while this app runs. Watch the log on the physical UART instead:
PB14 = TX, PB13 = RX, 3.3 V, 1,000,000 baud.

## Performance

Each SWD edge is an IPC round-trip to `bao1x-hal-service`, which puts SWCLK in
the low kHz. SWD is static, so this is correct but slow — enough to validate
register access, halt/resume, breakpoints, and flashing. Speeding it up means
mapping the IOX registers into this process to skip the IPC, or offloading the
bit sequence to a BIO core (the analogue of the RP2040 PIO transport).
