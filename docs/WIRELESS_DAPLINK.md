# Wireless CMSIS-DAP

The tested probe is a Horco CMSIS-DAP with USB ID `ef1a:74e5` and serial
`3581740632`.

## Wiring

| Horco signal | MSPM0G3507 car board |
| --- | --- |
| TCK | PA20 / SWCLK |
| TMS | PA19 / SWDIO |
| RST | NRST |
| GND | GND |
| TX | PA11 / UART0 RX |
| RX | PA10 / UART0 TX |
| 3V3 | Target reference only; do not parallel two regulator outputs |

Remove the J-Link target connection before attaching the CMSIS-DAP. Do not let
two probes drive SWD, reset or UART TX at the same time.

## Stable Device Names

```text
probe-rs list display: ef1a:74e5-0:3581740632
CLI probe selector:   ef1a:74e5:3581740632
UART:                 /dev/ttyCMSIS-DAP
```

The kernel may renumber the UART between `/dev/ttyACM0` and
`/dev/ttyACM1`; use `/dev/ttyCMSIS-DAP` instead.

## Verified Commands

Identify the target:

```sh
probe-rs info \
  --probe ef1a:74e5:3581740632 \
  --chip MSPM0G3507 --protocol swd --speed 1000
```

Build and flash:

```sh
./tools/build.sh Debug
./tools/flash_cmsis_dap.sh
```

Open UART0:

```sh
picocom --nolock --noreset -b 115200 /dev/ttyCMSIS-DAP
```

## VS Code Tasks

Run `Tasks: Run Task` and select:

| Task | Purpose |
| --- | --- |
| `cmsis-dap-info` | Identify the MSPM0G3507 through SWD |
| `flash-cmsis-dap` | Build Debug firmware, then preverify/flash/verify |
| `reset-cmsis-dap` | Reset the target and let the firmware run |
| `serial-cmsis-dap` | Open UART0 at 115200 through `/dev/ttyCMSIS-DAP` |
| `imu-static-check-cmsis-dap` | Run the 60-second static IMU check |

Terminate `serial-cmsis-dap` before running the info, flash or reset tasks. The
debug and CDC UART interfaces cannot be used concurrently on this device.

This Horco device exposes debug and CDC UART as one composite USB device. Close
`picocom` before starting `probe-rs`; otherwise the debug interface may fail to
open. Reopen the UART after flashing.

Reset the target:

```sh
probe-rs reset \
  --probe ef1a:74e5:3581740632 \
  --chip MSPM0G3507 --protocol swd --speed 1000
```

## Validation

- Linux enumerated `Horco CMSIS-DAP ef1a:74e5` and the CDC ACM interface.
- `probe-rs info` identified the TI DPv2, Memory AP and Cortex-M0+ CoreSight
  components.
- `probe-rs download --preverify --verify` completed against the current ELF.
- `probe-rs reset` completed and the firmware returned to safe `IDLE` operation.
- UART0 returned valid `status`, `imu`, `buttons` and `uartstat` responses at
  115200 8-N-1 with no UART0 drops or overruns.

`--connect-under-reset` currently fails during MSPM0 AP type handling. Use the
verified normal reset workflow; under-reset attach remains a tool compatibility
limitation rather than a requirement for ordinary development.
