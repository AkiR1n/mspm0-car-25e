# E25 Diagnostic Protocol v1

The diagnostic stream is intended for the PC/Radxa web control center. Human
UART commands remain ASCII text. Binary telemetry is disabled after reset and
must be explicitly enabled, so an ordinary terminal remains usable.

## Framing

Each binary packet is:

```text
00 | COBS(header + payload + CRC16) | 00
```

The decoded little-endian header is:

| Offset | Size | Field |
| ---: | ---: | --- |
| 0 | 1 | magic `0xE2` |
| 1 | 1 | protocol version `1` |
| 2 | 1 | device: car `1`, gimbal `2`, vision `3` |
| 3 | 1 | message type |
| 4 | 2 | sequence |
| 6 | 4 | device monotonic timestamp in ms |
| 10 | 2 | payload length |
| 12 | N | payload |
| 12+N | 2 | CRC16-CCITT-FALSE over header and payload |

CRC parameters are polynomial `0x1021`, init `0xFFFF`, xorout `0`, no
reflection. COBS plus the zero delimiter permits split/concatenated packet
recovery even when ordinary console text appears on the same UART.

## Car Commands

```text
diag,hello         send one capability frame
diag,once          send one car telemetry frame
diag,stream,<1..50> enable periodic telemetry
diag,off           disable periodic telemetry
```

Motion and mode commands remain the existing watchdog-protected text commands
in v1. A control-center adapter must never assume that a successful serial
write means the command was accepted; it waits for the resulting state or text
acknowledgement and sends `stop` on lease loss.

## Car Telemetry Payload

Message type `16`, fixed 188-byte payload. The protocol envelope permits up to
192 payload bytes. Control-center decoders retain read-only compatibility with
the earlier 100-, 128-, 132- and 136-byte layouts:

| Offset | Type | Meaning |
| ---: | --- | --- |
| 0..3 | `u8` | app mode, ESTOP, command enabled, command type |
| 4..8 | `u8` | IMU ready, line detected/bits, E25 state/fault |
| 9..12 | `u8` | target/completed laps, vertex, button mask |
| 13 | `u8` | E25 corner-navigation state in low nibble, fault in high nibble |
| 14 | `i16` | line position |
| 16..35 | `u32` | uptime, IMU faults, E25 elapsed/vertices, stop count |
| 36,44 | `i64` | left and right logical encoder counts |
| 52,56 | `f32` | requested chassis linear/angular speed |
| 60..80 | `f32` | wheel targets, measured speeds and duties |
| 84,88 | `f32` | yaw degrees and gyro Z degrees/s |
| 92,96 | `f32` | E25 phase and requested speed |
| 100,104,108 | `f32` | lateral gain plus legacy line Ki/Kd compatibility values |
| 112 | `f32` | active line-controller maximum angular output in rad/s |
| 116 | `f32` | active right-wheel forward target scale |
| 120 | `f32` | active E25 cruise speed in m/s |
| 124 | `u32` | active volatile-tuning revision |
| 128 | `f32` | yaw-rate feedback gain (`line_gyro_damping`) |
| 132 | `f32` | heading-error gain in 1/s |
| 136 | `f32` | assumed physical sensor pitch in mm |
| 140 | `f32` | lateral lookahead in m |
| 144 | `f32` | maximum heading offset in degrees |
| 148,152 | `f32` | filtered front-array and predicted lateral offsets in m |
| 156 | `f32` | active E25 side/ordinary-line Yaw reference in degrees |
| 160,164,168 | `f32` | heading offset, target Yaw and Yaw error in degrees |
| 172,176 | `f32` | target yaw rate and yaw-rate error in degrees/s |
| 180 | `f32` | line-observation confidence in `0..1` |
| 184 | `f32` | final slew-limited angular command in rad/s |

The frame sequence detects drops. Device time aligns samples from one MCU;
the control center also records host receive time for cross-device plots.
