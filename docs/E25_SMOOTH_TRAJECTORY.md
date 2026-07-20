# E25 smooth trajectory baseline

## Preserved variants

The hardware-tested entry variants remain independently buildable:

| Variant | Branch | Worktree | Baseline commit |
| --- | --- | --- | --- |
| A, encoder-matched entry | `tune/e25-vertex-entry-baseline` | `/home/aki/CAR_2025/mspm0-car-25e-entry-baseline` | `d2f9abd` |
| B, tiered handoff | `tune/e25-reacquire-handoff` | `/home/aki/CAR_2025/mspm0-car-25e-tiered` | `e5aed3c` |
| Smooth candidate | `feature/e25-smooth-trajectory` | `/home/aki/CAR_2025/mspm0-car-25e` | based on `e5aed3c` |

The control-center switch helper accepts `baseline`, `tiered`, or `smooth`.

## Control structure

The smooth candidate keeps B's marker detector, IMU turn controller,
`ALIGN_LINE`, and `EDGE_RECOVER`.  Encoder distance may only schedule speed;
it cannot emit a corner event.  A valid gray-sensor marker remains the only
normal turn trigger.

During `TRACK`, the planner computes a braking envelope from the learned
per-segment marker distance:

```text
v_limit = sqrt(v_entry^2 + 2 * comfort_decel * remaining_distance)
```

The command follows this envelope through acceleration and jerk limits.  At a
marker, the current planned linear speed is captured and blended to the
rolling-turn speed during the existing 100 ms curvature ramp.  Safety stops
remain immediate and do not pass through the comfort planner.

Default candidate parameters:

| Parameter | Default |
| --- | ---: |
| Nominal marker distance | 0.96 m |
| Entry speed | 0.26 m/s |
| Comfort deceleration | 0.90 m/s^2 |
| Maximum acceleration | 1.20 m/s^2 |
| Maximum jerk | 4.0 m/s^3 |
| Jerk/deceleration reserve | 0.16 m |
| Marker learning factor | 0.20 |

Marker learning is independent for the four sides and clamps observations to
`0.85..1.08 m`; one bad observation therefore cannot move the estimate outside
the detector's physical search region.

## Runtime tuning

The new parameters are volatile and can be changed only while the MCU is IDLE
with both wheels stopped:

```sh
e25ctl tune set e25_entry_speed 0.26 --yes
e25ctl tune set e25_comfort_decel 0.90 --yes
e25ctl tune set e25_max_jerk 4.0 --yes
e25ctl tune set e25_marker_distance 0.96 --yes
e25ctl tune set e25_braking_margin 0.16 --yes
```

The telemetry stream publishes speed limit, planned acceleration, planned
jerk, marker remaining distance, learned marker distance, BMI088 pitch,
gyro-y, and accel-x.  The CLI, live car page, and log analyzer expose these
fields.

## Hardware validation order

1. Flash `smooth`, wait for `imu_fault=0`, and verify IDLE/zero wheel speed.
2. Run a straight-line bounded braking test before enabling a corner.
3. Compare visible pitch, `gyro_y_dps`, `accel_x_mps2`, planned acceleration,
   and planned jerk against the A/B behavior.
4. Run one corner repeatedly and verify marker entry speed is `0.23..0.28 m/s`
   without a command discontinuity.
5. Run three one-lap trials, then one four-lap stress test.

Initial acceptance targets are a `10..12 s` lap, 16/16 fault-free corners,
approximately `90..91 degrees` per turn, no visible forward pitch impulse,
normal planned deceleration no greater than `0.90 m/s^2`, and planned jerk no
greater than `4.0 m/s^3`.

The host tests additionally simulate four unequal marker distances (`0.90`,
`1.04`, `0.94`, and `1.01 m`).  With a representative `0.81 s` turn, the
selected limits remain inside the requested one-lap time envelope while every
20 ms step is checked against the acceleration and jerk limits.

## Runtime resource check

The larger diagnostic snapshot exposed that the original OLED task stack had
no remaining call-chain margin.  The smooth branch allocates 512 words to the
display task and enables per-task stack high-water reporting.  After boot and
again after a full lap, run:

```sh
cd /home/aki/CAR_2025/e25-control-center
.venv/bin/e25ctl taskstat
```

The response includes free heap plus `free_words` and `free_bytes` for every
live task.  A zero display, app, or console high-water result fails static
acceptance and the vehicle must not be started.
