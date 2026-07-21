# E25 stable baseline

Current baseline tag: `e25-stable-jerk92-5lap-20260721`

The current baseline combines jerk-aware straight-line braking with a
`92 degree` IMU turn target. It completed five consecutive `0.75 m/s` E25
laps with all 20 corners reacquired in the central OUT3..OUT5 region.

## Safety defaults and validated runtime tuning

The firmware intentionally boots with conservative tuning. A fresh reset or
flash does **not** enable the validated race speed.

| Field | Boot-safe default | Validated five-lap value |
| --- | ---: | ---: |
| E25 cruise speed | `0.12 m/s` | `0.75 m/s` |
| Rolling-turn speed | `0.20 m/s` | `0.233 m/s` |
| Rolling-turn radius | `0.075 m` | `0.070 m` |
| Turn-exit speed | `0.12 m/s` | `0.18 m/s` |
| Corner-entry speed | `0.26 m/s` | `0.26 m/s` |
| Comfort deceleration | `0.90 m/s^2` | `0.90 m/s^2` |
| Maximum jerk | `4.0 m/s^3` | `4.0 m/s^3` |
| Marker distance | `0.96 m` | `0.96 m` |
| Static braking margin | `0.16 m` | `0.16 m` |

The `0.233 / 0.070` pair preserves approximately the same `3.33 rad/s`
rolling angular rate as `0.25 / 0.075` while remaining below the firmware's
`3.40 rad/s` safety limit.

Load the validated values only while the vehicle is stopped:

```sh
cd /home/aki/CAR_2025/e25-control-center
.venv/bin/e25ctl tune set e25_cruise 0.75 --yes
.venv/bin/e25ctl tune set e25_turn_speed 0.233 --yes
.venv/bin/e25ctl tune set e25_turn_radius 0.070 --yes
.venv/bin/e25ctl tune set e25_exit_speed 0.18 --yes
```

Restore the safe runtime values after testing:

```sh
.venv/bin/e25ctl tune set e25_cruise 0.12 --yes
.venv/bin/e25ctl tune set e25_turn_speed 0.20 --yes
.venv/bin/e25ctl tune set e25_turn_radius 0.075 --yes
.venv/bin/e25ctl tune set e25_exit_speed 0.12 --yes
```

## Compiled corner configuration

- Marker: contiguous OUT1..OUT3 accumulation; contiguous `0x1F` is accepted
  inside the encoder search window, while `0x3F`, `0x7F`, and non-contiguous
  five-sensor patterns are rejected.
- Search window: `0.65..1.10 m` from the previous vertex.
- Approach profile: `0.75 m/s` begins ramping at `0.65 m`, reaches
  `0.35 m/s` at `0.90 m`, and reaches `0.30 m/s` at `0.96 m`.
- Turn target: `92 degrees`, tolerance `+/-3 degrees` and final tolerance
  `+/-2 degrees`.
- Straight-line braking predicts the distance required to reverse the current
  acceleration under the jerk limit before applying comfort deceleration.
- Rolling brake-response estimate: `0.180 s`.
- Reacquisition position tolerance: `+/-0.45` normalized sensor span.
- Reacquisition completion accepts OUT3, OUT4, OUT5 and central adjacent
  pairs, but rejects OUT2 and OUT1+OUT2 (`0x02/0x03`).
- Reacquisition confirmation: `40 ms`; maximum completion yaw rate:
  `12 degrees/s`.
- Sensor array span: `80 mm`; sensor-to-axle offset: approximately `70 mm`;
  wheel-center track width: approximately `120 mm`.

The current line-controller runtime values are `kp=1.4`, `ki=0`, `kd=0`,
`max_w=1.2 rad/s`, gyro damping `1.5`, heading gain `3.0`, lookahead
`0.22 m`, maximum heading offset `15 degrees`, and right-forward scale
`0.975`.

## Acceptance evidence

Primary current log:

```text
/home/aki/CAR_2025/e25-control-center/logs/
e25-smooth-jerk-aware-turn92-5lap-r1.jsonl
```

Result:

- Five laps and 20/20 corners completed without a mission or navigation fault.
- Cumulative lap completion times: `12.081`, `25.180`, `38.761`, `51.341`,
  and `64.381 s`; CLI completion time was `64.59 s`.
- Twelve handoffs used OUT4 (`0x08`), three used OUT3 (`0x04`), four used
  OUT5 (`0x10`), and one used OUT3+OUT4 (`0x0C`).
- No handoff used OUT1, OUT2, OUT6, or OUT7.
- Completed turns ranged from `90.16` to `91.85 degrees`, with a mean of
  `90.66 degrees`.
- Stop response: `0.504 s`; coast: `37.2 mm`.

The previous four-lap baseline is tagged `e25-stable-4lap-20260720`; its
primary evidence log is:

```text
e25-four-laps-five-sensor-turn91-radius070-reacquire045-r1.jsonl
```

It completed 16/16 corners in approximately `10.90`, `10.42`, `10.61`, and
`10.72 s` per lap, before the jerk-aware multi-lap speed-stability work.

## Reproduction

After loading the validated runtime tuning, confirm the complete five-lap
course is clear and OUT4 is stable before running:

```sh
cd /home/aki/CAR_2025/e25-control-center
./tools/run_e25_smooth_lap.sh \
  --yes \
  --laps 5 \
  --duration 75 \
  --log e25-smooth-jerk-aware-turn92-5lap-repeat
```

The next bottom-chassis optimization must branch from this baseline and change
one variable at a time. The current jerk-aware profile is deliberately
conservative at roughly `12.6..13.6 s` per lap; reducing that time must not
reintroduce the multi-lap entry-speed escalation that this baseline removes.
