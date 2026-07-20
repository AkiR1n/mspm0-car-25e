# E25 four-lap stable baseline

Baseline tag: `e25-stable-4lap-20260720`

This baseline is the first configuration that completed four consecutive
`0.75 m/s` E25 laps with all 16 corners reacquired near the center of the
seven-sensor array.

## Safety defaults and validated runtime tuning

The firmware intentionally boots with conservative tuning. A fresh reset or
flash does **not** enable the validated race speed.

| Field | Boot-safe default | Validated four-lap value |
| --- | ---: | ---: |
| E25 cruise speed | `0.12 m/s` | `0.75 m/s` |
| Rolling-turn speed | `0.20 m/s` | `0.233 m/s` |
| Rolling-turn radius | `0.075 m` | `0.070 m` |
| Turn-exit speed | `0.12 m/s` | `0.18 m/s` |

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
- Turn target: `91 degrees`, tolerance `+/-3 degrees`.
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

Primary log:

```text
/home/aki/CAR_2025/e25-control-center/logs/
e25-four-laps-five-sensor-turn91-radius070-reacquire045-r1.jsonl
```

Result:

- Four laps and 16/16 corners completed without a mission or navigation fault.
- Lap completion times: approximately `10.90`, `10.42`, `10.61`, `10.72 s`.
- Fourteen handoffs used OUT4 (`0x08`); the other two used `0x18` and `0x10`.
- No handoff used the rejected `0x02/0x03` patterns.
- Mean completed turn: `88.55 degrees`.
- Stop response: `0.404 s`; coast: `30.5 mm`.

The immediately preceding wide-tolerance comparison is:

```text
e25-four-laps-five-sensor-marker-staged035-final030-turn91-radius070-r1.jsonl
```

It also completed four laps, but most corners handed off on `0x02/0x03`.

## Reproduction

After loading the validated runtime tuning, confirm the complete four-lap
course is clear and OUT4 is stable before running:

```sh
cd /home/aki/CAR_2025/e25-control-center
.venv/bin/e25ctl e25 run \
  --laps 4 \
  --duration 50 \
  --settle 1 \
  --interval 0.05 \
  --log e25-four-laps-baseline-repeat \
  --yes
```

The next optimization must branch from this baseline and change one variable
at a time. The first target is the slight delay between centered reacquisition
and acceleration onto the new straight; marker recognition, turn geometry,
and the `+/-0.45` position acceptance rule should remain unchanged initially.
