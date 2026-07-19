# BMI088 Lateral Controller

## Goal and Boundary

The controller targets smooth recovery from an OUT1/OUT7 line offset at
`0.45 m/s`, with stable center entry no later than `0.33 m`. It is implemented
as a host-testable 100 Hz module in `Control/lateral_controller.*` and is used by
both ordinary line mode and the straight segments of the E25 mission.

The checked-in values are a first-hardware candidate derived from existing
vehicle logs. They have not yet been flashed or dynamically accepted. The
assumed adjacent sensor-center pitch is `10 mm`; this is the most important
remaining physical measurement.

## Sign Convention and Observation

- Positive line position means that the line is on the vehicle-left side
  (OUT1 direction).
- Positive Yaw, gyro Z and angular command mean counter-clockwise/left turn.
- The seven digital sensors are positions `-3..+3` pitches. Simultaneously
  active contiguous sensors contribute their centroid, preserving half-pitch
  transitions without pretending that the sensors are analog.

The filtered physical front-array offset is:

```text
front_offset = line_position_normalized * 3 * sensor_pitch
```

With `heading_error = wrap(yaw - segment_yaw)`, the controller forms a
predictive correction signal:

```text
predicted_offset = front_offset - sensor_forward * sin(heading_error)
```

This value deliberately predicts the developing error while the vehicle is
already rotating. It is not claimed to be a direct measurement of the axle
position, which is why telemetry calls it `compensated_offset`.

## Cascaded Control

```text
seven-point line centroid
          |
physical offset + 70 mm heading prediction
          |
desired heading offset (bounded)
          |
segment Yaw + desired offset
          |
heading error -> desired yaw rate
          |
BMI088 gyro-Z yaw-rate feedback
          |
bounded and slew-limited angular command
          |
differential wheel-speed loops
```

The equations are:

```text
speed_scale = clamp(abs(v) / 0.45, 0.60, 1.20)
lookahead   = max(min_lookahead, configured_lookahead * speed_scale)

heading_offset = clamp(
    atan2(lateral_gain * predicted_offset, lookahead),
    +/-max_heading_offset)

yaw_target  = wrap(segment_yaw + heading_offset)
yaw_error   = wrap(yaw_target - yaw)
rate_target = clamp(heading_kp * yaw_error,
                    +/-max_w / (1 + rate_kp))

w_raw = rate_target + rate_kp * (rate_target - filtered_gyro_z)
w     = clamp_and_slew(w_raw)
```

Ordinary line mode captures the current Yaw on entry. E25 captures one mission
origin Yaw and supplies these fixed side references:

```text
segment_yaw = mission_origin_yaw + 90 degrees * completed_vertices
```

Consequently, one imperfect corner does not redefine the reference for all
later sides.

## Safety and Reset Rules

The controller returns an invalid output and the control task stops the chassis
when any of these conditions is true:

- no line is detected;
- the active pattern is non-contiguous, empty or wider than four sensors;
- BMI088 is not ready or reports a fault;
- any required input/configuration value is non-finite;
- the command is disabled, stale or ESTOP is latched.

Filters, captured references and the previous angular command are reset when
line command ownership begins or ends, after invalid input, and after a tuning
revision. This prevents stale steering from reappearing after a stop.

## First-Hardware Candidate

| Parameter | Value |
| --- | ---: |
| sensor pitch | `10 mm` (assumption; measure before acceptance) |
| sensor-to-wheel-axis distance | `70 mm` |
| reference speed | `0.45 m/s` |
| minimum lookahead | `60 mm` |
| configured lookahead | `75 mm` |
| lateral gain (`line_kp`) | `1.40` |
| maximum heading offset | `18 degrees` |
| heading gain | `6.5 1/s` |
| yaw-rate feedback gain | `1.25` |
| maximum angular command | `1.30 rad/s` |
| angular-command slew | `20 rad/s^2` |
| line filter time constant | `50 ms` |
| gyro filter time constant | `12 ms` |

`line_ki` and `line_kd` remain in the tuning/telemetry layout only for backward
compatibility. They do not participate in this controller.

## Offline Evidence

The control-center model fits the logged relationship

```text
dr/dt = (-r + gain * w + bias) / tau
```

using unwrapped Yaw, a centered Yaw-rate estimate, discrete state transitions,
MAD outlier rejection and command alignment at the current centered sample.
Five existing `0.45 m/s` offset logs produced:

| Model | tau (s) | gain | bias (rad/s) |
| --- | ---: | ---: | ---: |
| offset r1 | 0.169 | 1.270 | -0.104 |
| damped r2 | 0.230 | 1.302 | -0.074 |
| heading r3 | 0.205 | 1.317 | -0.116 |
| heading r4 | 0.218 | 1.222 | -0.081 |
| right-offset r4 | 0.298 | 1.768 | -0.155 |
| combined | 0.265 | 1.500 | -0.119 |

For every per-log and combined model, starts at `OUT1`, `OUT1.5`, `OUT6.5` and
`OUT7` retain the line, do not cross the opposite outer sensor, and stably enter
center before `0.239 m`. The firmware regression suite also includes a slower,
lower-gain historical envelope and remains below about `0.261 m`.

An auxiliary geometry sensitivity sweep varied true pitch by +/-10% and the
70 mm distance by +/-5 mm. Of 216 combinations, two quantized cases entered at
`0.333 m` instead of `0.330 m`; this is why measuring the real sensor pitch is a
required pre-test step rather than an optional refinement.

These simulations establish a safer first candidate, not physical proof. They
do not model tire slip, battery voltage, floor friction, line width, sensor
latency or motor dead zones exactly.

## Prepared First Validation

No step below is authorized merely by this document; each movement still needs
an explicit on-site safety confirmation.

1. Measure adjacent sensor centers and set `line_sensor_pitch_mm` while stopped
   if the result is not `10 mm`.
2. Flash and reset, then verify fresh telemetry, `IDLE`, ESTOP clear, BMI088
   ready, zero targets/duties and the expected tuning revision/values.
3. With wheels lifted, verify OUT1 requests a positive/left angular correction
   and OUT7 requests a negative/right correction at `0.05 m/s`.
4. On a clear straight with at least `1.2 m` available, run separate bounded
   `0.45 m/s`, `2 s` tests from OUT1 and OUT7 while recording JSONL.
5. Accept only if neither run loses the line or crosses the opposite outer
   sensor, stable center entry is at most `0.33 m`, and the final heading/rate
   conditions are within `3 degrees` and `5 degrees/s`.

Relevant telemetry fields are documented in `DIAGNOSTIC_PROTOCOL.md`; the web
page, `e25ctl watch` and log analysis all expose the same controller state.
