# BMI088 Lateral Controller

## Goal and Boundary

The controller targets smooth recovery from an OUT1/OUT7 line offset at
`0.45 m/s`, with stable center entry no later than `0.33 m`. It is implemented
as a host-testable 100 Hz module in `Control/lateral_controller.*` and is used by
both ordinary line mode and the straight segments of the E25 mission.

The checked-in values are the third hardware candidate. They combine five
historical `0.45 m/s` traces, the successful complete-course `0.12 m/s` trace
and the failed complete-course `0.45 m/s` trace. The measured OUT1-to-OUT7
center span is `80 mm`, so adjacent sensor pitch is `13.333333 mm`.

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
speed_scale = clamp(abs(v) / 0.45, 1.00, 1.20)
recovery    = smoothstep(clamp((abs(filtered_front) / pitch - 0.50) / 1.50))
lookahead   = lerp(center_lookahead, outer_lookahead, recovery) * speed_scale
heading_lim = max_heading * lerp(0.40, 1.00, recovery)
max_w       = configured_max_w * lerp(5/6, 1.00, recovery)

heading_offset = clamp(
    atan2(lateral_gain * predicted_offset, lookahead),
    +/-heading_lim)

yaw_target  = wrap(segment_yaw + heading_offset)
yaw_error   = wrap(yaw_target - yaw)
rate_target = clamp(heading_kp * yaw_error, +/-max_w / (1 + rate_kp))

w_raw = rate_target + rate_kp * (rate_target - filtered_gyro_z)
w     = clamp_and_asymmetrically_slew(w_raw)
```

At OUT4 and small OUT3/OUT5 transitions the controller therefore uses the long
lookahead, 40% heading limit, 5/6 angular limit and slower reversal. From two
sensor pitches outward it smoothly reaches the original recovery envelope.
The blend uses filtered line position rather than Yaw, so a centered vehicle
with residual heading error cannot accidentally select the aggressive mode.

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

## Current Hardware Candidate

| Parameter | Value |
| --- | ---: |
| sensor pitch | `13.333333 mm` (measured) |
| sensor-to-wheel-axis distance | `70 mm` |
| reference speed | `0.45 m/s` |
| outer-recovery lookahead | `75 mm` |
| center lookahead (`line_lookahead`) | `220 mm` |
| lateral gain (`line_kp`) | `1.40` |
| maximum heading offset | `15 degrees` |
| heading gain | `3.0 1/s` |
| yaw-rate feedback gain | `1.50` |
| maximum angular command | `1.20 rad/s` |
| outer angular-command slew | `20 rad/s^2` |
| center rise / reversal slew | `10 / 7 rad/s^2` |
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
Five existing `0.45 m/s` offset logs and the first complete-course low-speed
trace produced:

| Model | tau (s) | gain | bias (rad/s) |
| --- | ---: | ---: | ---: |
| offset r1 | 0.169 | 1.270 | -0.104 |
| damped r2 | 0.230 | 1.302 | -0.074 |
| heading r3 | 0.205 | 1.317 | -0.116 |
| heading r4 | 0.218 | 1.222 | -0.081 |
| right-offset r4 | 0.298 | 1.768 | -0.155 |
| complete-course `0.12 m/s` | 0.071 | 0.585 | -0.015 |
| failed complete-course `0.45 m/s` | 0.136 | 1.063 | -0.059 |
| historical combined | 0.265 | 1.500 | -0.119 |
| first six combined | 0.078 | 0.634 | -0.020 |

The new physical `0.45 m/s` model retains the line from OUT1/OUT1.5/OUT6.5/OUT7,
does not cross the opposite outer sensor and enters center by `0.315 m`.
A centered `20 degree/s` Yaw-rate disturbance remains below `0.75 degree`,
uses less than `0.50 rad/s` and makes at most one strong command reversal in
the host replay. Two older asymmetric extreme cases reach `0.3375..0.3465 m`;
the separate slow-response historical envelope remains bounded by `0.36 m`.

The failed `0.45 m/s` complete-course attempt exposed the decisive central
limit cycle: Yaw standard deviation `1.89 degrees`, `21.3 degrees/s` gyro RMS,
ten command reversals in two seconds and repeated `+/-1.20 rad/s` saturation.
The position-scheduled envelope addresses that measured failure without
weakening the actual-car OUT1/OUT7 recovery beyond the `0.33 m` target.

These simulations establish a safer first candidate, not physical proof. They
do not model tire slip, battery voltage, floor friction, line width, sensor
latency or motor dead zones exactly.

## Prepared First Validation

No step below is authorized merely by this document; each movement still needs
an explicit on-site safety confirmation.

1. Flash and reset, then verify fresh telemetry, `IDLE`, ESTOP clear, BMI088
   ready, zero targets/duties and the expected tuning revision/values.
2. On a centered clear straight, run `0.45 m/s` for two seconds. Reject any
   repeated full-amplitude reversal, line loss or growing snake motion.
3. If the bounded straight passes, run one complete counter-clockwise lap at
   `0.45 m/s` with automatic logging and stop/fault cleanup.
4. Confirm all four distance-gated corners complete and compare straight Yaw,
   gyro RMS, command reversals and lap time against the failed high-speed log.

Relevant telemetry fields are documented in `DIAGNOSTIC_PROTOCOL.md`; the web
page, `e25ctl watch` and log analysis all expose the same controller state.
