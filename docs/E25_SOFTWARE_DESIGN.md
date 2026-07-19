# E25 Mission Software Design

## Scope

The E25 application layer is an explicit, non-automatic mode on top of the
verified chassis, line, IMU and safety services. Reset still enters `IDLE`; an
operator must select the target lap count, arm E25 mode and issue start.

The route logic is split into three host-testable modules:

- `Control/e25_corner_detector.*` converts the vehicle-left OUT1-OUT3 marker
  pattern into a debounced trigger using time and encoder-distance separation.
- `Control/e25_corner_nav.*` advances the sensor-to-axle offset, settles,
  performs an IMU-referenced counter-clockwise turn and reacquires the outgoing
  line.
- `Control/e25_mission.*` consumes completed-turn events and owns lap counting,
  runtime limits, finish stopping, progress phase and latched faults.

None of these modules depends on FreeRTOS, DriverLib or physical GPIO.

## State Flow

```text
IDLE -> READY -> RUNNING -> STOPPING -> FINISHED
                    |           |
                    +-----------+-> FAULT
```

- `READY` is stationary and permits target-lap selection.
- `RUNNING` requests normal line-follow motion only while the line is present.
  A confirmed corner temporarily transfers command ownership to the bounded
  corner-navigation flow described below.
- `STOPPING` emits one stop event and waits for both wheel speeds to remain
  below the stop threshold.
- `FINISHED` remains stopped until an explicit reset.
- `FAULT` is latched and cannot be armed without an explicit reset.

## Safety Rules

- A missing line disables the chassis command on the first application cycle.
  A persistent loss latches `LINE_LOST` after the configured grace period.
- Line loss is allowed only while a confirmed corner is in `ADVANCE`, `SETTLE`,
  `TURN_LEFT` or `REACQUIRE`. Those states have independent distance, angle and
  time limits; a navigation failure latches `CORNER_NAVIGATION` and stops.
- IMU, optional supervisor-link, runtime and stop-confirmation failures latch
  dedicated faults.
- ESTOP aborts an active E25 mission. E25 start requests are ignored while the
  ESTOP latch is set, so clearing ESTOP cannot expose a queued start.
- The browser or Radxa is not required for autonomous competition operation;
  `require_supervisor_link` defaults to zero.
- Completion emits `stop_event` and `finish_event` once. The state continues to
  publish a disabled drive request afterward.

## Counter-Clockwise Corner Flow

```text
TRACK
  -> ADVANCE
  -> SETTLE
  -> TURN_LEFT
  -> REACQUIRE
  -> TRACK
```

- In `TRACK`, `(line_bits & 0x07) == 0x07` must remain valid for the configured
  confirmation period. At most four sensors may be active, rejecting a
  full-array black pattern while accepting `0x07` and `0x0F`.
- `ADVANCE` ignores the perpendicular branch and holds the trigger yaw while
  travelling the configured sensor-to-axle distance.
- `SETTLE` disables the chassis command briefly before the in-place turn.
- `TURN_LEFT` targets trigger yaw +90 degrees. The application clamps the
  positive angular command to a configured minimum and maximum, while the
  unwrapped IMU yaw provides timeout and wrong-direction checks. Seeing OUT3
  after the configured minimum preview angle transfers directly into fine
  alignment; reaching the fallback braking angle makes the same transfer if
  OUT3 was missed. The angular command is retained across this state handoff,
  avoiding the former stop-and-restart discontinuity.
- `REACQUIRE` continuously reduces the angular command with a bounded
  angle/gyro/line controller. Target-yaw error supplies the position term,
  gyro Z supplies damping, and the seven-point line centroid supplies a small
  outgoing-line correction. A slew limiter makes the coarse-to-fine transition
  continuous, and a small bounded reverse command can actively remove residual
  angular velocity. Once the turn has reached the configured exit angle, gyro Z
  is moderate and a contiguous near-center line is present, the controller adds
  a low forward creep while retaining the fused angular correction. This keeps
  both wheels moving in the same direction instead of asking the drivetrain for
  an unreliable near-zero in-place rotation. Creep enable/disable gyro thresholds
  use hysteresis to avoid repeatedly starting and stopping near one threshold.
  As soon as a contiguous centered OUT4 pattern and acceptable yaw coincide,
  both linear and angular commands are removed so the pose is captured before
  waiting for gyro Z to settle. If the stopped pose leaves either window, fused
  correction resumes. Completion requires the captured conditions and low gyro
  Z for the full confirmation time. The turn faults if it exceeds either yaw
  search bound or timeout.
- A vertex is counted only after line reacquisition succeeds. The raw marker
  trigger never increments the lap count.

## Seven-Point Line Observation

The digital array is treated as seven equally spaced samples at positions
`-3..+3` sensor pitches. Each refresh reports the centroid of every active
sample, normalized so the outer sensors are `-1/+1`, plus active count, span and
whether the pattern is contiguous. Two- and three-sensor overlaps therefore
retain their sub-pitch centroid instead of being reduced immediately to one
integer sensor index. This is a spatially interpolated digital observation, not
an analog measurement; the physical pitch can replace the normalized coordinate
table later without changing the navigation interface.

## BMI088 Straight-Segment Controller

Normal tracking and E25 `TRACK` now publish a dedicated line command to the
100 Hz control task. The seven-point physical offset generates a bounded target
Yaw, and BMI088 gyro Z closes an inner yaw-rate loop before wheel-speed control.
For ordinary line mode the reference is captured on entry. E25 instead captures
one mission-origin Yaw and commands `origin + 90 degrees * total_vertices`, so
corner error cannot accumulate by redefining the next side. Invalid or
non-contiguous line patterns and an unhealthy IMU stop the chassis immediately.

The full equations, defaults, offline fitted envelope and prepared hardware
acceptance are in `LATERAL_CONTROLLER.md`.

## Progress Phase

`phase` is normalized to `0..1`. Each completed corner contributes one quarter
of a four-vertex lap. Between corners, encoder distance and the configured side
length provide an interpolated fraction. The side length is a calibration
value, not a fixed problem constant.

## Current Commands

```text
mode,e25          enter READY using the selected lap count
e25               print E25 state and diagnostics
e25,laps,1..5     select laps and reset to READY if active
e25,arm           enter READY without motion
e25,start         reset and start with the selected lap count
e25,start,1..5    select laps, reset and start
e25,reset         return the E25 mission to READY
```

Physical-button mapping is provisional until vehicle validation:

- long KEY2 enters E25 `READY`;
- KEY1/KEY2 decrement/increment `1..5` laps while ready;
- KEY3 starts while ready;
- KEY4 cancels to `IDLE`; long KEY4 remains the global ESTOP.

## Runtime Calibration Interface

Straight-line tracking values can be changed over either console UART without
rebuilding or reflashing:

```text
tune
tune,set,line_kp,1.400000
tune,set,line_ki,0.000000
tune,set,line_kd,0.000000
tune,set,line_max_w,1.300000
tune,set,line_gyro_damping,1.250000
tune,set,line_heading_kp,6.500000
tune,set,line_sensor_pitch_mm,10.000000
tune,set,line_lookahead,0.075000
tune,set,line_max_heading_deg,18.000000
tune,set,right_fwd_scale,0.975000
tune,set,e25_cruise,0.120000
tune,defaults
```

The new active fields respectively control lateral gain, maximum angular
command, yaw-rate feedback, heading gain, assumed physical sensor pitch,
lookahead and maximum heading offset. `line_ki` and `line_kd` remain accepted
only for compatibility with older hosts and no longer affect tracking. E25
cruise accepts `0.05..1.00 m/s`; the ordinary explicit line command has the same
firmware range. A change is rejected unless the application is in `IDLE`,
command output is disabled and both wheel speeds are below `0.01 m/s`. It is
queued through the thread-safe application state, applied by the control/app
tasks as appropriate, and acknowledged by an incremented revision plus active
values in diagnostic telemetry. Values are volatile; only parameters accepted
by repeated physical tests are copied into compiled defaults.

## Calibration Boundary

The current software defaults use `0x07`, 20 ms confirmation, 0.070 m advance,
0.08 m/s advance speed and a 90-degree target. The coarse turn is bounded to
0.75-1.80 rad/s. OUT3 starts continuous deceleration after 65 degrees, with
75 degrees retained as a sensor-independent fallback. Fine alignment is bounded
to `-0.25..+0.75 rad/s` with a `4 rad/s^2` command slew limit. Completion needs
centered OUT4 within `+/-1 degree`, gyro Z below `3 degrees/s`, and 120 ms
stability. From 80 degrees onward, a contiguous line within half of the
normalized array radius and gyro Z at or below 15 degrees/s enables a
`0.05 m/s` forward creep. It remains enabled through short rate fluctuations,
but line/position invalidation or gyro Z reaching 30 degrees/s removes it.
Entering the centered `89..91 degree` capture window removes both commands
immediately, before the low-rate confirmation timer begins. The
differential-drive track is the approximately 0.120 m wheel
center-to-center distance; the 0.140 m wheel outer-to-outer width is only a
mechanical envelope. The 0.070 m value follows the measured sensor-to-axle
geometry. Host tests validate transitions and safety boundaries, and the sixth
bounded physical single-corner trial accepted the current handoff at +89.90
degrees. The first complete-lap attempts subsequently exposed weak correction
on a long straight, so ordinary line-controller tuning remains a separate
acceptance item.
