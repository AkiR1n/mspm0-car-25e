# E25 Mission Software Design

## Scope

The E25 application layer is an explicit, non-automatic mode on top of the
verified chassis, line, IMU and safety services. Reset still enters `IDLE`; an
operator must select the target lap count, arm E25 mode and issue start.

The route logic is split into three host-testable modules:

- `Control/e25_corner_detector.*` combines the vehicle-left OUT1-OUT3 marker
  with an encoder-bounded approach/search window. Encoder distance can reduce
  speed or stop on a missed marker, but cannot manufacture a turn event.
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
- Passing the corner-search upper distance without accumulating a valid
  OUT1-OUT3 marker latches nested `MARKER_NOT_FOUND`. Remaining on OUT4 never
  becomes a distance-only turn.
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
  -> TURN_LEFT
  -> REACQUIRE
  -> TRACK
```

The default rolling path skips `SETTLE`. Setting `rolling_turn_enable=0`
retains the earlier `ADVANCE -> SETTLE -> TURN_LEFT` stop-and-turn path as a
software fallback.

- In `TRACK`, `(line_bits & 0x07) == 0x07` uses the normal debounce before the
  expected-corner window. At `0.70 m` from the previous trigger, a smooth
  `0.20 m` speed ramp begins and limits a faster mission to `0.30 m/s`. A second
  encoder-only ramp from `0.90` to `0.93 m` reduces linear speed to the current
  rolling-turn speed before the marker; it does not add an angular command or
  change line steering. Within a `60 ms` accumulation window, OUT1, OUT2 and
  OUT3 may be seen
  simultaneously or on adjacent application samples; their union must cover
  `0x07` before a turn can start. At most four sensors may be active in any
  contributing sample, rejecting a full-array black pattern. Passing `1.10 m`
  without that marker faults `MARKER_NOT_FOUND` and stops instead of turning.
- In rolling mode, `ADVANCE` keeps `0.20 m/s` forward speed and raises the
  positive angular command from the current gyro rate through a 100 ms smooth
  entry envelope plus a `20 rad/s^2` hard slew limit. The configured
  `0.075 m` center radius gives a
  nominal `2.67 rad/s` turn; with a `0.120 m` wheel track, the wheel targets are
  approximately `0.04/0.36 m/s`, so both remain forward.
- `TURN_LEFT` continues the same bounded Twist command toward trigger yaw
  +90 degrees. Unwrapped IMU yaw supplies timeout and wrong-direction checks.
  Seeing OUT3 after the minimum preview angle transfers directly into fine
  alignment. In rolling mode, current gyro Z also predicts the yaw accumulated
  during a `250 ms` vehicle response delay and the configured command
  deceleration; reaching the target-minus-tolerance prediction transfers early
  enough to absorb drivetrain inertia. The 75-degree fallback remains for slow
  or invalid rate estimates. Linear and angular commands are retained across
  the state handoff.
- `REACQUIRE` continuously reduces the angular command with a bounded
  angle/gyro/line controller. Target-yaw error supplies the position term,
  gyro Z supplies damping, and the seven-point line centroid supplies a small
  outgoing-line correction. Rolling mode reduces linear speed with angular
  speed at the configured radius, then floors it at `0.12 m/s`; this preserves
  forward motion on the inner wheel throughout coarse-to-fine alignment. It
  hands the valid OUT3, OUT4 or OUT5 observation back to the line controller
  after 40 ms with gyro Z within `12 degrees/s`. The legacy fallback retains the
  earlier stop/capture and low-speed creep behavior. Both paths fault if they
  exceed either yaw search bound or timeout.
- E25 line speed uses an independent asymmetric profile. It accelerates at
  most `1.20 m/s^2` and decelerates at most `2.50 m/s^2`, so returning from
  the `0.12 m/s` rolling exit to a `0.45 m/s` straight does not create a one-cycle
  wheel-target step.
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
tune,set,line_max_w,1.200000
tune,set,line_gyro_damping,1.500000
tune,set,line_heading_kp,3.000000
tune,set,line_sensor_pitch_mm,13.333333
tune,set,line_lookahead,0.220000
tune,set,line_max_heading_deg,15.000000
tune,set,right_fwd_scale,0.975000
tune,set,e25_cruise,0.120000
tune,set,e25_turn_speed,0.200000
tune,set,e25_turn_radius,0.075000
tune,set,e25_exit_speed,0.120000
tune,defaults
```

The new active fields respectively control lateral gain, maximum angular
command, yaw-rate feedback, heading gain, assumed physical sensor pitch,
lookahead and maximum heading offset. `line_ki` and `line_kd` remain accepted
only for compatibility with older hosts and no longer affect tracking. E25
cruise accepts `0.05..1.00 m/s`; the ordinary explicit line command has the same
firmware range. Rolling-turn values additionally require exit speed not to
exceed turn speed and `turn_speed / turn_radius <= 3.40 rad/s`. A change is
rejected unless the application is in `IDLE`,
command output is disabled and both wheel speeds are below `0.01 m/s`. It is
queued through the thread-safe application state, applied by the control/app
tasks as appropriate, and acknowledged by an incremented revision plus active
values in diagnostic telemetry. Values are volatile; only parameters accepted
by repeated physical tests are copied into compiled defaults.

## Calibration Boundary

The current software defaults use `0x07`, 20 ms conservative pre-window
confirmation, a `60 ms` OUT1-OUT3 accumulation window, `0.70 m` approach
arming, `1.10 m` search termination, a smooth `0.20 m` ramp toward
`0.20 m/s`, a `0.075 m` rolling radius and a 90-degree target. The nominal
rolling rate is `2.67 rad/s`, bounded by `3.40 rad/s`. OUT3 starts fine
reacquisition after 65 degrees. At high yaw rate, a 250 ms response-delay plus
constant-deceleration prediction can begin fine alignment earlier; 75 degrees
remains a sensor-independent fallback. Fine alignment is bounded to
`-0.30..+1.40 rad/s` with a `20 rad/s^2` command slew limit. Completion needs
the theoretical turn within `+/-5 degrees`, gyro Z below `12 degrees/s`, and
40 ms stability on a contiguous OUT3, OUT4 or OUT5 observation within normalized
position `+/-0.40`. Its guarded yaw search is `35..115 degrees`. The
differential-drive track is the approximately 0.120 m wheel
center-to-center distance; the 0.140 m wheel outer-to-outer width is only a
mechanical envelope. The 0.070 m value follows the measured sensor-to-axle
geometry. Host tests validate both the retained stop-turn path and the new
rolling path, including same-direction wheel targets and invalid geometry. The
rolling path has not yet moved the physical vehicle and therefore still requires
a bounded single-corner acceptance before a complete-lap run.
