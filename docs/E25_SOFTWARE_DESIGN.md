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
  unwrapped IMU yaw provides timeout and wrong-direction checks. Motor command
  is removed at the configured braking angle before the target to account for
  measured rotational inertia.
- `REACQUIRE` first waits for gyro Z to settle, then accepts only stable OUT4
  detection inside the yaw tolerance. OUT1-OUT3 commands a slow left correction
  and OUT5-OUT7 commands a slow right correction. The turn faults if it exceeds
  either yaw search bound or timeout.
- A vertex is counted only after line reacquisition succeeds. The raw marker
  trigger never increments the lap count.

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

## Calibration Boundary

The current software defaults use `0x07`, 20 ms confirmation, 0.070 m advance,
0.08 m/s advance speed, 90 degrees target angle, braking from 75 degrees,
0.75-1.80 rad/s coarse turn limits and exact OUT4 reacquisition after gyro Z is
below 8 degrees/s. The 0.070 m value follows the measured
sensor-to-axle geometry. These values have not been accepted dynamically on the
physical E25 route. Host tests validate transitions and safety boundaries, not
the physical calibration.
