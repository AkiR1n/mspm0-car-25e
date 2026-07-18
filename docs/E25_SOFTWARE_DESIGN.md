# E25 Mission Software Design

## Scope

The E25 application layer is an explicit, non-automatic mode on top of the
verified chassis, line, IMU and safety services. Reset still enters `IDLE`; an
operator must select the target lap count, arm E25 mode and issue start.

The route logic is split into two host-testable modules:

- `Control/e25_corner_detector.*` converts a configurable wide-line pattern
  into debounced corner events using time and encoder-distance separation.
- `Control/e25_mission.*` consumes corner events and owns lap counting,
  runtime limits, finish stopping, progress phase and latched faults.

Neither module depends on FreeRTOS, DriverLib or physical GPIO.

## State Flow

```text
IDLE -> READY -> RUNNING -> STOPPING -> FINISHED
                    |           |
                    +-----------+-> FAULT
```

- `READY` is stationary and permits target-lap selection.
- `RUNNING` requests line-follow motion only while the line is present and all
  required health inputs are valid.
- `STOPPING` emits one stop event and waits for both wheel speeds to remain
  below the stop threshold.
- `FINISHED` remains stopped until an explicit reset.
- `FAULT` is latched and cannot be armed without an explicit reset.

## Safety Rules

- A missing line disables the chassis command on the first application cycle.
  A persistent loss latches `LINE_LOST` after the configured grace period.
- IMU, optional supervisor-link, runtime and stop-confirmation failures latch
  dedicated faults.
- ESTOP aborts an active E25 mission. E25 start requests are ignored while the
  ESTOP latch is set, so clearing ESTOP cannot expose a queued start.
- The browser or Radxa is not required for autonomous competition operation;
  `require_supervisor_link` defaults to zero.
- Completion emits `stop_event` and `finish_event` once. The state continues to
  publish a disabled drive request afterward.

## Progress Phase

`phase` is normalized to `0..1`. Each accepted corner contributes one quarter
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

The checked-in wide-line count, confirmation time, minimum corner interval,
minimum corner distance, expected side length and cruise speed are conservative
software defaults only. They have not been accepted on the physical E25 route.
Host tests validate transitions and boundaries, not those physical values.
