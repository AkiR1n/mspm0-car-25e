# Architecture

## Layering

```text
Application modes and console commands
                  |
                  v
        app_state snapshot service
                  |
      +-----------+-----------+
      |                       |
 control task             sensor/IMU tasks
      |                       |
 chassis, wheel, PID      device drivers
      |                       |
 motor/encoder HAL        SPI/GPIO/timestamp HAL
                  |
            TI DriverLib/SysConfig
```

Hardware access stays in `Drivers/Hal` and `Drivers/Devices`. Control modules
do not depend on FreeRTOS or MSPM0 registers, so PID, line and yaw control can
be compiled on the host. `Sources/app_state.*` is the explicit exchange point
between tasks; readers receive a critical-section-protected snapshot.

## Tasks

| Task | Priority | Trigger/period | Responsibility |
| --- | ---: | --- | --- |
| IMU | 6 | BMI088 DRDY, 400 Hz | Read sample, timestamp, bias and yaw pipeline |
| Control | 5 | 10 ms | Enforce safety, run lateral/yaw-rate and wheel loops |
| Sensor | 4 | 10 ms | Publish encoders, line array and buttons |
| App | 3 | 20 ms | State machine, buttons and route/segment references |
| Console | 2 | 10 ms | Parse UART0/UART1 commands and diagnostics |
| Signal | 1 | 10 ms | Non-blocking LED/buzzer patterns |
| Display | 1 | 100 ms | Update only changed OLED rows |

FreeRTOS owns SysTick. SysConfig must not create or configure a second SysTick
consumer. TIMA1 is the 10 ms encoder sampling clock; TIMG0 is a free-running
1 MHz timestamp source for BMI088 acquisition.

## Modes

- `BOOT`: initialization only; no motor command.
- `IDLE`: normal stopped state.
- `MANUAL`: timed `twist` or wheel-speed commands.
- `LINE`: explicit-speed line following; invalid line or IMU means stopped
  command.
- `YAW`: zero-linear-speed yaw target control; requires healthy IMU.
- `E25`: explicitly armed 1-5 lap mission with an OUT1-OUT3-triggered,
  IMU-referenced counter-clockwise corner maneuver, completed-turn counting,
  progress phase, finish stopping and latched mission faults.
- `ESTOP`: latched stopped state.

All modes publish a `chassis_command_t`. Only the control task is allowed to
apply commands to the chassis. This keeps timeout, ESTOP and output limits in
one place.

The E25 route and corner detector remain pure control modules called by the
application task. See `docs/E25_SOFTWARE_DESIGN.md`; its physical thresholds
remain pending route validation.

## Lateral Control

The ordinary and E25 straight-line path uses a host-testable 100 Hz controller
instead of adding independent PID, fixed-heading and gyro terms. Seven digital
samples form a physical lateral observation, the 70 mm sensor geometry predicts
the developing error, the route layer supplies a segment Yaw reference, and
BMI088 gyro Z closes the inner yaw-rate loop. E25 segments use the mission start
Yaw plus `90 degrees * completed vertices`; an imperfect corner therefore does
not redefine every later side. See `docs/LATERAL_CONTROLLER.md` for equations,
defaults, telemetry and the offline model boundary.

## BMI088 Pipeline

The gyro is configured for 400 Hz, +/-500 dps and a 47 Hz hardware bandwidth.
INT3 produces the acquisition edge. The ISR stores the 1 MHz timer timestamp
and wakes the IMU task; SPI reads happen in task context. The pipeline applies:

1. axis sign and per-axis scale from `CAR_BMI088_CONFIG`;
2. warm-up and stationary startup bias calibration;
3. sample-loss, timeout, read-error and overrun diagnostics;
4. x-io Fusion six-axis attitude update;
5. unwrapped yaw publication and a direct gyro integral for comparison;
6. stationary-only online bias logic when no motion command is active.

There is no magnetometer or external heading reference. Yaw is therefore
relative and will always have some long-term drift.

## Safety Invariants

- Motor outputs are stopped before the scheduler starts.
- No competition mode starts automatically after reset.
- Manual command age is based on the last received command, not AppTask refresh.
- IMU faults cannot be bypassed by the yaw controller.
- UART and OLED work is kept out of the 400 Hz ISR path.
