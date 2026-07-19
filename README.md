# MSPM0 Car 25E

The independent TI MSPM0G3507 car firmware project for the 2025 NUEDC E problem.
It is initialized from the verified reusable car template and keeps its board
support, FreeRTOS task framework, safety state machine, BMI088 yaw pipeline,
wheel-speed control, line sensing, OLED status display, and UART diagnostics.
The 2025 E route, lap-counting, timing, and synchronization state machine will
be implemented in this repository's application layer.

The original `mspm0-car-template` repository remains the reusable upstream
baseline; this repository is the problem-specific derivative.

[中文说明](README.zh-CN.md)

## Included

- FreeRTOS task framework with explicit priorities and periods
- Motor direction/PWM and quadrature encoder drivers
- Differential-drive chassis, wheel PID, line observation and 100 Hz
  BMI088-assisted lateral/yaw-rate controller
- Seven-channel digital line sensor driver
- BMI088 SPI driver based on Bosch BMI08x SensorAPI
- 400 Hz gyro DRDY acquisition with a 1 MHz MCU timestamp
- Startup gyro bias calibration and x-io Fusion yaw pipeline
- 128x64 I2C OLED, four buttons, LEDs and active-high buzzer
- UART0 console and UART1 wireless-console mirror
- SysConfig, CMake, VS Code tasks, J-Link script and host control tests

The onboard W25Q128 shares SPI1 with BMI088. This template does not use the
external Flash, but keeps `PB6/FLASH_CS` configured high so the unused device
cannot contend for MISO.

## Safety Defaults

- Reset enters `IDLE`; both motors are coasted with zero PWM.
- `ESTOP` is latched until the `clear` console command is received.
- Manual wheel/twist commands expire after 250 ms unless refreshed.
- Yaw control produces no motor command until BMI088 is ready and fault-free.
- Line-follow mode stops when the line observation or BMI088 is invalid.
- Ordinary line following defaults to `0.05 m/s`; the explicit runtime range
  is `0.05..1.00 m/s` and high-speed tests still require a bounded course.
- All velocity commands are clamped in the control task.

Do the first motor test with the chassis lifted. The checked-in PID, motor
direction and encoder direction values belong to one verified car and are not
universal calibration values.

## Prerequisites

- TI MSPM0 SDK `2.10.00.04` at `~/ti/mspm0_sdk_2_10_00_04`
- SysConfig CLI `1.26.0`
- `arm-none-eabi-gcc`, CMake 3.25+ and Ninja
- J-Link or another MSPM0G3507-capable programmer
- Python 3 and `pyserial` for `tools/imu_static_check.py`

Paths can be overridden with `MSPM0_SDK_PATH` and `SYSCONFIG_CLI`.

## Build

```sh
./tools/generate_sysconfig.sh
./tools/build.sh Debug
cmake --build build --target hex
```

The main artifact is `build/mspm0_car_25e.elf`. VS Code tasks provide the
same SysConfig, build, test, J-Link flash and serial operations.

Run the host-side controller tests with:

```sh
./tools/test.sh
```

## Console

UART0 and UART1 use 115200 baud, 8-N-1. Important commands:

```text
help                         Show all commands
status                       System and control snapshot
stop                         Return to IDLE
estop                        Latch emergency stop
clear                        Clear ESTOP and return to IDLE
twist,<m/s>,<rad/s>          Timed manual chassis command
motor,<left m/s>,<right m/s> Timed manual wheel-speed command
mode,line                    Start line-follow mode
yaw,<degrees>                Hold a yaw target when IMU is ready
imu / bmi088 / encoder / line Sensor diagnostics and raw BMI088 sample
buttons                      Current key mask and last short/long event
e25                          E25 state, laps, vertex, phase and fault
e25,laps,<1..5>              Select the target lap count
e25,arm / e25,start[,N]      Enter READY / start an explicit E25 mission
e25,reset                    Explicitly reset the E25 mission to READY
tune                         Show active/requested runtime tuning revisions
tune,set,<field>,<value>     Queue one range-checked volatile tuning value
tune,defaults                Restore the compiled tuning defaults
diag,stream,<1..50>          Enable COBS+CRC16 machine telemetry
diag,off                     Disable the machine telemetry stream
taskstat / uartstat / config Runtime diagnostics
```

`motor` accepts wheel speed in metres per second, not raw PWM duty.

Runtime tuning is accepted only in `IDLE`, with no active command and both
measured wheel speeds below `0.01 m/s`. The active lateral fields are
`line_kp` (lateral gain), `line_max_w`, `line_gyro_damping`,
`line_heading_kp`, `line_sensor_pitch_mm`, `line_lookahead` and
`line_max_heading_deg`; wheel trim and E25 cruise remain
`right_fwd_scale` and `e25_cruise`. `line_ki` and `line_kd` are retained only
for protocol compatibility with the former line PID and do not affect the new
controller. Changes are deliberately volatile; reset restores the checked-in
defaults. The active values and revision are returned in machine telemetry so
a host can wait for application rather than trusting the UART write alone.

VS Code includes `cmsis-dap-info`, `flash-cmsis-dap`, `reset-cmsis-dap`,
`serial-cmsis-dap` and `imu-static-check-cmsis-dap` tasks for the tested Horco
wireless probe. Close the serial task before starting a debug or flash task.

## Documentation

- [Architecture](docs/ARCHITECTURE.md)
- [BMI088 lateral controller](docs/LATERAL_CONTROLLER.md)
- [E25 mission design](docs/E25_SOFTWARE_DESIGN.md)
- [PC/Radxa diagnostic protocol](docs/DIAGNOSTIC_PROTOCOL.md)
- [GPIO map](docs/GPIO_MAP.md)
- [Wireless CMSIS-DAP](docs/WIRELESS_DAPLINK.md)
- [Bring-up checklist](docs/BRINGUP_CHECKLIST.md)
- [Porting guide](docs/PORTING_GUIDE.md)
- [Validation record](docs/VALIDATION.md)

## Third-Party Code

- FreeRTOS Kernel
- Bosch Sensortec BMI08x SensorAPI
- x-io Technologies Fusion

Their original source headers and license files are retained. The application
code is under the repository `LICENSE`.
