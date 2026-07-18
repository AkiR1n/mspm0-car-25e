# Validation Record

This record captures the template-level checks performed on 2026-07-13. It is
not a substitute for vehicle-specific motor direction, encoder sign or PID
tuning.

## Reproducible Build

The committed tree was exported with `git archive` into a clean directory with
no local build cache or dependency on the source project.

- SysConfig CLI 1.26.0 regenerated all outputs without differences.
- Debug build passed and produced ELF, HEX and BIN artifacts.
- Debug footprint: 84,792 bytes Flash (64.69%), 21,624 bytes SRAM (65.99%).
- MinSizeRel build passed.
- MinSizeRel footprint: 80,368 bytes Flash (61.32%), 21,624 bytes SRAM (65.99%).
- Host controller tests passed: 1/1.

## Hardware Smoke Test

Hardware: Tianmengxing MSPM0G3507 board, BMI088 on SPI1, J-Link SWD and
`/dev/ttyACM0` UART0. J-Link reported 3.28-3.30 V target reference.

- Flash programming and verify passed.
- Reset entered `IDLE`; motor command disabled and both duties remained 0.000.
- BMI088 IDs were accelerometer `0x1E` and gyroscope `0x0F`.
- Example stationary raw sample was accel `13,21,5435`, gyro `10,-1,12`.
- Gyro raw values were no longer constrained to multiples of 256.
- IMU startup reached `ready=1`, `fault=0`.
- Measured DRDY rate over 11.78 s was 399.615 Hz.
- Lost, timeout, read-error and overrun deltas were all zero.
- Static yaw changed -0.0057 degrees over 11.78 s.
- FreeRTOS reported 8 tasks and 3,024 bytes minimum free heap.
- UART0/UART1 RX overflow and hardware-overrun counters were zero; UART0 TX
  drop and pending counters were zero.

The shared onboard W25Q128 was kept deselected with `PB6/FLASH_CS` high. This
is required even though the template does not include a Flash driver.

## Remaining Vehicle Bring-Up

Lifted-wheel direction, encoder sign, line-array orientation and ground motion
tests are intentionally vehicle-specific. Execute `BRINGUP_CHECKLIST.md` before
using line or yaw closed-loop modes on a different chassis.
