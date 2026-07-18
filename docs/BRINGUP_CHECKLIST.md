# Bring-Up Checklist

## Before Power

- Lift the drive wheels or disconnect motor power.
- Verify 3.3 V BMI088 power and a common ground.
- Check CSB1=PB10, CSB2=PB13 and INT3=PB26.
- Keep the onboard W25Q128 deselected: PB6 must remain a high GPIO output.
- Check motor direction and PWM wiring against `GPIO_MAP.md`.
- Confirm the programmer is connected to PA19/PA20 SWD.

## Build And Flash

```sh
./tools/generate_sysconfig.sh
./tools/test.sh
./tools/build.sh Debug
```

Flash `build/mspm0_car_25e.elf`. On reset, confirm both wheels remain stopped.
The OLED should progress from IMU calibration to `IMU:OK`; the serial console
should report the BMI088 chip IDs.

## Stationary Checks

1. Send `status`, `imu`, `bmi088`, `encoder`, `line`, `uartstat` and `taskstat`.
2. Keep the board fixed until `imu ready=1` and `fault=0`.
3. Run `python3 tools/imu_static_check.py --port /dev/ttyUSB0 --duration 60`.
4. Confirm lost, timeout, read-error and overrun counters do not increase.
5. Press each key and verify the expected mode/event without motor motion.

## Lifted-Wheel Checks

Send short commands repeatedly because manual commands expire after 250 ms:

```text
motor,0.05,0.05
motor,-0.05,-0.05
twist,0.05,0
twist,0,0.3
stop
```

Stop immediately if either wheel direction or encoder sign is wrong, the duty
jumps to full scale, or `estop` does not stop both motors.

## Ground Checks

1. Use the lowest practical speed on an open floor.
2. Verify straight-line direction and encoder signs.
3. Move the line array by hand and check `line` bit/position direction.
4. Rotate the chassis by hand and verify positive yaw convention.
5. Test yaw hold only after static and direction checks pass.
6. Test line mode only after `position_sign` and steering sign are confirmed.

Never start with a competition route or high-speed closed loop. Record every
parameter change in Git so it can be reverted.
