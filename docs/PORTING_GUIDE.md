# Porting Guide

## Parameters That Must Be Rechecked

Edit `Config/car_config.c` and `Config/car_config.h`:

- wheel radius and wheel base;
- encoder pulses per revolution and both encoder signs;
- both motor direction signs and minimum usable duty;
- wheel PID and speed feedforward gains;
- maximum linear/angular speed;
- line sensor active level, position direction and steering sign;
- BMI088 axis signs and gyroscope scale;
- line and yaw controller gains.

Do not tune all layers at once. Verify raw direction first, then wheel speed,
then chassis kinematics, and only then line/yaw behavior.

## Changing Pins

1. Edit `SysConfig/mspm0-car-25e.syscfg` in SysConfig GUI or text form.
2. Run `./tools/generate_sysconfig.sh`.
3. Check generated macro names used by `Drivers/Hal` and `Sources/interrupts.c`.
4. Rebuild Debug and MinSizeRel.
5. Update `docs/GPIO_MAP.md` in the same commit.

If encoder or BMI088 interrupt pins move to another GPIO group, update the
group IRQ dispatcher. Do not add a SysConfig SysTick instance; FreeRTOS owns it.

## Adding An Application

Keep route and competition logic outside the driver layer. A new application
should translate its state into one of these commands:

- `CHASSIS_COMMAND_TWIST` for linear/angular velocity;
- `CHASSIS_COMMAND_WHEELS` for left/right wheel velocity.

Publish through `AppState_PublishCommand`; leave PWM, timeout and ESTOP handling
inside the existing control path. Add a new `app_mode_t` only when its lifecycle
and stop behavior are explicit.

## Optional Features

`Config/feature_config.h` enables BMI088, line sensing, OLED, UART1, buttons and
signal output. Disabling BMI088 also prevents creation of the IMU task; yaw mode
then remains safely inactive. These switches disable application behavior; they
do not by themselves release pins or remove every driver object from the link.
When removing hardware permanently, also remove its SysConfig instance and the
corresponding source entries from `CMakeLists.txt` so the resource is genuinely
released. Keep `PB6/FLASH_CS` high whenever BMI088 continues to use SPI1.

## BMI088 Recalibration

The checked-in Z scale is specific to the current sensor and mounting. For a
new unit:

1. verify axis signs with slow hand rotation;
2. measure startup/static bias with the board rigidly fixed;
3. calibrate scale using repeated positive and negative multi-turn references;
4. use the average bidirectional scale only after excluding timing and slip;
5. repeat static drift and low-speed dynamic tests.

Without a magnetometer, visual heading or another external reference, yaw
remains relative and cannot be guaranteed drift-free indefinitely.
