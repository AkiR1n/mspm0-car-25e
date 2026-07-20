cmake_minimum_required(VERSION 3.25)
include(mspm0g350x_base.cmake)

project(mspm0_car_25e C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

include_directories(
    ./Config
    ./Includes
    ./Sources
    ./Sources/tasks
    ./FreeRTOS/include
    ./FreeRTOS/portable/GCC/ARM_CM0
    ./Control
    ./Drivers/Hal
    ./Drivers/Devices
    ./Drivers/OLED_Hardware_I2C
    ./third_party/bmi08x
    ./third_party/Fusion
)

set(APP_SOURCES
    Config/car_config.c
    Sources/main.c
    Sources/sysmem.c
    Sources/syscalls.c
    Sources/app_state.c
    Sources/e25_diag_protocol.c
    Sources/car_diag_telemetry.c
    Sources/chassis_system.c
    Sources/interrupts.c
    Sources/uart_console.c
    Sources/wireless_uart.c
    Sources/signal_driver.c
    Sources/tasks/imu_task.c
    Sources/tasks/sensor_task.c
    Sources/tasks/control_task.c
    Sources/tasks/app_task.c
    Sources/tasks/console_task.c
    Sources/tasks/signal_task.c
    Sources/tasks/display_task.c
)

set(HAL_SOURCES
    Drivers/Hal/clock.c
    Drivers/Hal/motor_hal.c
    Drivers/Hal/encoder_hal.c
    Drivers/Hal/bmi088_bus_mspm0.c
    Drivers/Hal/bmi088_clock_mspm0.c
    Drivers/Hal/bmi088_drdy_mspm0.c
)

set(DEVICE_SOURCES
    Drivers/Devices/motor_drv.c
    Drivers/Devices/encoder_drv.c
    Drivers/Devices/line_sensor.c
    Drivers/Devices/button_drv.c
    Drivers/Devices/bmi088_drv.c
    Drivers/Devices/bmi088_imu.c
)

set(CONTROL_SOURCES
    Control/car_tuning.c
    Control/wrap_math.c
    Control/chassis_kinematics.c
    Control/e25_mission.c
    Control/e25_corner_detector.c
    Control/e25_corner_nav.c
    Control/e25_speed_planner.c
    Control/line_observation.c
    Control/pid.c
    Control/wheel.c
    Control/chassis.c
    Control/line_controller.c
    Control/lateral_controller.c
    Control/yaw_controller.c
    Control/bmi088_yaw_pipeline.c
    Control/xio_fusion_yaw.c
)

set(BMI08X_SOURCES
    third_party/bmi08x/bmi08a.c
    third_party/bmi08x/bmi08g.c
    third_party/bmi08x/bmi08xa.c
)

set(FUSION_SOURCES third_party/Fusion/FusionAhrs.c)
file(GLOB FREERTOS_C_SOURCES "./FreeRTOS/*.c")
file(GLOB FREERTOS_MEMMANG_C_SOURCES
    "./FreeRTOS/portable/MemMang/heap_4.c")
file(GLOB_RECURSE FREERTOS_PORTABLE_C_SOURCES
    "./FreeRTOS/portable/GCC/ARM_CM0/*.c")

add_executable(${CMAKE_PROJECT_NAME}.elf
    ${SYSCONFIG_SOURCES}
    ${MSPM0_SDK_SOURCES}
    ${MSPM0_STARTUP}
    ${FREERTOS_C_SOURCES}
    ${FREERTOS_PORTABLE_C_SOURCES}
    ${FREERTOS_MEMMANG_C_SOURCES}
    ${APP_SOURCES}
    ${HAL_SOURCES}
    ${DEVICE_SOURCES}
    ${CONTROL_SOURCES}
    Drivers/OLED_Hardware_I2C/oled_hardware_i2c.c
    ${BMI08X_SOURCES}
    ${FUSION_SOURCES}
)

target_compile_options(${CMAKE_PROJECT_NAME}.elf PRIVATE
    -Wall
    -Wextra
    -Wno-unused-parameter
)
target_link_options(${CMAKE_PROJECT_NAME}.elf PRIVATE -Wl,-u,_printf_float)
target_link_libraries(${CMAKE_PROJECT_NAME}.elf PRIVATE
    -Wl,--start-group
    m
    c
    nosys
    gcc
    -Wl,--end-group
)

set(HEX_FILE ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex)
set(BIN_FILE ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin)

add_custom_command(
    OUTPUT ${HEX_FILE}
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf> ${HEX_FILE}
    DEPENDS ${CMAKE_PROJECT_NAME}.elf
    VERBATIM
)

add_custom_command(
    OUTPUT ${BIN_FILE}
    COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf> ${BIN_FILE}
    DEPENDS ${CMAKE_PROJECT_NAME}.elf
    VERBATIM
)

add_custom_target(hex DEPENDS ${HEX_FILE})
add_custom_target(bin DEPENDS ${BIN_FILE})
