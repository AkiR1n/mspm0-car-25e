cmake_minimum_required(VERSION 3.16)
project(mspm0_car_control_tests C)

enable_testing()

add_executable(control_tests
    test_control.c
    ../Control/wrap_math.c
    ../Control/chassis_kinematics.c
    ../Control/pid.c
    ../Control/line_controller.c
    ../Control/yaw_controller.c
)
target_include_directories(control_tests PRIVATE ../Control)
target_compile_options(control_tests PRIVATE -Wall -Wextra -Werror)
target_link_libraries(control_tests PRIVATE m)

add_test(NAME control_tests COMMAND control_tests)

add_executable(app_state_tests
    test_app_state.c
    ../Sources/app_state.c
)
target_include_directories(app_state_tests PRIVATE
    freertos_stubs
    ../Sources
    ../Control
    ../Drivers/Hal
    ../Drivers/Devices
    ../third_party/Fusion
)
target_compile_options(app_state_tests PRIVATE -Wall -Wextra -Werror)

add_test(NAME app_state_tests COMMAND app_state_tests)

add_executable(e25_mission_tests
    test_e25_mission.c
    ../Control/e25_mission.c
    ../Control/e25_corner_detector.c
    ../Control/wrap_math.c
)
target_include_directories(e25_mission_tests PRIVATE ../Control)
target_compile_options(e25_mission_tests PRIVATE -Wall -Wextra -Werror)

add_test(NAME e25_mission_tests COMMAND e25_mission_tests)
