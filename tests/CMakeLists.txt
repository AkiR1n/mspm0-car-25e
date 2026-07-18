cmake_minimum_required(VERSION 3.16)
project(mspm0_car_control_tests C)

enable_testing()

add_executable(control_tests
    test_control.c
    ../Control/pid.c
    ../Control/line_controller.c
    ../Control/yaw_controller.c
)
target_include_directories(control_tests PRIVATE ../Control)
target_compile_options(control_tests PRIVATE -Wall -Wextra -Werror)
target_link_libraries(control_tests PRIVATE m)

add_test(NAME control_tests COMMAND control_tests)
