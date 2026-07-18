#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "line_controller.h"
#include "pid.h"
#include "yaw_controller.h"

static int Near(float actual, float expected, float tolerance) {
    return fabsf(actual - expected) <= tolerance;
}

static pid_config_t MakePid(float kp, float out_limit) {
    const pid_config_t config = {
        .kp = kp,
        .ki = 0.0f,
        .kd = 0.0f,
        .out_min = -out_limit,
        .out_max = out_limit,
        .integral_min = -out_limit,
        .integral_max = out_limit,
        .d_filter_alpha = 0.0f,
        .anti_windup_enable = 1u,
        .mode = PID_MODE_POSITIONAL,
    };
    return config;
}

static void TestPidClampAndReset(void) {
    pid_controller_t pid;
    pid_config_t config = MakePid(2.0f, 1.0f);

    Pid_Init(&pid, &config);
    assert(Near(Pid_Update(&pid, 1.0f, 0.0f, 0.01f), 1.0f, 1e-6f));
    assert(Near(Pid_Update(&pid, -1.0f, 0.0f, 0.01f), -1.0f, 1e-6f));
    Pid_Reset(&pid);
    assert(Near(pid.state.integral, 0.0f, 1e-6f));
    assert(Near(pid.state.last_output, 0.0f, 1e-6f));
}

static void TestLineController(void) {
    line_controller_t controller;
    pid_config_t config = MakePid(1.0f, 5.0f);

    LineController_Init(&controller, &config);
    assert(Near(LineController_Update(&controller, 1.0f, 0x10u, 0u, 0.01f), 0.0f, 1e-6f));
    assert(Near(LineController_Update(&controller, 1.0f, 0x10u, 1u, 0.01f), -1.0f, 1e-6f));
}

static void TestYawWrap(void) {
    yaw_controller_t controller;
    pid_config_t config = MakePid(1.0f, 20.0f);

    YawController_Init(&controller, &config, 0.0f);
    assert(Near(YawController_Update(&controller, -179.0f, 179.0f, 0.0f, 0.01f), 2.0f, 1e-4f));
    YawController_Reset(&controller);
    assert(Near(YawController_Update(&controller, 179.0f, -179.0f, 0.0f, 0.01f), -2.0f, 1e-4f));
}

int main(void) {
    TestPidClampAndReset();
    TestLineController();
    TestYawWrap();
    puts("control tests passed");
    return 0;
}
