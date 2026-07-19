#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "chassis_kinematics.h"
#include "line_controller.h"
#include "pid.h"
#include "yaw_controller.h"
#include "wrap_math.h"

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

static void TestPidDynamicLimitIncludesFeedforwardHeadroom(void) {
    pid_controller_t pid;
    pid_config_t config = MakePid(0.0f, 1.0f);

    config.ki = 1.0f;
    Pid_Init(&pid, &config);
    for (int index = 0; index < 20; ++index) {
        assert(Near(Pid_UpdateWithLimits(&pid, 10.0f, 0.0f, 0.1f,
                                        -1.0f, 0.2f),
                    0.0f,
                    1e-6f));
    }
    assert(Near(pid.state.integral, 0.0f, 1e-6f));
}

static void TestWrapMath(void) {
    assert(WrapMath_CounterDeltaU32(12u, 10u) == 2);
    assert(WrapMath_CounterDeltaU32(1u, UINT32_MAX) == 2);
    assert(WrapMath_CounterDeltaU32(UINT32_MAX, 1u) == -2);
    assert(WrapMath_ElapsedU32(3u, UINT32_MAX - 1u) == 5u);
}

static void TestChassisWheelSpeedDesaturation(void) {
    const chassis_wheel_targets_t targets =
        ChassisKinematics_FromTwist(0.35f, 3.5f, 0.14f, 0.35f);

    assert(Near(targets.left_mps, 0.0617647f, 1e-5f));
    assert(Near(targets.right_mps, 0.35f, 1e-6f));
    assert(targets.scale < 1.0f);
}

static void TestChassisDirectionalTrim(void) {
    chassis_wheel_targets_t targets = {
        .left_mps = 0.05f,
        .right_mps = 0.05f,
        .scale = 1.0f,
    };

    targets = ChassisKinematics_ApplyDirectionalTrim(
        targets, 1.0f, 0.975f, 1.0f, 1.0f);
    assert(Near(targets.left_mps, 0.05f, 1e-6f));
    assert(Near(targets.right_mps, 0.04875f, 1e-6f));

    targets.left_mps = -0.05f;
    targets.right_mps = -0.05f;
    targets = ChassisKinematics_ApplyDirectionalTrim(
        targets, 1.0f, 0.975f, 1.0f, 1.0f);
    assert(Near(targets.left_mps, -0.05f, 1e-6f));
    assert(Near(targets.right_mps, -0.05f, 1e-6f));

    targets.left_mps = -0.05f;
    targets.right_mps = 0.05f;
    targets = ChassisKinematics_ApplyDirectionalTrim(
        targets, 1.0f, 0.975f, 1.0f, 1.0f);
    assert(Near(targets.left_mps, -0.05f, 1e-6f));
    assert(Near(targets.right_mps, 0.05f, 1e-6f));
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
    TestPidDynamicLimitIncludesFeedforwardHeadroom();
    TestWrapMath();
    TestChassisWheelSpeedDesaturation();
    TestChassisDirectionalTrim();
    TestLineController();
    TestYawWrap();
    puts("control tests passed");
    return 0;
}
