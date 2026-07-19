#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "chassis_kinematics.h"
#include "car_tuning.h"
#include "line_controller.h"
#include "line_observation.h"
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

static void TestRuntimeTuningValidation(void) {
    car_tuning_t tuning = {
        .line_kp = 0.067f,
        .line_ki = 0.0f,
        .line_kd = 0.0004f,
        .line_max_w_radps = 2.6f,
        .right_forward_scale = 0.975f,
        .e25_cruise_speed_mps = 0.12f,
    };
    car_tuning_field_t field;
    float minimum;
    float maximum;

    assert(CarTuning_IsValid(&tuning) != 0u);
    assert(CarTuning_FieldFromName("line_kp", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_KP);
    assert(CarTuning_GetBounds(field, &minimum, &maximum) != 0u);
    assert(minimum == 0.0f);
    assert(maximum == 3.0f);
    assert(CarTuning_SetValue(&tuning, field, 0.6f) != 0u);
    assert(Near(tuning.line_kp, 0.6f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 3.1f) == 0u);
    assert(Near(tuning.line_kp, 0.6f, 1e-6f));
    assert(CarTuning_FieldFromName("unknown", &field) == 0u);
    tuning.e25_cruise_speed_mps = NAN;
    assert(CarTuning_IsValid(&tuning) == 0u);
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
        ChassisKinematics_FromTwist(0.35f, 3.5f, 0.12f, 0.35f);
    const chassis_wheel_targets_t in_place =
        ChassisKinematics_FromTwist(0.0f, 0.75f, 0.12f, 0.0f);
    const chassis_wheel_targets_t fine_left_arc =
        ChassisKinematics_FromTwist(0.05f, 0.75f, 0.12f, 0.0f);
    const chassis_wheel_targets_t fine_right_arc =
        ChassisKinematics_FromTwist(0.05f, -0.25f, 0.12f, 0.0f);

    assert(Near(targets.left_mps, 0.0875f, 1e-6f));
    assert(Near(targets.right_mps, 0.35f, 1e-6f));
    assert(targets.scale < 1.0f);
    assert(Near(in_place.left_mps, -0.045f, 1e-6f));
    assert(Near(in_place.right_mps, 0.045f, 1e-6f));
    assert(Near(fine_left_arc.left_mps, 0.005f, 1e-6f));
    assert(Near(fine_left_arc.right_mps, 0.095f, 1e-6f));
    assert(Near(fine_right_arc.left_mps, 0.065f, 1e-6f));
    assert(Near(fine_right_arc.right_mps, 0.035f, 1e-6f));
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

static void TestSevenPointLineObservation(void) {
    line_observation_t observation =
        LineObservation_FromBits(0x04u, -1);
    uint16_t raw_bits;

    assert(observation.active_count == 1u);
    assert(observation.span_pitches == 0u);
    assert(observation.contiguous != 0u);
    assert(Near(observation.position_normalized, 1.0f / 3.0f, 1e-6f));

    observation = LineObservation_FromBits(0x0Cu, -1);
    assert(observation.active_count == 2u);
    assert(observation.span_pitches == 1u);
    assert(observation.contiguous != 0u);
    assert(Near(observation.position_normalized, 1.0f / 6.0f, 1e-6f));

    observation = LineObservation_FromBits(0x08u, -1);
    assert(Near(observation.position_normalized, 0.0f, 1e-6f));

    observation = LineObservation_FromBits(0x15u, -1);
    assert(observation.active_count == 3u);
    assert(observation.span_pitches == 4u);
    assert(observation.contiguous == 0u);

    observation = LineObservation_FromBits(0u, -1);
    assert(observation.active_count == 0u);
    assert(observation.contiguous == 0u);

    for (raw_bits = 0u; raw_bits <= 0xFFu; ++raw_bits) {
        const uint8_t bits = (uint8_t)raw_bits & 0x7Fu;
        const line_observation_t positive =
            LineObservation_FromBits((uint8_t)raw_bits, 1);
        const line_observation_t negative =
            LineObservation_FromBits((uint8_t)raw_bits, -1);
        uint8_t expected_count = 0u;
        uint8_t first_active = 7u;
        uint8_t last_active = 0u;
        uint8_t seen_gap = 0u;
        uint8_t expected_contiguous = 1u;
        uint8_t index;

        for (index = 0u; index < 7u; ++index) {
            if ((bits & (uint8_t)(1u << index)) != 0u) {
                if (seen_gap != 0u) {
                    expected_contiguous = 0u;
                }
                if (first_active == 7u) {
                    first_active = index;
                }
                last_active = index;
                ++expected_count;
            } else if (first_active != 7u) {
                seen_gap = 1u;
            }
        }

        assert(positive.active_count == expected_count);
        assert(negative.active_count == expected_count);
        assert(Near(positive.position_normalized,
                    -negative.position_normalized,
                    1e-6f));
        assert(positive.position_normalized >= -1.0f);
        assert(positive.position_normalized <= 1.0f);
        if (expected_count == 0u) {
            assert(positive.contiguous == 0u);
            assert(positive.span_pitches == 0u);
        } else {
            assert(positive.contiguous == expected_contiguous);
            assert(positive.span_pitches ==
                   (uint8_t)(last_active - first_active));
        }
    }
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
    TestRuntimeTuningValidation();
    TestPidClampAndReset();
    TestPidDynamicLimitIncludesFeedforwardHeadroom();
    TestWrapMath();
    TestChassisWheelSpeedDesaturation();
    TestChassisDirectionalTrim();
    TestSevenPointLineObservation();
    TestLineController();
    TestYawWrap();
    puts("control tests passed");
    return 0;
}
