#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "chassis_kinematics.h"
#include "car_tuning.h"
#include "line_controller.h"
#include "line_observation.h"
#include "lateral_controller.h"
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
        .line_kp = 1.0f,
        .line_ki = 0.0f,
        .line_kd = 0.0f,
        .line_max_w_radps = 0.9f,
        .line_gyro_damping = 0.6f,
        .line_heading_kp = 8.0f,
        .line_sensor_pitch_mm = 10.0f,
        .line_lookahead_m = 0.09f,
        .line_max_heading_deg = 14.0f,
        .right_forward_scale = 0.975f,
        .e25_cruise_speed_mps = 0.12f,
        .e25_turn_speed_mps = 0.20f,
        .e25_turn_radius_m = 0.075f,
        .e25_exit_speed_mps = 0.12f,
        .e25_entry_speed_mps = 0.26f,
        .e25_comfort_decel_mps2 = 0.90f,
        .e25_max_jerk_mps3 = 4.0f,
        .e25_marker_distance_m = 0.96f,
        .e25_braking_margin_m = 0.16f,
    };
    car_tuning_field_t field;
    float minimum;
    float maximum;

    assert(CarTuning_IsValid(&tuning) != 0u);
    assert(CarTuning_FieldFromName("line_kp", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_KP);
    assert(CarTuning_GetBounds(field, &minimum, &maximum) != 0u);
    assert(minimum == 0.1f);
    assert(maximum == 3.0f);
    assert(CarTuning_SetValue(&tuning, field, 0.6f) != 0u);
    assert(Near(tuning.line_kp, 0.6f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 3.1f) == 0u);
    assert(Near(tuning.line_kp, 0.6f, 1e-6f));
    assert(CarTuning_FieldFromName("e25_cruise", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_E25_CRUISE);
    assert(CarTuning_GetBounds(field, &minimum, &maximum) != 0u);
    assert(Near(minimum, 0.05f, 1e-6f));
    assert(Near(maximum, 1.0f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 1.0f) != 0u);
    assert(Near(tuning.e25_cruise_speed_mps, 1.0f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 1.001f) == 0u);
    assert(CarTuning_FieldFromName("e25_turn_speed", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_E25_TURN_SPEED);
    assert(CarTuning_SetValue(&tuning, field, 0.22f) != 0u);
    assert(Near(tuning.e25_turn_speed_mps, 0.22f, 1e-6f));
    assert(CarTuning_FieldFromName("e25_turn_radius", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_E25_TURN_RADIUS);
    assert(CarTuning_SetValue(&tuning, field, 0.08f) != 0u);
    assert(Near(tuning.e25_turn_radius_m, 0.08f, 1e-6f));
    assert(CarTuning_FieldFromName("e25_exit_speed", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_E25_EXIT_SPEED);
    assert(CarTuning_SetValue(&tuning, field, 0.18f) != 0u);
    assert(Near(tuning.e25_exit_speed_mps, 0.18f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 0.23f) == 0u);
    tuning.e25_turn_speed_mps = 0.35f;
    tuning.e25_turn_radius_m = 0.065f;
    assert(CarTuning_IsValid(&tuning) == 0u);
    tuning.e25_turn_speed_mps = 0.22f;
    tuning.e25_turn_radius_m = 0.08f;
    assert(CarTuning_FieldFromName("line_gyro_damping", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_GYRO_DAMPING);
    assert(CarTuning_SetValue(&tuning, field, 0.55f) != 0u);
    assert(Near(tuning.line_gyro_damping, 0.55f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 2.001f) == 0u);
    assert(CarTuning_FieldFromName("line_heading_kp", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_HEADING_KP);
    assert(CarTuning_SetValue(&tuning, field, 0.8f) != 0u);
    assert(Near(tuning.line_heading_kp, 0.8f, 1e-6f));
    assert(CarTuning_SetValue(&tuning, field, 12.001f) == 0u);
    assert(CarTuning_FieldFromName("line_sensor_pitch_mm", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_SENSOR_PITCH_MM);
    assert(CarTuning_SetValue(&tuning, field, 10.0f) != 0u);
    assert(CarTuning_SetValue(&tuning, field, 4.99f) == 0u);
    assert(CarTuning_FieldFromName("line_lookahead", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_LOOKAHEAD);
    assert(CarTuning_SetValue(&tuning, field, 0.09f) != 0u);
    assert(CarTuning_SetValue(&tuning, field, 0.059f) == 0u);
    assert(CarTuning_FieldFromName("line_max_heading_deg", &field) != 0u);
    assert(field == CAR_TUNING_FIELD_LINE_MAX_HEADING_DEG);
    assert(CarTuning_SetValue(&tuning, field, 14.0f) != 0u);
    assert(CarTuning_SetValue(&tuning, field, 30.01f) == 0u);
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

static lateral_controller_config_t MakeLateralConfig(void)
{
    const lateral_controller_config_t config = {
        .sensor_pitch_m = 0.013333333f,
        .sensor_forward_offset_m = 0.070f,
        .reference_speed_mps = 0.45f,
        .minimum_lookahead_m = 0.075f,
        .lookahead_m = 0.220f,
        .maximum_heading_offset_deg = 15.0f,
        .lateral_gain = 1.40f,
        .heading_kp = 3.0f,
        .yaw_rate_kp = 1.50f,
        .maximum_angular_speed_radps = 1.20f,
        .command_slew_rate_radps2 = 20.0f,
        .line_filter_time_constant_s = 0.050f,
        .gyro_filter_time_constant_s = 0.012f,
        .maximum_active_sensors = 4u,
    };
    return config;
}

static void TestLateralControllerDirectionAndGeometry(void)
{
    lateral_controller_t controller;
    lateral_controller_config_t config = MakeLateralConfig();
    lateral_controller_input_t input = {
        .forward_speed_mps = 0.45f,
        .line_position_normalized = 1.0f,
        .line_detected = 1u,
        .line_active_count = 1u,
        .line_pattern_contiguous = 1u,
        .yaw_deg = 0.0f,
        .gyro_z_dps = 0.0f,
        .imu_healthy = 1u,
        .segment_yaw_deg = 0.0f,
        .segment_yaw_valid = 1u,
        .dt_s = 0.01f,
    };
    lateral_controller_output_t output;

    assert(LateralController_ConfigValid(&config) != 0u);
    LateralController_Init(&controller, &config);
    output = LateralController_Update(&controller, &input);
    assert(output.valid != 0u);
    assert(output.front_offset_m > 0.029f);
    assert(output.heading_offset_deg > 13.0f);
    assert(output.command_w_radps > 0.0f);

    /* A half-pitch digital transition stays inside the long-lookahead center
     * envelope instead of being treated like an outer recovery. */
    LateralController_Reset(&controller);
    input.forward_speed_mps = 0.12f;
    input.line_position_normalized = 1.0f / 6.0f;
    input.yaw_deg = 0.0f;
    input.gyro_z_dps = 0.0f;
    output = LateralController_Update(&controller, &input);
    assert(output.heading_offset_deg > 2.2f);
    assert(output.heading_offset_deg < 2.7f);

    /* A large existing left yaw must command counter-steer before the
     * front sensor crosses to the opposite side. */
    LateralController_Reset(&controller);
    input.forward_speed_mps = 0.45f;
    input.line_position_normalized = 1.0f;
    input.yaw_deg = 18.0f;
    input.gyro_z_dps = 10.0f;
    output = LateralController_Update(&controller, &input);
    assert(output.compensated_offset_m < output.front_offset_m);
    assert(output.yaw_error_deg < 0.0f);

    input.line_pattern_contiguous = 0u;
    output = LateralController_Update(&controller, &input);
    assert(output.valid == 0u);

    input.line_pattern_contiguous = 1u;
    input.segment_yaw_deg = NAN;
    output = LateralController_Update(&controller, &input);
    assert(output.valid == 0u);
    assert(controller.reference_valid == 0u);
    assert(Near(controller.previous_command_w_radps, 0.0f, 1e-6f));
}

typedef struct {
    float distance_m;
    float sensor_position_pitches;
    float yaw_deg;
    float yaw_rate_dps;
} lateral_sim_sample_t;

static float ClampTest(float value, float minimum, float maximum)
{
    return (value < minimum)
               ? minimum
               : ((value > maximum) ? maximum : value);
}

static void RunFittedLateralSimulation(float plant_tau_s,
                                       float plant_gain,
                                       float plant_bias_radps,
                                       float start_position_pitches,
                                       float maximum_stable_entry_m)
{
    const float dt_s = 0.01f;
    const float speed_mps = 0.45f;
    const float actual_pitch_m = 0.013333333f;
    const float sensor_forward_m = 0.070f;
    lateral_controller_config_t config = MakeLateralConfig();
    lateral_controller_t controller;
    lateral_sim_sample_t samples[201];
    float lateral_position_m =
        -start_position_pitches * actual_pitch_m;
    float yaw_rad = 0.0f;
    float yaw_rate_radps = 0.0f;
    float distance_m = 0.0f;
    uint8_t crossed_opposite_outer = 0u;
    uint8_t line_lost = 0u;
    float stable_entry_m = -1.0f;
    const int start_sign =
        (start_position_pitches < 0.0f) ? -1 : 1;

    LateralController_Init(&controller, &config);
    for (unsigned index = 0u; index < 201u; ++index) {
        const float front_offset_m =
            -lateral_position_m -
            sensor_forward_m * sinf(yaw_rad);
        const float actual_position_pitches =
            front_offset_m / actual_pitch_m;
        const uint8_t detected =
            (fabsf(actual_position_pitches) <= 3.5f) ? 1u : 0u;
        const float observed_position_pitches =
            ClampTest(roundf(actual_position_pitches * 2.0f) *
                          0.5f,
                      -3.0f,
                      3.0f);
        const lateral_controller_input_t input = {
            .forward_speed_mps = speed_mps,
            .line_position_normalized =
                observed_position_pitches / 3.0f,
            .line_detected = detected,
            .line_active_count = detected,
            .line_pattern_contiguous = detected,
            .yaw_deg = yaw_rad * 57.2957795131f,
            .gyro_z_dps = yaw_rate_radps * 57.2957795131f,
            .imu_healthy = 1u,
            .segment_yaw_deg = 0.0f,
            .segment_yaw_valid = 1u,
            .dt_s = dt_s,
        };
        const lateral_controller_output_t output =
            LateralController_Update(&controller, &input);

        samples[index] = (lateral_sim_sample_t){
            .distance_m = distance_m,
            .sensor_position_pitches = actual_position_pitches,
            .yaw_deg = input.yaw_deg,
            .yaw_rate_dps = input.gyro_z_dps,
        };
        if (detected == 0u) {
            line_lost = 1u;
        }
        if (((start_sign > 0) &&
             (actual_position_pitches <= -2.0f)) ||
            ((start_sign < 0) &&
             (actual_position_pitches >= 2.0f))) {
            crossed_opposite_outer = 1u;
        }
        yaw_rate_radps +=
            ((plant_gain * output.command_w_radps +
              plant_bias_radps - yaw_rate_radps) /
             plant_tau_s) *
            dt_s;
        yaw_rad += yaw_rate_radps * dt_s;
        lateral_position_m +=
            speed_mps * sinf(yaw_rad) * dt_s;
        distance_m += speed_mps * dt_s;
    }

    for (unsigned entry = 0u; entry < 201u; ++entry) {
        unsigned confirmation = entry;
        uint8_t held_center = 1u;

        if (fabsf(samples[entry].sensor_position_pitches) > 0.5f) {
            continue;
        }
        while ((confirmation < 201u) &&
               ((samples[confirmation].distance_m -
                 samples[entry].distance_m) < 0.20f)) {
            if (fabsf(samples[confirmation]
                          .sensor_position_pitches) > 1.0f) {
                held_center = 0u;
            }
            ++confirmation;
        }
        if ((confirmation < 201u) && (held_center != 0u) &&
            (fabsf(samples[confirmation].yaw_deg) <= 3.0f) &&
            (fabsf(samples[confirmation].yaw_rate_dps) <= 5.0f)) {
            stable_entry_m = samples[entry].distance_m;
            break;
        }
    }
    if ((line_lost != 0u) ||
        (crossed_opposite_outer != 0u) ||
        (stable_entry_m < 0.0f) ||
        (stable_entry_m > maximum_stable_entry_m)) {
        fprintf(stderr,
                "lateral simulation failed: tau=%.3f gain=%.3f "
                "bias=%.3f start=%.1f stable=%.4f lost=%u crossed=%u\n",
                (double)plant_tau_s,
                (double)plant_gain,
                (double)plant_bias_radps,
                (double)start_position_pitches,
                (double)stable_entry_m,
                line_lost,
                crossed_opposite_outer);
    }
    assert(line_lost == 0u);
    assert(crossed_opposite_outer == 0u);
    assert(stable_entry_m >= 0.0f);
    assert(stable_entry_m <= maximum_stable_entry_m);
}

static void TestLateralControllerCenteredHighSpeedDisturbance(void)
{
    const float dt_s = 0.01f;
    const float speed_mps = 0.45f;
    const float pitch_m = 0.013333333f;
    const float sensor_forward_m = 0.070f;
    const float plant_tau_s = 0.136f;
    const float plant_gain = 1.063f;
    const float plant_bias_radps = -0.0587f;
    lateral_controller_config_t config = MakeLateralConfig();
    lateral_controller_t controller;
    float lateral_position_m = 0.0f;
    float yaw_rad = 0.0f;
    float yaw_rate_radps = 20.0f / 57.2957795131f;
    float maximum_abs_yaw_deg = 0.0f;
    float maximum_abs_command_radps = 0.0f;
    int last_command_sign = 0;
    unsigned command_reversals = 0u;

    LateralController_Init(&controller, &config);
    for (unsigned index = 0u; index < 201u; ++index) {
        const float front_offset_m =
            -lateral_position_m -
            sensor_forward_m * sinf(yaw_rad);
        const float position_pitches =
            front_offset_m / pitch_m;
        const uint8_t detected =
            (fabsf(position_pitches) <= 3.5f) ? 1u : 0u;
        const float observed_position_pitches =
            ClampTest(roundf(position_pitches * 2.0f) * 0.5f,
                      -3.0f,
                      3.0f);
        const lateral_controller_input_t input = {
            .forward_speed_mps = speed_mps,
            .line_position_normalized =
                observed_position_pitches / 3.0f,
            .line_detected = detected,
            .line_active_count = detected,
            .line_pattern_contiguous = detected,
            .yaw_deg = yaw_rad * 57.2957795131f,
            .gyro_z_dps = yaw_rate_radps * 57.2957795131f,
            .imu_healthy = 1u,
            .segment_yaw_deg = 0.0f,
            .segment_yaw_valid = 1u,
            .dt_s = dt_s,
        };
        const lateral_controller_output_t output =
            LateralController_Update(&controller, &input);
        const int command_sign =
            (output.command_w_radps > 0.05f)
                ? 1
                : ((output.command_w_radps < -0.05f) ? -1 : 0);

        assert(output.valid != 0u);
        assert(detected != 0u);
        if ((index > 20u) && (command_sign != 0) &&
            (last_command_sign != 0) &&
            (command_sign != last_command_sign)) {
            ++command_reversals;
        }
        if (command_sign != 0) {
            last_command_sign = command_sign;
        }
        maximum_abs_yaw_deg =
            fmaxf(maximum_abs_yaw_deg, fabsf(input.yaw_deg));
        maximum_abs_command_radps =
            fmaxf(maximum_abs_command_radps,
                  fabsf(output.command_w_radps));
        yaw_rate_radps +=
            ((plant_gain * output.command_w_radps +
              plant_bias_radps - yaw_rate_radps) /
             plant_tau_s) *
            dt_s;
        yaw_rad += yaw_rate_radps * dt_s;
        lateral_position_m +=
            speed_mps * sinf(yaw_rad) * dt_s;
    }

    assert(maximum_abs_yaw_deg < 1.0f);
    assert(maximum_abs_command_radps < 0.50f);
    assert(command_reversals <= 1u);
}

static void TestLateralControllerAgainstFittedLogs(void)
{
    static const float starts[] = {-3.0f, -2.5f, 2.5f, 3.0f};
    static const struct {
        float tau_s;
        float gain;
        float bias_radps;
        float maximum_stable_entry_m;
    } plants[] = {
        {0.169f, 1.270f, -0.104f, 0.35f},
        {0.230f, 1.302f, -0.074f, 0.33f},
        {0.205f, 1.317f, -0.116f, 0.35f},
        {0.218f, 1.222f, -0.081f, 0.33f},
        {0.298f, 1.768f, -0.155f, 0.33f},
        {0.265f, 1.500f, -0.119f, 0.33f},
        {0.250f, 0.864f, -0.032f, 0.36f},
        {0.071f, 0.585f, -0.015f, 0.33f},
        {0.136f, 1.063f, -0.0587f, 0.33f},
    };

    for (unsigned plant = 0u;
         plant < sizeof(plants) / sizeof(plants[0]);
         ++plant) {
        for (unsigned start = 0u;
             start < sizeof(starts) / sizeof(starts[0]);
             ++start) {
            RunFittedLateralSimulation(plants[plant].tau_s,
                                       plants[plant].gain,
                                       plants[plant].bias_radps,
                                       starts[start],
                                       plants[plant]
                                           .maximum_stable_entry_m);
        }
    }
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
    TestLateralControllerDirectionAndGeometry();
    TestLateralControllerAgainstFittedLogs();
    TestLateralControllerCenteredHighSpeedDisturbance();
    TestYawWrap();
    puts("control tests passed");
    return 0;
}
