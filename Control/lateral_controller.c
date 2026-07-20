#include "lateral_controller.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define LATERAL_DEG_TO_RAD 0.01745329251994329577f
#define LATERAL_RAD_TO_DEG 57.295779513082320876f
#define LATERAL_CENTER_BLEND_START_PITCHES 0.50f
#define LATERAL_CENTER_BLEND_FULL_PITCHES 2.00f
#define LATERAL_CENTER_HEADING_LIMIT_SCALE 0.40f
#define LATERAL_CENTER_MAX_W_SCALE 0.833333333f
#define LATERAL_CENTER_RISE_SLEW_SCALE 0.50f
#define LATERAL_CENTER_FALL_SLEW_SCALE 0.35f

static float Clamp(float value, float minimum, float maximum) {
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float WrapAngleDeg(float angle_deg) {
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float LowPass(float previous, float input, float time_constant_s, float dt_s) {
    const float alpha =
        (time_constant_s <= 0.0f) ? 1.0f : Clamp(dt_s / (time_constant_s + dt_s), 0.0f, 1.0f);

    return previous + alpha * (input - previous);
}

static float SmoothStep(float value) {
    value = Clamp(value, 0.0f, 1.0f);
    return value * value * (3.0f - 2.0f * value);
}

static float Lerp(float start, float end, float amount) {
    return start + amount * (end - start);
}

uint8_t LateralController_ConfigValid(const lateral_controller_config_t *config) {
    return ((config != NULL) && isfinite(config->sensor_pitch_m) &&
            (config->sensor_pitch_m > 0.0f) && isfinite(config->sensor_forward_offset_m) &&
            (config->sensor_forward_offset_m >= 0.0f) && isfinite(config->reference_speed_mps) &&
            (config->reference_speed_mps > 0.0f) && isfinite(config->minimum_lookahead_m) &&
            (config->minimum_lookahead_m > 0.0f) && isfinite(config->lookahead_m) &&
            (config->lookahead_m >= config->minimum_lookahead_m) &&
            isfinite(config->maximum_heading_offset_deg) &&
            (config->maximum_heading_offset_deg > 0.0f) &&
            (config->maximum_heading_offset_deg <= 45.0f) && isfinite(config->lateral_gain) &&
            (config->lateral_gain > 0.0f) && isfinite(config->heading_kp) &&
            (config->heading_kp > 0.0f) && isfinite(config->yaw_rate_kp) &&
            (config->yaw_rate_kp >= 0.0f) && isfinite(config->maximum_angular_speed_radps) &&
            (config->maximum_angular_speed_radps > 0.0f) &&
            isfinite(config->command_slew_rate_radps2) &&
            (config->command_slew_rate_radps2 > 0.0f) &&
            isfinite(config->line_filter_time_constant_s) &&
            (config->line_filter_time_constant_s >= 0.0f) &&
            isfinite(config->gyro_filter_time_constant_s) &&
            (config->gyro_filter_time_constant_s >= 0.0f) &&
            (config->maximum_active_sensors > 0u) && (config->maximum_active_sensors <= 7u))
               ? 1u
               : 0u;
}

void LateralController_Reset(lateral_controller_t *controller) {
    lateral_controller_config_t config;

    if (controller == NULL) {
        return;
    }
    config = controller->config;
    memset(controller, 0, sizeof(*controller));
    controller->config = config;
}

void LateralController_Init(lateral_controller_t *controller,
                            const lateral_controller_config_t *config) {
    if (controller == NULL) {
        return;
    }
    memset(controller, 0, sizeof(*controller));
    if (LateralController_ConfigValid(config) != 0u) {
        controller->config = *config;
    }
}

uint8_t LateralController_SetConfig(lateral_controller_t *controller,
                                    const lateral_controller_config_t *config) {
    if ((controller == NULL) || (LateralController_ConfigValid(config) == 0u)) {
        return 0u;
    }
    controller->config = *config;
    LateralController_Reset(controller);
    return 1u;
}

lateral_controller_output_t LateralController_Update(lateral_controller_t *controller,
                                                     const lateral_controller_input_t *input) {
    lateral_controller_output_t output = {0};
    float front_offset_m;
    float vehicle_heading_error_rad;
    float observed_offset_pitches;
    float recovery_blend;
    float speed_scale;
    float lookahead_m;
    float maximum_heading_offset_rad;
    float heading_offset_rad;
    float yaw_error_rad;
    float maximum_angular_speed_radps;
    float maximum_rate_target_radps;
    float yaw_rate_target_radps;
    float raw_command_radps;
    float command_slew_rate_radps2;
    float maximum_command_step_radps;

    if ((controller == NULL) || (input == NULL) ||
        (LateralController_ConfigValid(&controller->config) == 0u) ||
        !isfinite(input->forward_speed_mps) || !isfinite(input->line_position_normalized) ||
        !isfinite(input->yaw_deg) || !isfinite(input->gyro_z_dps) || !isfinite(input->dt_s) ||
        (input->dt_s <= 0.0f) || (input->line_detected == 0u) ||
        (input->line_pattern_contiguous == 0u) || (input->line_active_count == 0u) ||
        (input->line_active_count > controller->config.maximum_active_sensors) ||
        (input->imu_healthy == 0u)) {
        if (controller != NULL) {
            LateralController_Reset(controller);
        }
        return output;
    }

    if (input->segment_yaw_valid != 0u) {
        if (!isfinite(input->segment_yaw_deg)) {
            LateralController_Reset(controller);
            return output;
        }
        controller->segment_yaw_deg = input->segment_yaw_deg;
        controller->reference_valid = 1u;
    } else if (controller->reference_valid == 0u) {
        controller->segment_yaw_deg = input->yaw_deg;
        controller->reference_valid = 1u;
    }

    front_offset_m = input->line_position_normalized * 3.0f * controller->config.sensor_pitch_m;
    if (controller->line_filter_initialized == 0u) {
        controller->filtered_front_offset_m = front_offset_m;
        controller->line_filter_initialized = 1u;
    } else {
        controller->filtered_front_offset_m =
            LowPass(controller->filtered_front_offset_m, front_offset_m,
                    controller->config.line_filter_time_constant_s, input->dt_s);
    }
    if (controller->gyro_filter_initialized == 0u) {
        controller->filtered_gyro_radps = input->gyro_z_dps * LATERAL_DEG_TO_RAD;
        controller->gyro_filter_initialized = 1u;
    } else {
        controller->filtered_gyro_radps =
            LowPass(controller->filtered_gyro_radps, input->gyro_z_dps * LATERAL_DEG_TO_RAD,
                    controller->config.gyro_filter_time_constant_s, input->dt_s);
    }

    vehicle_heading_error_rad =
        WrapAngleDeg(input->yaw_deg - controller->segment_yaw_deg) * LATERAL_DEG_TO_RAD;
    output.compensated_offset_m =
        controller->filtered_front_offset_m -
        controller->config.sensor_forward_offset_m * sinf(vehicle_heading_error_rad);
    /* OUT3/OUT4 is a full sensor-pitch jump even when the physical line only
     * moved a fraction of that distance. Keep a long, gentle lookahead near
     * center and blend continuously toward the recovery envelope only after
     * the observed offset is persistent and large. */
    observed_offset_pitches =
        fabsf(controller->filtered_front_offset_m) /
        controller->config.sensor_pitch_m;
    recovery_blend = SmoothStep(
        (observed_offset_pitches -
         LATERAL_CENTER_BLEND_START_PITCHES) /
        (LATERAL_CENTER_BLEND_FULL_PITCHES -
         LATERAL_CENTER_BLEND_START_PITCHES));
    speed_scale = Clamp(fabsf(input->forward_speed_mps) / controller->config.reference_speed_mps,
                        1.00f, 1.20f);
    lookahead_m =
        Lerp(controller->config.lookahead_m,
             controller->config.minimum_lookahead_m,
             recovery_blend) *
        speed_scale;
    maximum_heading_offset_rad =
        controller->config.maximum_heading_offset_deg *
        Lerp(LATERAL_CENTER_HEADING_LIMIT_SCALE,
             1.0f,
             recovery_blend) *
        LATERAL_DEG_TO_RAD;
    heading_offset_rad =
        atan2f(controller->config.lateral_gain * output.compensated_offset_m, lookahead_m);
    heading_offset_rad = Clamp(heading_offset_rad,
                               -maximum_heading_offset_rad,
                               maximum_heading_offset_rad);
    output.target_yaw_deg =
        WrapAngleDeg(controller->segment_yaw_deg + heading_offset_rad * LATERAL_RAD_TO_DEG);
    yaw_error_rad = WrapAngleDeg(output.target_yaw_deg - input->yaw_deg) * LATERAL_DEG_TO_RAD;
    maximum_angular_speed_radps =
        controller->config.maximum_angular_speed_radps *
        Lerp(LATERAL_CENTER_MAX_W_SCALE, 1.0f, recovery_blend);
    maximum_rate_target_radps =
        maximum_angular_speed_radps /
        (1.0f + controller->config.yaw_rate_kp);
    yaw_rate_target_radps = Clamp(controller->config.heading_kp * yaw_error_rad,
                                  -maximum_rate_target_radps, maximum_rate_target_radps);
    raw_command_radps =
        yaw_rate_target_radps +
        controller->config.yaw_rate_kp * (yaw_rate_target_radps - controller->filtered_gyro_radps);
    raw_command_radps = Clamp(raw_command_radps,
                              -maximum_angular_speed_radps,
                              maximum_angular_speed_radps);
    if (((controller->previous_command_w_radps * raw_command_radps) >= 0.0f) &&
        (fabsf(raw_command_radps) >
         fabsf(controller->previous_command_w_radps))) {
        command_slew_rate_radps2 =
            controller->config.command_slew_rate_radps2 *
            Lerp(LATERAL_CENTER_RISE_SLEW_SCALE,
                 1.0f,
                 recovery_blend);
    } else {
        command_slew_rate_radps2 =
            controller->config.command_slew_rate_radps2 *
            Lerp(LATERAL_CENTER_FALL_SLEW_SCALE,
                 1.0f,
                 recovery_blend);
    }
    maximum_command_step_radps =
        command_slew_rate_radps2 * input->dt_s;
    controller->previous_command_w_radps +=
        Clamp(raw_command_radps - controller->previous_command_w_radps, -maximum_command_step_radps,
              maximum_command_step_radps);

    output.valid = 1u;
    output.reference_valid = controller->reference_valid;
    output.line_confidence = Clamp(1.0f - 0.20f * (float)((input->line_active_count > 2u)
                                                              ? (input->line_active_count - 2u)
                                                              : 0u),
                                   0.20f, 1.0f);
    output.segment_yaw_deg = controller->segment_yaw_deg;
    output.front_offset_m = controller->filtered_front_offset_m;
    output.heading_offset_deg = heading_offset_rad * LATERAL_RAD_TO_DEG;
    output.yaw_error_deg = yaw_error_rad * LATERAL_RAD_TO_DEG;
    output.yaw_rate_target_dps = yaw_rate_target_radps * LATERAL_RAD_TO_DEG;
    output.yaw_rate_error_dps =
        (yaw_rate_target_radps - controller->filtered_gyro_radps) * LATERAL_RAD_TO_DEG;
    output.command_w_radps = controller->previous_command_w_radps;
    controller->output = output;
    return output;
}
