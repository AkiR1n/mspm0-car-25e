#include "car_config.h"

const motor_cfg_t CAR_LEFT_MOTOR_CONFIG = {
    .hal_id = MOTOR_HAL_LEFT,
    .min_duty = 0.10f,
    .direction_sign = -1.0f,
};

const motor_cfg_t CAR_RIGHT_MOTOR_CONFIG = {
    .hal_id = MOTOR_HAL_RIGHT,
    .min_duty = 0.10f,
    .direction_sign = -1.0f,
};

const encoder_cfg_t CAR_LEFT_ENCODER_CONFIG = {
    .hal_id = ENCODER_HAL_LEFT,
    .pulses_per_revolution = 13u * 28u * 4u,
    .wheel_radius_m = 0.0325f,
    .sample_period_s = 0.01f,
    .direction_sign = 1.0f,
};

const encoder_cfg_t CAR_RIGHT_ENCODER_CONFIG = {
    .hal_id = ENCODER_HAL_RIGHT,
    .pulses_per_revolution = 13u * 28u * 4u,
    .wheel_radius_m = 0.0325f,
    .sample_period_s = 0.01f,
    .direction_sign = -1.0f,
};

const wheel_cfg_t CAR_LEFT_WHEEL_CONFIG = {
    .speed_pid =
        {
            .kp = 0.265742f,
            .ki = 3.321770f,
            .kd = 0.0f,
            .out_min = -1.0f,
            .out_max = 1.0f,
            .integral_min = -0.5f,
            .integral_max = 0.5f,
            .d_filter_alpha = 0.85f,
            .anti_windup_enable = 1u,
            .mode = PID_MODE_POSITIONAL,
        },
    .speed_ff_gain = 1.162620f,
};

const wheel_cfg_t CAR_RIGHT_WHEEL_CONFIG = {
    .speed_pid =
        {
            .kp = 0.265832f,
            .ki = 3.322895f,
            .kd = 0.0f,
            .out_min = -1.0f,
            .out_max = 1.0f,
            .integral_min = -0.5f,
            .integral_max = 0.5f,
            .d_filter_alpha = 0.85f,
            .anti_windup_enable = 1u,
            .mode = PID_MODE_POSITIONAL,
        },
    .speed_ff_gain = 1.163013f,
};

const pid_config_t CAR_LINE_PID_CONFIG = {
    .kp = 1.40f,
    .ki = 0.0f,
    .kd = 0.0f,
    .out_min = -CAR_LINE_MAX_W_RADPS_DEFAULT,
    .out_max = CAR_LINE_MAX_W_RADPS_DEFAULT,
    .integral_min = -2.0f,
    .integral_max = 2.0f,
    .d_filter_alpha = 0.92f,
    .anti_windup_enable = 1u,
    .mode = PID_MODE_POSITIONAL,
};

const lateral_controller_config_t CAR_LATERAL_CONTROLLER_CONFIG = {
    .sensor_pitch_m = CAR_LINE_SENSOR_PITCH_MM_DEFAULT / 1000.0f,
    .sensor_forward_offset_m = 0.070f,
    .reference_speed_mps = 0.45f,
    .minimum_lookahead_m = 0.075f,
    .lookahead_m = CAR_LINE_LOOKAHEAD_M_DEFAULT,
    .maximum_heading_offset_deg =
        CAR_LINE_MAX_HEADING_DEG_DEFAULT,
    .lateral_gain = 1.40f,
    .heading_kp = CAR_LINE_HEADING_KP_DEFAULT,
    .yaw_rate_kp = CAR_LINE_GYRO_DAMPING_DEFAULT,
    .maximum_angular_speed_radps =
        CAR_LINE_MAX_W_RADPS_DEFAULT,
    .command_slew_rate_radps2 = 20.0f,
    .line_filter_time_constant_s = 0.050f,
    .gyro_filter_time_constant_s = 0.012f,
    .maximum_active_sensors = 4u,
};

const line_sensor_config_t CAR_LINE_SENSOR_CONFIG = {
    .active_high = 1u,
    .position_sign = -1,
};

const pid_config_t CAR_YAW_PID_CONFIG = {
    .kp = 0.02f,
    .ki = 0.0f,
    .kd = 0.0005f,
    .out_min = -3.5f,
    .out_max = 3.5f,
    .integral_min = -2.0f,
    .integral_max = 2.0f,
    .d_filter_alpha = 0.90f,
    .anti_windup_enable = 1u,
    .mode = PID_MODE_POSITIONAL,
};

const bmi088_imu_config_t CAR_BMI088_CONFIG = {
    .warmup_ms = 1000u,
    .bias_sample_ms = 5000u,
    .bias_std_limit_dps = 0.15f,
    .bias_abs_limit_dps = 2.0f,
    .accel_sign = {1, 1, 1},
    .gyro_sign = {1, 1, 1},
    .gyro_scale = {1.0f, 1.0f, 0.9882550f},
};

const e25_mission_config_t CAR_E25_MISSION_CONFIG = {
    .cruise_speed_mps = 0.12f,
    .expected_side_length_m = 1.0f,
    .max_runtime_ms = 120000u,
    .line_loss_fault_ms = 100u,
    .stopped_confirm_ms = 200u,
    .stop_timeout_ms = 2000u,
    .vertices_per_lap = 4u,
    .max_laps = 5u,
    .require_imu = 1u,
    .require_supervisor_link = 0u,
};

const e25_corner_detector_config_t CAR_E25_CORNER_CONFIG = {
    .required_active_mask = 0x07u,
    /* Accept the observed contiguous 0x1F marker; reject 0x3F/0x7F. */
    .max_active_sensors = 5u,
    .confirm_ms = 20u,
    .accumulation_window_ms = 60u,
    .release_ms = 50u,
    .initial_guard_ms = 300u,
    .min_event_interval_ms = 500u,
    .initial_guard_distance_m = 0.10f,
    .min_event_distance_m = 0.15f,
    .search_start_distance_m = 0.65f,
    .search_end_distance_m = 1.10f,
    .approach_ramp_distance_m = 0.25f,
    .approach_speed_mps = 0.35f,
    /* Begin matching the rolling-turn speed before the earliest observed
     * marker so motor lag cannot carry the axle beyond the vertex. */
    .final_approach_start_distance_m = 0.84f,
    .final_approach_ramp_distance_m = 0.08f,
    .final_approach_speed_mps = 0.30f,
};

const e25_corner_nav_config_t CAR_E25_CORNER_NAV_CONFIG = {
    .advance_distance_m = 0.070f,
    .advance_speed_mps = 0.08f,
    .advance_max_angular_speed_radps = 0.40f,
    .advance_timeout_ms = 2000u,
    .settle_ms = 120u,
    .rolling_turn_enable = 1u,
    .rolling_turn_speed_mps = 0.20f,
    .rolling_turn_radius_m = 0.075f,
    .rolling_wheel_base_m = CAR_WHEEL_BASE_M,
    .rolling_entry_ramp_ms = 100u,
    .rolling_turn_slew_rate_radps2 = 20.0f,
    .rolling_brake_response_s = 0.180f,
    .rolling_exit_speed_mps = 0.12f,
    .turn_angle_deg = 92.0f,
    .turn_brake_angle_deg = 75.0f,
    .turn_tolerance_deg = 3.0f,
    .turn_min_angular_speed_radps = 0.75f,
    .turn_max_angular_speed_radps = 3.40f,
    .turn_timeout_ms = 2000u,
    .wrong_direction_fault_deg = 10.0f,
    .reacquire_preview_mask = 0x04u,
    .reacquire_preview_min_angle_deg = 65.0f,
    .reacquire_line_mask = 0x7Fu,
    .reacquire_max_active_sensors = 3u,
    .reacquire_position_tolerance = 0.45f,
    .reacquire_confirm_ms = 40u,
    .reacquire_final_tolerance_deg = 2.0f,
    .reacquire_final_min_angular_speed_radps = 0.25f,
    .reacquire_gyro_confirm_ms = 20u,
    .reacquire_max_gyro_dps = 12.0f,
    .reacquire_angular_speed_radps = 1.40f,
    .reacquire_reverse_max_angular_speed_radps = 0.30f,
    .reacquire_angle_kp_radps_per_deg = 0.050f,
    .reacquire_gyro_kd_radps_per_dps = 0.010f,
    .reacquire_line_kp_radps = 0.20f,
    .reacquire_slew_rate_radps2 = 12.0f,
    .reacquire_creep_speed_mps = CAR_LINE_MIN_SPEED_MPS,
    .reacquire_creep_min_angle_deg = 80.0f,
    .reacquire_creep_max_gyro_dps = 15.0f,
    .reacquire_creep_stop_gyro_dps = 30.0f,
    .reacquire_creep_max_abs_line_position = 0.50f,
    .reacquire_min_angle_deg = 35.0f,
    .reacquire_max_angle_deg = 115.0f,
    .reacquire_timeout_ms = 2500u,
    .align_line_max_abs_position = 0.80f,
    .align_line_speed_mps = 0.18f,
    .align_line_timeout_ms = 1800u,
    .edge_recover_speed_mps = 0.12f,
    .edge_recover_timeout_ms = 1000u,
};

const e25_speed_planner_config_t CAR_E25_SPEED_PLANNER_CONFIG = {
    .nominal_marker_distance_m = 0.96f,
    .marker_distance_min_m = 0.85f,
    .marker_distance_max_m = 1.08f,
    .marker_distance_alpha = 0.20f,
    /* Static sensor/actuator margin.  The planner separately predicts the
     * dynamic distance needed to reverse acceleration under the jerk limit. */
    .braking_margin_m = 0.16f,
    .entry_speed_mps = 0.26f,
    .max_accel_mps2 = 1.20f,
    .max_decel_mps2 = 0.90f,
    .max_jerk_mps3 = 4.00f,
    .speed_response_s = 0.18f,
    .measured_speed_blend = 0.25f,
};

void CarConfig_GetDefaultTuning(car_tuning_t *tuning)
{
    if (tuning == 0) {
        return;
    }
    *tuning = (car_tuning_t){
        .line_kp = CAR_LINE_PID_CONFIG.kp,
        .line_ki = CAR_LINE_PID_CONFIG.ki,
        .line_kd = CAR_LINE_PID_CONFIG.kd,
        .line_max_w_radps = CAR_LINE_PID_CONFIG.out_max,
        .line_gyro_damping = CAR_LINE_GYRO_DAMPING_DEFAULT,
        .line_heading_kp = CAR_LINE_HEADING_KP_DEFAULT,
        .line_sensor_pitch_mm = CAR_LINE_SENSOR_PITCH_MM_DEFAULT,
        .line_lookahead_m = CAR_LINE_LOOKAHEAD_M_DEFAULT,
        .line_max_heading_deg = CAR_LINE_MAX_HEADING_DEG_DEFAULT,
        .right_forward_scale = CAR_RIGHT_FORWARD_TARGET_SCALE,
        .e25_cruise_speed_mps = CAR_E25_MISSION_CONFIG.cruise_speed_mps,
        .e25_turn_speed_mps =
            CAR_E25_CORNER_NAV_CONFIG.rolling_turn_speed_mps,
        .e25_turn_radius_m =
            CAR_E25_CORNER_NAV_CONFIG.rolling_turn_radius_m,
        .e25_exit_speed_mps =
            CAR_E25_CORNER_NAV_CONFIG.rolling_exit_speed_mps,
        .e25_entry_speed_mps =
            CAR_E25_SPEED_PLANNER_CONFIG.entry_speed_mps,
        .e25_comfort_decel_mps2 =
            CAR_E25_SPEED_PLANNER_CONFIG.max_decel_mps2,
        .e25_max_jerk_mps3 =
            CAR_E25_SPEED_PLANNER_CONFIG.max_jerk_mps3,
        .e25_marker_distance_m =
            CAR_E25_SPEED_PLANNER_CONFIG.nominal_marker_distance_m,
        .e25_braking_margin_m =
            CAR_E25_SPEED_PLANNER_CONFIG.braking_margin_m,
        .revision = 0u,
    };
}
