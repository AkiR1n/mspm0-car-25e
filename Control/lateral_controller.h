#ifndef CONTROL_LATERAL_CONTROLLER_H_
#define CONTROL_LATERAL_CONTROLLER_H_

#include <stdint.h>

typedef struct {
    float sensor_pitch_m;
    float sensor_forward_offset_m;
    float reference_speed_mps;
    float minimum_lookahead_m;
    float lookahead_m;
    float maximum_heading_offset_deg;
    float lateral_gain;
    float heading_kp;
    float yaw_rate_kp;
    float maximum_angular_speed_radps;
    float command_slew_rate_radps2;
    float line_filter_time_constant_s;
    float gyro_filter_time_constant_s;
    uint8_t maximum_active_sensors;
} lateral_controller_config_t;

typedef struct {
    float forward_speed_mps;
    float line_position_normalized;
    uint8_t line_detected;
    uint8_t line_active_count;
    uint8_t line_pattern_contiguous;
    float yaw_deg;
    float gyro_z_dps;
    uint8_t imu_healthy;
    float segment_yaw_deg;
    uint8_t segment_yaw_valid;
    float dt_s;
} lateral_controller_input_t;

typedef struct {
    uint8_t valid;
    uint8_t reference_valid;
    float line_confidence;
    float segment_yaw_deg;
    float front_offset_m;
    float compensated_offset_m;
    float heading_offset_deg;
    float target_yaw_deg;
    float yaw_error_deg;
    float yaw_rate_target_dps;
    float yaw_rate_error_dps;
    float command_w_radps;
} lateral_controller_output_t;

typedef struct {
    lateral_controller_config_t config;
    lateral_controller_output_t output;
    float filtered_front_offset_m;
    float filtered_gyro_radps;
    float segment_yaw_deg;
    float previous_command_w_radps;
    uint8_t line_filter_initialized;
    uint8_t gyro_filter_initialized;
    uint8_t reference_valid;
} lateral_controller_t;

uint8_t LateralController_ConfigValid(const lateral_controller_config_t *config);
void LateralController_Init(lateral_controller_t *controller,
                            const lateral_controller_config_t *config);
void LateralController_Reset(lateral_controller_t *controller);
uint8_t LateralController_SetConfig(lateral_controller_t *controller,
                                    const lateral_controller_config_t *config);
lateral_controller_output_t LateralController_Update(lateral_controller_t *controller,
                                                     const lateral_controller_input_t *input);

#endif /* CONTROL_LATERAL_CONTROLLER_H_ */
