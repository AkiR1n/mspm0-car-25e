#ifndef CONTROL_E25_CORNER_NAV_H_
#define CONTROL_E25_CORNER_NAV_H_

#include <stdint.h>

typedef enum {
    E25_CORNER_NAV_TRACK = 0,
    E25_CORNER_NAV_ADVANCE,
    E25_CORNER_NAV_SETTLE,
    E25_CORNER_NAV_TURN_LEFT,
    E25_CORNER_NAV_REACQUIRE,
    E25_CORNER_NAV_FAULT,
    E25_CORNER_NAV_ALIGN_LINE,
    E25_CORNER_NAV_EDGE_RECOVER,
} e25_corner_nav_state_t;

typedef enum {
    E25_CORNER_NAV_FAULT_NONE = 0,
    E25_CORNER_NAV_FAULT_INVALID_CONFIG,
    E25_CORNER_NAV_FAULT_ADVANCE_TIMEOUT,
    E25_CORNER_NAV_FAULT_TURN_TIMEOUT,
    E25_CORNER_NAV_FAULT_WRONG_DIRECTION,
    E25_CORNER_NAV_FAULT_REACQUIRE_TIMEOUT,
    E25_CORNER_NAV_FAULT_REACQUIRE_ANGLE,
    E25_CORNER_NAV_FAULT_MARKER_NOT_FOUND,
} e25_corner_nav_fault_t;

typedef enum {
    E25_CORNER_NAV_COMMAND_STOP = 0,
    E25_CORNER_NAV_COMMAND_LINE,
    E25_CORNER_NAV_COMMAND_HEADING,
    E25_CORNER_NAV_COMMAND_TWIST,
} e25_corner_nav_command_t;

enum {
    E25_CORNER_NAV_GATE_CENTERED = 1u << 0,
    E25_CORNER_NAV_GATE_PREQUAL_ANGLE = 1u << 1,
    E25_CORNER_NAV_GATE_LINE_READY = 1u << 2,
    E25_CORNER_NAV_GATE_FINAL_ANGLE = 1u << 3,
    E25_CORNER_NAV_GATE_GYRO_STABLE = 1u << 4,
    E25_CORNER_NAV_GATE_GYRO_READY = 1u << 5,
    E25_CORNER_NAV_GATE_FINAL_APPROACH_BOOST = 1u << 6,
    E25_CORNER_NAV_GATE_LINE_ALIGNMENT_ACTIVE = 1u << 7,
};

typedef struct {
    float advance_distance_m;
    float advance_speed_mps;
    float advance_max_angular_speed_radps;
    uint32_t advance_timeout_ms;
    uint32_t settle_ms;
    uint8_t rolling_turn_enable;
    float rolling_turn_speed_mps;
    float rolling_turn_radius_m;
    float rolling_wheel_base_m;
    uint32_t rolling_entry_ramp_ms;
    float rolling_turn_slew_rate_radps2;
    float rolling_brake_response_s;
    float rolling_exit_speed_mps;
    float turn_angle_deg;
    float turn_brake_angle_deg;
    float turn_tolerance_deg;
    float turn_min_angular_speed_radps;
    float turn_max_angular_speed_radps;
    uint32_t turn_timeout_ms;
    float wrong_direction_fault_deg;
    uint8_t reacquire_preview_mask;
    float reacquire_preview_min_angle_deg;
    uint8_t reacquire_line_mask;
    uint8_t reacquire_max_active_sensors;
    float reacquire_position_tolerance;
    uint32_t reacquire_confirm_ms;
    float reacquire_final_tolerance_deg;
    float reacquire_final_min_angular_speed_radps;
    uint32_t reacquire_gyro_confirm_ms;
    float reacquire_max_gyro_dps;
    float reacquire_angular_speed_radps;
    float reacquire_reverse_max_angular_speed_radps;
    float reacquire_angle_kp_radps_per_deg;
    float reacquire_gyro_kd_radps_per_dps;
    float reacquire_line_kp_radps;
    float reacquire_slew_rate_radps2;
    float reacquire_creep_speed_mps;
    float reacquire_creep_min_angle_deg;
    float reacquire_creep_max_gyro_dps;
    float reacquire_creep_stop_gyro_dps;
    float reacquire_creep_max_abs_line_position;
    float reacquire_min_angle_deg;
    float reacquire_max_angle_deg;
    uint32_t reacquire_timeout_ms;
    float align_line_max_abs_position;
    float align_line_speed_mps;
    uint32_t align_line_timeout_ms;
    float edge_recover_speed_mps;
    uint32_t edge_recover_timeout_ms;
} e25_corner_nav_config_t;

typedef struct {
    uint32_t now_ms;
    float distance_m;
    float yaw_deg;
    float yaw_unwrapped_deg;
    float gyro_z_dps;
    float linear_speed_mps;
    uint8_t line_detected;
    uint8_t line_bits;
    float line_position_normalized;
    uint8_t line_active_count;
    uint8_t line_pattern_contiguous;
    uint8_t corner_trigger;
    uint8_t corner_search_expired;
} e25_corner_nav_input_t;

typedef struct {
    e25_corner_nav_state_t state;
    e25_corner_nav_fault_t fault;
    e25_corner_nav_command_t command;
    uint8_t line_required;
    float linear_speed_mps;
    float angular_speed_radps;
    float target_yaw_deg;
    float turn_progress_deg;
    uint16_t reacquire_line_evidence_ms;
    uint16_t reacquire_gyro_evidence_ms;
    uint8_t reacquire_gate_flags;
    uint8_t corner_started_event;
    uint8_t corner_completed_event;
    uint8_t fault_event;
} e25_corner_nav_output_t;

typedef struct {
    e25_corner_nav_config_t config;
    e25_corner_nav_output_t output;
    uint32_t state_started_ms;
    uint32_t line_candidate_since_ms;
    uint32_t gyro_candidate_since_ms;
    uint32_t last_command_ms;
    float trigger_distance_m;
    float trigger_yaw_deg;
    float trigger_yaw_unwrapped_deg;
    float turn_command_radps;
    float rolling_entry_start_speed_mps;
    float rolling_entry_linear_speed_mps;
    float reacquire_linear_speed_mps;
    float reacquire_command_radps;
    uint8_t line_candidate_active;
    uint8_t gyro_candidate_active;
    uint8_t reacquire_creep_active;
} e25_corner_nav_t;

void E25CornerNav_Init(e25_corner_nav_t *navigation,
                       const e25_corner_nav_config_t *config);
void E25CornerNav_Reset(e25_corner_nav_t *navigation);
void E25CornerNav_Step(e25_corner_nav_t *navigation,
                       const e25_corner_nav_input_t *input);
const char *E25CornerNav_StateName(e25_corner_nav_state_t state);
const char *E25CornerNav_FaultName(e25_corner_nav_fault_t fault);

#endif /* CONTROL_E25_CORNER_NAV_H_ */
