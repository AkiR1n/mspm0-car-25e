#ifndef CONTROL_E25_MISSION_H_
#define CONTROL_E25_MISSION_H_

#include <stdint.h>

typedef enum {
    E25_MISSION_IDLE = 0,
    E25_MISSION_READY,
    E25_MISSION_RUNNING,
    E25_MISSION_STOPPING,
    E25_MISSION_FINISHED,
    E25_MISSION_FAULT,
} e25_mission_state_t;

typedef enum {
    E25_FAULT_NONE = 0,
    E25_FAULT_INVALID_CONFIG,
    E25_FAULT_LINE_LOST,
    E25_FAULT_IMU,
    E25_FAULT_SUPERVISOR_LINK,
    E25_FAULT_RUNTIME_TIMEOUT,
    E25_FAULT_STOP_TIMEOUT,
    E25_FAULT_ESTOP,
    E25_FAULT_ABORTED,
    E25_FAULT_CORNER_NAVIGATION,
} e25_fault_t;

typedef struct {
    float cruise_speed_mps;
    float expected_side_length_m;
    uint32_t max_runtime_ms;
    uint32_t line_loss_fault_ms;
    uint32_t stopped_confirm_ms;
    uint32_t stop_timeout_ms;
    uint8_t vertices_per_lap;
    uint8_t max_laps;
    uint8_t require_imu;
    uint8_t require_supervisor_link;
} e25_mission_config_t;

typedef struct {
    uint32_t now_ms;
    float distance_m;
    uint8_t line_detected;
    uint8_t line_loss_allowed;
    uint8_t imu_healthy;
    uint8_t supervisor_link_healthy;
    uint8_t corner_navigation_healthy;
    uint8_t vehicle_stopped;
    uint8_t corner_event;
} e25_mission_input_t;

typedef struct {
    e25_mission_state_t state;
    e25_fault_t fault;
    uint8_t drive_enabled;
    uint8_t target_laps;
    uint8_t completed_laps;
    uint8_t vertex_in_lap;
    uint32_t total_vertices;
    uint32_t elapsed_ms;
    float phase;
    float requested_speed_mps;
    uint8_t corner_event;
    uint8_t lap_event;
    uint8_t stop_event;
    uint8_t finish_event;
    uint8_t fault_event;
} e25_mission_output_t;

typedef struct {
    e25_mission_config_t config;
    e25_mission_output_t output;
    uint32_t armed_ms;
    uint32_t started_ms;
    uint32_t stop_started_ms;
    uint32_t stopped_since_ms;
    uint32_t line_lost_since_ms;
    float started_distance_m;
    float last_corner_distance_m;
    uint8_t line_loss_active;
    uint8_t stopped_active;
} e25_mission_t;

void E25Mission_Init(e25_mission_t *mission,
                     const e25_mission_config_t *config);
uint8_t E25Mission_Arm(e25_mission_t *mission,
                       uint8_t target_laps,
                       uint32_t now_ms,
                       float distance_m);
uint8_t E25Mission_Start(e25_mission_t *mission,
                         uint32_t now_ms,
                         float distance_m);
void E25Mission_Reset(e25_mission_t *mission);
void E25Mission_Abort(e25_mission_t *mission,
                      e25_fault_t fault,
                      uint32_t now_ms);
void E25Mission_Step(e25_mission_t *mission,
                     const e25_mission_input_t *input);
void E25Mission_GetOutput(const e25_mission_t *mission,
                          e25_mission_output_t *output);
const char *E25Mission_StateName(e25_mission_state_t state);
const char *E25Mission_FaultName(e25_fault_t fault);

#endif /* CONTROL_E25_MISSION_H_ */
