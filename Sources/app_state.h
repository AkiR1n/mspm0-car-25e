#ifndef APP_STATE_H_
#define APP_STATE_H_

#include <stdint.h>

#include "bmi088_yaw_pipeline.h"
#include "car_tuning.h"
#include "chassis.h"
#include "e25_mission.h"
#include "e25_corner_nav.h"
#include "e25_speed_planner.h"
#include "lateral_controller.h"

typedef enum {
    APP_MODE_BOOT = 0,
    APP_MODE_IDLE,
    APP_MODE_MANUAL,
    APP_MODE_LINE_FOLLOW,
    APP_MODE_YAW_HOLD,
    APP_MODE_E25,
    APP_MODE_ESTOP,
} app_mode_t;

typedef enum {
    CHASSIS_COMMAND_TWIST = 0,
    CHASSIS_COMMAND_WHEELS,
    CHASSIS_COMMAND_LINE,
} chassis_command_type_t;

typedef struct {
    app_mode_t requested_mode;
    chassis_command_type_t manual_type;
    float manual_v_mps;
    float manual_w_radps;
    float manual_left_mps;
    float manual_right_mps;
    uint32_t manual_updated_ms;
    float line_speed_mps;
    float target_yaw_deg;
    uint8_t e25_target_laps;
    uint32_t e25_start_sequence;
    uint32_t e25_reset_sequence;
    car_tuning_t tuning;
    uint32_t sequence;
} app_request_t;

typedef struct {
    uint8_t enabled;
    chassis_command_type_t type;
    app_mode_t source_mode;
    float v_mps;
    float w_radps;
    float left_mps;
    float right_mps;
    float line_segment_yaw_deg;
    uint8_t line_segment_yaw_valid;
    uint32_t updated_ms;
} chassis_command_t;

typedef struct {
    float left_speed_mps;
    float right_speed_mps;
    int64_t left_count;
    int64_t right_count;
    uint8_t line_bits;
    uint8_t line_detected;
    int16_t line_position;
    float line_position_normalized;
    uint8_t line_active_count;
    uint8_t line_span_pitches;
    uint8_t line_pattern_contiguous;
    uint8_t button_mask;
} car_sensor_snapshot_t;

typedef struct {
    uint8_t boot_complete;
    uint8_t estop_latched;
    app_mode_t active_mode;
    app_request_t request;
    chassis_command_t command;
    car_sensor_snapshot_t sensors;
    bmi088_yaw_output_t imu;
    chassis_debug_t control;
    lateral_controller_output_t lateral;
    e25_mission_output_t e25;
    e25_corner_nav_output_t e25_navigation;
    e25_speed_planner_output_t e25_speed_planner;
    car_tuning_t tuning;
    uint32_t uptime_ms;
    uint32_t control_stop_count;
    uint32_t last_event;
} app_state_snapshot_t;

void AppState_Init(void);
void AppState_SetBootComplete(uint8_t complete);
void AppState_SetModeRequest(app_mode_t mode);
void AppState_SetManualTwist(float v_mps, float w_radps);
void AppState_SetManualWheels(float left_mps, float right_mps);
void AppState_SetLineSpeed(float speed_mps);
void AppState_SetTargetYaw(float yaw_deg);
void AppState_SetE25TargetLaps(uint8_t target_laps);
void AppState_RequestE25Start(void);
void AppState_RequestE25Reset(void);
uint32_t AppState_RequestTuning(const car_tuning_t *tuning);
void AppState_SetEstop(uint8_t latched);
void AppState_SetActiveMode(app_mode_t mode);
void AppState_GetRequest(app_request_t *request);
uint8_t AppState_IsTuningAllowed(void);
void AppState_GetTuning(car_tuning_t *active, car_tuning_t *requested);
void AppState_PublishCommand(const chassis_command_t *command);
void AppState_GetCommand(chassis_command_t *command);
void AppState_PublishSensors(const car_sensor_snapshot_t *sensors);
void AppState_PublishImu(const bmi088_yaw_output_t *imu);
void AppState_PublishControl(const chassis_debug_t *control, uint8_t stopped);
void AppState_PublishLateral(
    const lateral_controller_output_t *lateral);
void AppState_PublishE25(const e25_mission_output_t *output);
void AppState_PublishE25Navigation(const e25_corner_nav_output_t *output);
void AppState_PublishE25SpeedPlanner(
    const e25_speed_planner_output_t *output);
void AppState_PublishTuning(const car_tuning_t *tuning);
void AppState_SetLastEvent(uint32_t event);
void AppState_GetSnapshot(app_state_snapshot_t *snapshot);
const char *AppState_ModeName(app_mode_t mode);

#endif /* APP_STATE_H_ */
