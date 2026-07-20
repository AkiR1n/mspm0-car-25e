#ifndef CONTROL_E25_SPEED_PLANNER_H_
#define CONTROL_E25_SPEED_PLANNER_H_

#include <stdint.h>

#define E25_SPEED_PLANNER_SEGMENT_COUNT 4u

typedef struct {
    float nominal_marker_distance_m;
    float marker_distance_min_m;
    float marker_distance_max_m;
    float marker_distance_alpha;
    float braking_margin_m;
    float entry_speed_mps;
    float max_accel_mps2;
    float max_decel_mps2;
    float max_jerk_mps3;
    float speed_response_s;
    float measured_speed_blend;
} e25_speed_planner_config_t;

typedef struct {
    float speed_mps;
    float speed_limit_mps;
    float acceleration_mps2;
    float jerk_mps3;
    float segment_distance_m;
    float remaining_distance_m;
    float expected_marker_distance_m;
    uint8_t braking_active;
} e25_speed_planner_output_t;

typedef struct {
    e25_speed_planner_config_t config;
    e25_speed_planner_output_t output;
    float marker_distance_m[E25_SPEED_PLANNER_SEGMENT_COUNT];
} e25_speed_planner_t;

void E25SpeedPlanner_Init(e25_speed_planner_t *planner,
                          const e25_speed_planner_config_t *config);
void E25SpeedPlanner_Reset(e25_speed_planner_t *planner,
                           float speed_mps);
void E25SpeedPlanner_Sync(e25_speed_planner_t *planner,
                          float speed_mps);
void E25SpeedPlanner_NoteMarker(e25_speed_planner_t *planner,
                                uint8_t segment_index,
                                float segment_distance_m);
float E25SpeedPlanner_Update(e25_speed_planner_t *planner,
                             uint8_t segment_index,
                             float segment_distance_m,
                             float requested_speed_mps,
                             float measured_speed_mps,
                             float dt_s);

#endif /* CONTROL_E25_SPEED_PLANNER_H_ */
