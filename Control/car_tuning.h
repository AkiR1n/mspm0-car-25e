#ifndef CONTROL_CAR_TUNING_H_
#define CONTROL_CAR_TUNING_H_

#include <stdint.h>

typedef enum {
    CAR_TUNING_FIELD_LINE_KP = 0,
    CAR_TUNING_FIELD_LINE_KI,
    CAR_TUNING_FIELD_LINE_KD,
    CAR_TUNING_FIELD_LINE_MAX_W,
    CAR_TUNING_FIELD_LINE_GYRO_DAMPING,
    CAR_TUNING_FIELD_LINE_HEADING_KP,
    CAR_TUNING_FIELD_LINE_SENSOR_PITCH_MM,
    CAR_TUNING_FIELD_LINE_LOOKAHEAD,
    CAR_TUNING_FIELD_LINE_MAX_HEADING_DEG,
    CAR_TUNING_FIELD_RIGHT_FWD_SCALE,
    CAR_TUNING_FIELD_E25_CRUISE,
    CAR_TUNING_FIELD_E25_TURN_SPEED,
    CAR_TUNING_FIELD_E25_TURN_RADIUS,
    CAR_TUNING_FIELD_E25_EXIT_SPEED,
    CAR_TUNING_FIELD_E25_ENTRY_SPEED,
    CAR_TUNING_FIELD_E25_COMFORT_DECEL,
    CAR_TUNING_FIELD_E25_MAX_JERK,
    CAR_TUNING_FIELD_E25_MARKER_DISTANCE,
    CAR_TUNING_FIELD_E25_BRAKING_MARGIN,
    CAR_TUNING_FIELD_COUNT,
} car_tuning_field_t;

typedef struct {
    float line_kp;
    float line_ki;
    float line_kd;
    float line_max_w_radps;
    float line_gyro_damping;
    float line_heading_kp;
    float line_sensor_pitch_mm;
    float line_lookahead_m;
    float line_max_heading_deg;
    float right_forward_scale;
    float e25_cruise_speed_mps;
    float e25_turn_speed_mps;
    float e25_turn_radius_m;
    float e25_exit_speed_mps;
    float e25_entry_speed_mps;
    float e25_comfort_decel_mps2;
    float e25_max_jerk_mps3;
    float e25_marker_distance_m;
    float e25_braking_margin_m;
    uint32_t revision;
} car_tuning_t;

uint8_t CarTuning_IsValid(const car_tuning_t *tuning);
uint8_t CarTuning_FieldFromName(const char *name,
                                car_tuning_field_t *field);
const char *CarTuning_FieldName(car_tuning_field_t field);
uint8_t CarTuning_GetBounds(car_tuning_field_t field,
                            float *minimum,
                            float *maximum);
uint8_t CarTuning_SetValue(car_tuning_t *tuning,
                           car_tuning_field_t field,
                           float value);

#endif /* CONTROL_CAR_TUNING_H_ */
