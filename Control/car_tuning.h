#ifndef CONTROL_CAR_TUNING_H_
#define CONTROL_CAR_TUNING_H_

#include <stdint.h>

typedef enum {
    CAR_TUNING_FIELD_LINE_KP = 0,
    CAR_TUNING_FIELD_LINE_KI,
    CAR_TUNING_FIELD_LINE_KD,
    CAR_TUNING_FIELD_LINE_MAX_W,
    CAR_TUNING_FIELD_RIGHT_FWD_SCALE,
    CAR_TUNING_FIELD_E25_CRUISE,
    CAR_TUNING_FIELD_COUNT,
} car_tuning_field_t;

typedef struct {
    float line_kp;
    float line_ki;
    float line_kd;
    float line_max_w_radps;
    float right_forward_scale;
    float e25_cruise_speed_mps;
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
