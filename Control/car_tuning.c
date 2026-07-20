#include "car_tuning.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    const char *name;
    float minimum;
    float maximum;
} tuning_field_info_t;

static const tuning_field_info_t k_field_info[CAR_TUNING_FIELD_COUNT] = {
    [CAR_TUNING_FIELD_LINE_KP] = {"line_kp", 0.1f, 3.0f},
    [CAR_TUNING_FIELD_LINE_KI] = {"line_ki", 0.0f, 1.0f},
    [CAR_TUNING_FIELD_LINE_KD] = {"line_kd", 0.0f, 0.2f},
    [CAR_TUNING_FIELD_LINE_MAX_W] = {"line_max_w", 0.05f, 2.6f},
    [CAR_TUNING_FIELD_LINE_GYRO_DAMPING] = {
        "line_gyro_damping", 0.0f, 2.0f},
    [CAR_TUNING_FIELD_LINE_HEADING_KP] = {
        "line_heading_kp", 0.1f, 12.0f},
    [CAR_TUNING_FIELD_LINE_SENSOR_PITCH_MM] = {
        "line_sensor_pitch_mm", 5.0f, 20.0f},
    [CAR_TUNING_FIELD_LINE_LOOKAHEAD] = {
        "line_lookahead", 0.075f, 0.30f},
    [CAR_TUNING_FIELD_LINE_MAX_HEADING_DEG] = {
        "line_max_heading_deg", 3.0f, 30.0f},
    [CAR_TUNING_FIELD_RIGHT_FWD_SCALE] = {
        "right_fwd_scale", 0.85f, 1.10f},
    [CAR_TUNING_FIELD_E25_CRUISE] = {"e25_cruise", 0.05f, 1.00f},
    [CAR_TUNING_FIELD_E25_TURN_SPEED] = {
        "e25_turn_speed", 0.10f, 0.35f},
    [CAR_TUNING_FIELD_E25_TURN_RADIUS] = {
        "e25_turn_radius", 0.065f, 0.20f},
    [CAR_TUNING_FIELD_E25_EXIT_SPEED] = {
        "e25_exit_speed", 0.05f, 0.30f},
    [CAR_TUNING_FIELD_E25_ENTRY_SPEED] = {
        "e25_entry_speed", 0.20f, 0.35f},
    [CAR_TUNING_FIELD_E25_COMFORT_DECEL] = {
        "e25_comfort_decel", 0.40f, 1.50f},
    [CAR_TUNING_FIELD_E25_MAX_JERK] = {
        "e25_max_jerk", 1.00f, 8.00f},
    [CAR_TUNING_FIELD_E25_MARKER_DISTANCE] = {
        "e25_marker_distance", 0.88f, 1.05f},
    [CAR_TUNING_FIELD_E25_BRAKING_MARGIN] = {
        "e25_braking_margin", 0.05f, 0.25f},
};

static uint8_t ValueInBounds(car_tuning_field_t field, float value)
{
    if (((unsigned)field >= (unsigned)CAR_TUNING_FIELD_COUNT) ||
        !isfinite(value)) {
        return 0u;
    }
    return ((value >= k_field_info[field].minimum) &&
            (value <= k_field_info[field].maximum))
               ? 1u
               : 0u;
}

uint8_t CarTuning_IsValid(const car_tuning_t *tuning)
{
    return ((tuning != NULL) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_KP,
                           tuning->line_kp) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_KI,
                           tuning->line_ki) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_KD,
                           tuning->line_kd) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_MAX_W,
                           tuning->line_max_w_radps) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_GYRO_DAMPING,
                           tuning->line_gyro_damping) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_HEADING_KP,
                           tuning->line_heading_kp) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_SENSOR_PITCH_MM,
                           tuning->line_sensor_pitch_mm) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_LOOKAHEAD,
                           tuning->line_lookahead_m) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_LINE_MAX_HEADING_DEG,
                           tuning->line_max_heading_deg) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_RIGHT_FWD_SCALE,
                           tuning->right_forward_scale) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_CRUISE,
                           tuning->e25_cruise_speed_mps) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_TURN_SPEED,
                           tuning->e25_turn_speed_mps) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_TURN_RADIUS,
                           tuning->e25_turn_radius_m) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_EXIT_SPEED,
                           tuning->e25_exit_speed_mps) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_ENTRY_SPEED,
                           tuning->e25_entry_speed_mps) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_COMFORT_DECEL,
                           tuning->e25_comfort_decel_mps2) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_MAX_JERK,
                           tuning->e25_max_jerk_mps3) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_MARKER_DISTANCE,
                           tuning->e25_marker_distance_m) != 0u) &&
            (ValueInBounds(CAR_TUNING_FIELD_E25_BRAKING_MARGIN,
                           tuning->e25_braking_margin_m) != 0u) &&
            (tuning->e25_exit_speed_mps <=
             tuning->e25_turn_speed_mps) &&
            (tuning->e25_entry_speed_mps >=
             tuning->e25_turn_speed_mps) &&
            (tuning->e25_braking_margin_m <
             tuning->e25_marker_distance_m) &&
            ((tuning->e25_turn_speed_mps /
              tuning->e25_turn_radius_m) <= 3.40f))
               ? 1u
               : 0u;
}

uint8_t CarTuning_FieldFromName(const char *name,
                                car_tuning_field_t *field)
{
    if ((name == NULL) || (field == NULL)) {
        return 0u;
    }
    for (unsigned index = 0u;
         index < (unsigned)CAR_TUNING_FIELD_COUNT;
         ++index) {
        if (strcmp(name, k_field_info[index].name) == 0) {
            *field = (car_tuning_field_t)index;
            return 1u;
        }
    }
    return 0u;
}

const char *CarTuning_FieldName(car_tuning_field_t field)
{
    if ((unsigned)field >= (unsigned)CAR_TUNING_FIELD_COUNT) {
        return "unknown";
    }
    return k_field_info[field].name;
}

uint8_t CarTuning_GetBounds(car_tuning_field_t field,
                            float *minimum,
                            float *maximum)
{
    if (((unsigned)field >= (unsigned)CAR_TUNING_FIELD_COUNT) ||
        (minimum == NULL) || (maximum == NULL)) {
        return 0u;
    }
    *minimum = k_field_info[field].minimum;
    *maximum = k_field_info[field].maximum;
    return 1u;
}

uint8_t CarTuning_SetValue(car_tuning_t *tuning,
                           car_tuning_field_t field,
                           float value)
{
    car_tuning_t candidate;

    if ((tuning == NULL) || (ValueInBounds(field, value) == 0u)) {
        return 0u;
    }
    candidate = *tuning;
    switch (field) {
    case CAR_TUNING_FIELD_LINE_KP:
        candidate.line_kp = value;
        break;
    case CAR_TUNING_FIELD_LINE_KI:
        candidate.line_ki = value;
        break;
    case CAR_TUNING_FIELD_LINE_KD:
        candidate.line_kd = value;
        break;
    case CAR_TUNING_FIELD_LINE_MAX_W:
        candidate.line_max_w_radps = value;
        break;
    case CAR_TUNING_FIELD_LINE_GYRO_DAMPING:
        candidate.line_gyro_damping = value;
        break;
    case CAR_TUNING_FIELD_LINE_HEADING_KP:
        candidate.line_heading_kp = value;
        break;
    case CAR_TUNING_FIELD_LINE_SENSOR_PITCH_MM:
        candidate.line_sensor_pitch_mm = value;
        break;
    case CAR_TUNING_FIELD_LINE_LOOKAHEAD:
        candidate.line_lookahead_m = value;
        break;
    case CAR_TUNING_FIELD_LINE_MAX_HEADING_DEG:
        candidate.line_max_heading_deg = value;
        break;
    case CAR_TUNING_FIELD_RIGHT_FWD_SCALE:
        candidate.right_forward_scale = value;
        break;
    case CAR_TUNING_FIELD_E25_CRUISE:
        candidate.e25_cruise_speed_mps = value;
        break;
    case CAR_TUNING_FIELD_E25_TURN_SPEED:
        candidate.e25_turn_speed_mps = value;
        break;
    case CAR_TUNING_FIELD_E25_TURN_RADIUS:
        candidate.e25_turn_radius_m = value;
        break;
    case CAR_TUNING_FIELD_E25_EXIT_SPEED:
        candidate.e25_exit_speed_mps = value;
        break;
    case CAR_TUNING_FIELD_E25_ENTRY_SPEED:
        candidate.e25_entry_speed_mps = value;
        break;
    case CAR_TUNING_FIELD_E25_COMFORT_DECEL:
        candidate.e25_comfort_decel_mps2 = value;
        break;
    case CAR_TUNING_FIELD_E25_MAX_JERK:
        candidate.e25_max_jerk_mps3 = value;
        break;
    case CAR_TUNING_FIELD_E25_MARKER_DISTANCE:
        candidate.e25_marker_distance_m = value;
        break;
    case CAR_TUNING_FIELD_E25_BRAKING_MARGIN:
        candidate.e25_braking_margin_m = value;
        break;
    case CAR_TUNING_FIELD_COUNT:
    default:
        return 0u;
    }
    if (CarTuning_IsValid(&candidate) == 0u) {
        return 0u;
    }
    *tuning = candidate;
    return 1u;
}
