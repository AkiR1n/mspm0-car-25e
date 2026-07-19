#ifndef LINE_SENSOR_H_
#define LINE_SENSOR_H_

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t active_high;
    int8_t position_sign;
} line_sensor_config_t;

typedef struct {
    line_sensor_config_t config;
    uint8_t raw_bits;
    uint8_t bits;
    uint8_t detected;
    uint8_t active_count;
    uint8_t span_pitches;
    uint8_t contiguous;
    int16_t position;
    float position_normalized;
} line_sensor_t;

void LineSensor_Init(line_sensor_t *sensor, const line_sensor_config_t *config);
void LineSensor_Refresh(line_sensor_t *sensor);

#endif
