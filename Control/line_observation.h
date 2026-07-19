#ifndef CONTROL_LINE_OBSERVATION_H_
#define CONTROL_LINE_OBSERVATION_H_

#include <stdint.h>

typedef struct {
    float position_normalized;
    uint8_t active_count;
    uint8_t span_pitches;
    uint8_t contiguous;
} line_observation_t;

line_observation_t LineObservation_FromBits(uint8_t bits,
                                            int8_t position_sign);

#endif /* CONTROL_LINE_OBSERVATION_H_ */
