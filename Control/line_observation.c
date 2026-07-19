#include "line_observation.h"

#include <stddef.h>

#define LINE_OBSERVATION_COUNT 7u

static const int8_t k_positions[LINE_OBSERVATION_COUNT] = {
    -3, -2, -1, 0, 1, 2, 3,
};

line_observation_t LineObservation_FromBits(uint8_t bits,
                                            int8_t position_sign)
{
    line_observation_t observation = {0};
    int32_t weighted_sum = 0;
    uint8_t first_active = LINE_OBSERVATION_COUNT;
    uint8_t last_active = 0u;
    uint8_t gap_seen = 0u;
    uint8_t active_run_ended = 0u;

    bits &= 0x7Fu;
    position_sign = (position_sign < 0) ? -1 : 1;
    for (uint8_t index = 0u; index < LINE_OBSERVATION_COUNT; ++index) {
        if ((bits & (uint8_t)(1u << index)) != 0u) {
            if (active_run_ended != 0u) {
                gap_seen = 1u;
            }
            if (first_active == LINE_OBSERVATION_COUNT) {
                first_active = index;
            }
            last_active = index;
            weighted_sum +=
                (int32_t)k_positions[index] * position_sign;
            ++observation.active_count;
        } else if (first_active != LINE_OBSERVATION_COUNT) {
            active_run_ended = 1u;
        }
    }

    if (observation.active_count != 0u) {
        /*
         * Report the active-pattern centroid in sensor-pitch units, then
         * normalize the outer sensors to -1/+1. This preserves information
         * from two- and three-sensor overlaps without pretending that the
         * digital array has true analog resolution.
         */
        observation.position_normalized =
            (float)weighted_sum /
            ((float)observation.active_count * 3.0f);
        observation.span_pitches =
            (uint8_t)(last_active - first_active);
        observation.contiguous = (gap_seen == 0u) ? 1u : 0u;
    }
    return observation;
}
