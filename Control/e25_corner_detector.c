#include "e25_corner_detector.h"

#include <stddef.h>

#include "wrap_math.h"

static uint8_t Popcount7(uint8_t value)
{
    uint8_t count = 0u;

    value &= 0x7Fu;
    while (value != 0u) {
        count += (uint8_t)(value & 1u);
        value >>= 1u;
    }
    return count;
}

void E25CornerDetector_Init(e25_corner_detector_t *detector,
                            const e25_corner_detector_config_t *config,
                            uint32_t now_ms,
                            float distance_m)
{
    if ((detector == NULL) || (config == NULL)) {
        return;
    }

    detector->config = *config;
    detector->armed = 1u;
    detector->candidate_active = 0u;
    detector->release_active = 0u;
    detector->have_event = 0u;
    detector->started_ms = now_ms;
    detector->candidate_since_ms = now_ms;
    detector->release_since_ms = now_ms;
    detector->last_event_ms = now_ms;
    detector->started_distance_m = distance_m;
    detector->last_event_distance_m = distance_m;
    detector->event_count = 0u;
}

uint8_t E25CornerDetector_Update(e25_corner_detector_t *detector,
                                 uint32_t now_ms,
                                 float distance_m,
                                 uint8_t line_detected,
                                 uint8_t line_bits)
{
    uint8_t candidate;

    if (detector == NULL) {
        return 0u;
    }

    candidate = ((line_detected != 0u) &&
                 ((line_bits & detector->config.required_active_mask) ==
                  detector->config.required_active_mask) &&
                 ((detector->config.max_active_sensors == 0u) ||
                  (Popcount7(line_bits) <=
                   detector->config.max_active_sensors)))
                    ? 1u
                    : 0u;

    if (candidate == 0u) {
        detector->candidate_active = 0u;
        if (detector->armed == 0u) {
            if (detector->release_active == 0u) {
                detector->release_active = 1u;
                detector->release_since_ms = now_ms;
            } else if (WrapMath_ElapsedU32(now_ms,
                                           detector->release_since_ms) >=
                       detector->config.release_ms) {
                detector->armed = 1u;
                detector->release_active = 0u;
            }
        }
        return 0u;
    }

    detector->release_active = 0u;
    if (detector->candidate_active == 0u) {
        detector->candidate_active = 1u;
        detector->candidate_since_ms = now_ms;
        return 0u;
    }
    if ((detector->armed == 0u) ||
        (WrapMath_ElapsedU32(now_ms, detector->candidate_since_ms) <
         detector->config.confirm_ms)) {
        return 0u;
    }
    if ((WrapMath_ElapsedU32(now_ms, detector->started_ms) <
         detector->config.initial_guard_ms) ||
        ((distance_m - detector->started_distance_m) <
         detector->config.initial_guard_distance_m)) {
        return 0u;
    }
    if ((detector->have_event != 0u) &&
        ((WrapMath_ElapsedU32(now_ms, detector->last_event_ms) <
          detector->config.min_event_interval_ms) ||
         ((distance_m - detector->last_event_distance_m) <
          detector->config.min_event_distance_m))) {
        return 0u;
    }

    detector->armed = 0u;
    detector->candidate_active = 0u;
    detector->have_event = 1u;
    detector->last_event_ms = now_ms;
    detector->last_event_distance_m = distance_m;
    ++detector->event_count;
    return 1u;
}
