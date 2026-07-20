#ifndef CONTROL_E25_CORNER_DETECTOR_H_
#define CONTROL_E25_CORNER_DETECTOR_H_

#include <stdint.h>

typedef struct {
    uint8_t required_active_mask;
    uint8_t max_active_sensors;
    uint32_t confirm_ms;
    uint32_t accumulation_window_ms;
    uint32_t release_ms;
    uint32_t initial_guard_ms;
    uint32_t min_event_interval_ms;
    float initial_guard_distance_m;
    float min_event_distance_m;
    float search_start_distance_m;
    float search_end_distance_m;
    float approach_ramp_distance_m;
    float approach_speed_mps;
    float final_approach_start_distance_m;
    float final_approach_ramp_distance_m;
    float final_approach_speed_mps;
} e25_corner_detector_config_t;

typedef struct {
    e25_corner_detector_config_t config;
    uint8_t armed;
    uint8_t candidate_active;
    uint8_t release_active;
    uint8_t have_event;
    uint32_t started_ms;
    uint32_t candidate_since_ms;
    uint32_t release_since_ms;
    uint32_t last_event_ms;
    float started_distance_m;
    float last_event_distance_m;
    float last_event_segment_distance_m;
    float distance_since_reference_m;
    uint32_t event_count;
    uint8_t marker_seen_mask;
    uint8_t approach_active;
    uint8_t search_expired;
} e25_corner_detector_t;

void E25CornerDetector_Init(e25_corner_detector_t *detector,
                            const e25_corner_detector_config_t *config,
                            uint32_t now_ms,
                            float distance_m);
uint8_t E25CornerDetector_Update(e25_corner_detector_t *detector,
                                 uint32_t now_ms,
                                 float distance_m,
                                 uint8_t line_detected,
                                 uint8_t line_bits);
uint8_t E25CornerDetector_IsApproaching(
    const e25_corner_detector_t *detector);
uint8_t E25CornerDetector_SearchExpired(
    const e25_corner_detector_t *detector);
float E25CornerDetector_LastEventSegmentDistance(
    const e25_corner_detector_t *detector);
float E25CornerDetector_LimitSpeed(
    const e25_corner_detector_t *detector,
    float requested_speed_mps);
float E25CornerDetector_LimitSpeedForTurn(
    const e25_corner_detector_t *detector,
    float requested_speed_mps,
    float turn_entry_speed_mps);

#endif /* CONTROL_E25_CORNER_DETECTOR_H_ */
