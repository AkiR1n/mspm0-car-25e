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

static uint8_t PatternContiguous7(uint8_t value)
{
    value &= 0x7Fu;
    if (value == 0u) {
        return 0u;
    }
    while ((value & 1u) == 0u) {
        value >>= 1u;
    }
    return ((value & (uint8_t)(value + 1u)) == 0u) ? 1u : 0u;
}

static float DistanceSinceReference(const e25_corner_detector_t *detector,
                                    float distance_m)
{
    const float reference_distance_m =
        (detector->have_event != 0u)
            ? detector->last_event_distance_m
            : detector->started_distance_m;

    return distance_m - reference_distance_m;
}

static float ClampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static void ResetCandidate(e25_corner_detector_t *detector)
{
    detector->candidate_active = 0u;
    detector->marker_seen_mask = 0u;
}

static uint8_t EventGuardsPassed(const e25_corner_detector_t *detector,
                                 uint32_t now_ms,
                                 float distance_m)
{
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
    return 1u;
}

static uint8_t EmitEvent(e25_corner_detector_t *detector,
                         uint32_t now_ms,
                         float distance_m)
{
    if ((detector->armed == 0u) ||
        (EventGuardsPassed(detector, now_ms, distance_m) == 0u)) {
        return 0u;
    }

    detector->armed = 0u;
    ResetCandidate(detector);
    detector->have_event = 1u;
    detector->last_event_ms = now_ms;
    detector->last_event_segment_distance_m =
        DistanceSinceReference(detector, distance_m);
    detector->last_event_distance_m = distance_m;
    detector->distance_since_reference_m = 0.0f;
    detector->approach_active = 0u;
    detector->search_expired = 0u;
    ++detector->event_count;
    return 1u;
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
    detector->last_event_segment_distance_m = 0.0f;
    detector->distance_since_reference_m = 0.0f;
    detector->event_count = 0u;
    detector->marker_seen_mask = 0u;
    detector->approach_active = 0u;
    detector->search_expired = 0u;
}

uint8_t E25CornerDetector_Update(e25_corner_detector_t *detector,
                                 uint32_t now_ms,
                                 float distance_m,
                                 uint8_t line_detected,
                                 uint8_t line_bits)
{
    uint8_t marker_sample_valid;
    uint8_t complete_marker_pattern_present;
    uint8_t marker_ready = 0u;
    uint8_t observed_marker_mask;
    uint8_t active_count;
    float distance_since_reference_m;

    if (detector == NULL) {
        return 0u;
    }

    active_count = Popcount7(line_bits);
    distance_since_reference_m =
        DistanceSinceReference(detector, distance_m);
    detector->distance_since_reference_m = distance_since_reference_m;
    marker_sample_valid =
        ((line_detected != 0u) &&
         (PatternContiguous7(line_bits) != 0u) &&
         ((detector->config.max_active_sensors == 0u) ||
          (active_count <= detector->config.max_active_sensors)))
            ? 1u
            : 0u;
    observed_marker_mask =
        (marker_sample_valid != 0u)
            ? (uint8_t)(line_bits &
                        detector->config.required_active_mask)
            : 0u;
    complete_marker_pattern_present =
        ((line_detected != 0u) &&
         ((line_bits & detector->config.required_active_mask) ==
          detector->config.required_active_mask))
            ? 1u
            : 0u;

    if (detector->armed == 0u) {
        ResetCandidate(detector);
        detector->approach_active = 0u;
        detector->search_expired = 0u;
        if (complete_marker_pattern_present == 0u) {
            if (detector->release_active == 0u) {
                detector->release_active = 1u;
                detector->release_since_ms = now_ms;
            } else if (WrapMath_ElapsedU32(now_ms,
                                           detector->release_since_ms) >=
                       detector->config.release_ms) {
                detector->armed = 1u;
                detector->release_active = 0u;
            }
        } else {
            detector->release_active = 0u;
        }
        return 0u;
    }

    if (EventGuardsPassed(detector, now_ms, distance_m) == 0u) {
        ResetCandidate(detector);
        detector->approach_active = 0u;
        detector->search_expired = 0u;
        return 0u;
    }

    detector->approach_active =
        ((distance_since_reference_m >=
          detector->config.search_start_distance_m) &&
         (distance_since_reference_m <=
          detector->config.search_end_distance_m))
            ? 1u
            : 0u;
    detector->search_expired =
        (distance_since_reference_m >
         detector->config.search_end_distance_m)
            ? 1u
            : 0u;
    if (detector->search_expired != 0u) {
        ResetCandidate(detector);
        detector->approach_active = 0u;
        return 0u;
    }

    if (observed_marker_mask != 0u) {
        if (detector->candidate_active == 0u) {
            detector->candidate_active = 1u;
            detector->candidate_since_ms = now_ms;
            detector->marker_seen_mask = observed_marker_mask;
        } else if (WrapMath_ElapsedU32(
                       now_ms,
                       detector->candidate_since_ms) >
                   detector->config.accumulation_window_ms) {
            detector->candidate_since_ms = now_ms;
            detector->marker_seen_mask = observed_marker_mask;
        } else {
            detector->marker_seen_mask |= observed_marker_mask;
        }
    } else if ((detector->candidate_active != 0u) &&
               (WrapMath_ElapsedU32(
                    now_ms,
                    detector->candidate_since_ms) >
                detector->config.accumulation_window_ms)) {
        ResetCandidate(detector);
    }

    if ((detector->candidate_active != 0u) &&
        ((detector->marker_seen_mask &
          detector->config.required_active_mask) ==
         detector->config.required_active_mask)) {
        if (distance_since_reference_m >=
            detector->config.search_start_distance_m) {
            marker_ready = 1u;
        } else if ((observed_marker_mask ==
                    detector->config.required_active_mask) &&
                   (WrapMath_ElapsedU32(
                        now_ms,
                        detector->candidate_since_ms) >=
                    detector->config.confirm_ms)) {
            marker_ready = 1u;
        }
    }

    if (marker_ready != 0u) {
        return EmitEvent(detector, now_ms, distance_m);
    }
    return 0u;
}

uint8_t E25CornerDetector_IsApproaching(
    const e25_corner_detector_t *detector)
{
    return (detector != NULL) ? detector->approach_active : 0u;
}

uint8_t E25CornerDetector_SearchExpired(
    const e25_corner_detector_t *detector)
{
    return (detector != NULL) ? detector->search_expired : 0u;
}

float E25CornerDetector_LastEventSegmentDistance(
    const e25_corner_detector_t *detector)
{
    return (detector != NULL)
               ? detector->last_event_segment_distance_m
               : 0.0f;
}

float E25CornerDetector_LimitSpeedForTurn(
    const e25_corner_detector_t *detector,
    float requested_speed_mps,
    float turn_entry_speed_mps)
{
    float progress;
    float smooth_progress;
    float limited_speed_mps;
    float final_approach_speed_mps;

    if ((detector == NULL) || (detector->approach_active == 0u)) {
        return requested_speed_mps;
    }

    final_approach_speed_mps =
        detector->config.final_approach_speed_mps;
    if ((final_approach_speed_mps > 0.0f) &&
        (turn_entry_speed_mps > 0.0f) &&
        (turn_entry_speed_mps < final_approach_speed_mps)) {
        final_approach_speed_mps = turn_entry_speed_mps;
    }
    limited_speed_mps = requested_speed_mps;
    if (requested_speed_mps > detector->config.approach_speed_mps) {
        if (detector->config.approach_ramp_distance_m <= 0.0f) {
            limited_speed_mps = detector->config.approach_speed_mps;
        } else {
            progress =
                (detector->distance_since_reference_m -
                 detector->config.search_start_distance_m) /
                detector->config.approach_ramp_distance_m;
            progress = ClampFloat(progress, 0.0f, 1.0f);
            smooth_progress =
                progress * progress * (3.0f - 2.0f * progress);
            limited_speed_mps =
                requested_speed_mps +
                (detector->config.approach_speed_mps -
                 requested_speed_mps) * smooth_progress;
        }
    }

    if ((final_approach_speed_mps > 0.0f) &&
        (limited_speed_mps >
         final_approach_speed_mps) &&
        (detector->distance_since_reference_m >=
         detector->config.final_approach_start_distance_m)) {
        if (detector->config.final_approach_ramp_distance_m <= 0.0f) {
            limited_speed_mps =
                final_approach_speed_mps;
        } else {
            progress =
                (detector->distance_since_reference_m -
                 detector->config.final_approach_start_distance_m) /
                detector->config.final_approach_ramp_distance_m;
            progress = ClampFloat(progress, 0.0f, 1.0f);
            smooth_progress =
                progress * progress * (3.0f - 2.0f * progress);
            limited_speed_mps +=
                (final_approach_speed_mps -
                 limited_speed_mps) * smooth_progress;
        }
    }
    return limited_speed_mps;
}

float E25CornerDetector_LimitSpeed(
    const e25_corner_detector_t *detector,
    float requested_speed_mps)
{
    return E25CornerDetector_LimitSpeedForTurn(
        detector,
        requested_speed_mps,
        0.0f);
}
