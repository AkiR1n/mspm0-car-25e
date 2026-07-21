#include "e25_speed_planner.h"

#include <math.h>
#include <stddef.h>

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

static float SlewToward(float current, float target, float maximum_delta)
{
    return current + ClampFloat(target - current,
                                -maximum_delta,
                                maximum_delta);
}

static float JerkLimitedBrakingDistanceM(
    const e25_speed_planner_t *planner,
    float speed_mps,
    float entry_speed_mps)
{
    const float deceleration_mps2 = planner->config.max_decel_mps2;
    const float jerk_mps3 = planner->config.max_jerk_mps3;
    const float acceleration_mps2 =
        planner->output.acceleration_mps2;
    float ramp_time_s;
    float target_time_s;
    float discriminant;
    float ramp_distance_m;
    float ramp_exit_speed_mps;

    speed_mps = (speed_mps > 0.0f) ? speed_mps : 0.0f;
    entry_speed_mps = (entry_speed_mps > 0.0f)
                          ? entry_speed_mps
                          : 0.0f;

    /* A small positive acceleration does not require braking while its
     * jerk-limited velocity peak still remains below the entry target. */
    if (speed_mps <= entry_speed_mps) {
        if ((acceleration_mps2 <= 0.0f) ||
            ((speed_mps +
              acceleration_mps2 * acceleration_mps2 /
                  (2.0f * jerk_mps3)) <= entry_speed_mps)) {
            return 0.0f;
        }
    }

    /* First account for the distance needed to reverse the current
     * acceleration into the configured comfort deceleration. */
    ramp_time_s =
        (acceleration_mps2 + deceleration_mps2) / jerk_mps3;
    if (ramp_time_s < 0.0f) {
        ramp_time_s = 0.0f;
    }

    discriminant =
        acceleration_mps2 * acceleration_mps2 +
        2.0f * jerk_mps3 * (speed_mps - entry_speed_mps);
    if (discriminant >= 0.0f) {
        target_time_s =
            (acceleration_mps2 + sqrtf(discriminant)) / jerk_mps3;
        if ((target_time_s >= 0.0f) &&
            (target_time_s < ramp_time_s)) {
            ramp_time_s = target_time_s;
        }
    }

    ramp_distance_m =
        speed_mps * ramp_time_s +
        0.5f * acceleration_mps2 * ramp_time_s * ramp_time_s -
        jerk_mps3 * ramp_time_s * ramp_time_s * ramp_time_s / 6.0f;
    ramp_exit_speed_mps =
        speed_mps + acceleration_mps2 * ramp_time_s -
        0.5f * jerk_mps3 * ramp_time_s * ramp_time_s;

    if (ramp_exit_speed_mps > entry_speed_mps) {
        ramp_distance_m +=
            (ramp_exit_speed_mps * ramp_exit_speed_mps -
             entry_speed_mps * entry_speed_mps) /
            (2.0f * deceleration_mps2);
    }
    return (ramp_distance_m > 0.0f) ? ramp_distance_m : 0.0f;
}

static uint8_t ConfigValid(const e25_speed_planner_config_t *config)
{
    return ((config != NULL) &&
            (config->nominal_marker_distance_m > 0.0f) &&
            (config->marker_distance_min_m > 0.0f) &&
            (config->marker_distance_max_m >=
             config->nominal_marker_distance_m) &&
            (config->nominal_marker_distance_m >=
             config->marker_distance_min_m) &&
            (config->marker_distance_alpha >= 0.0f) &&
            (config->marker_distance_alpha <= 1.0f) &&
            (config->braking_margin_m >= 0.0f) &&
            (config->braking_margin_m <
             config->marker_distance_min_m) &&
            (config->entry_speed_mps > 0.0f) &&
            (config->max_accel_mps2 > 0.0f) &&
            (config->max_decel_mps2 > 0.0f) &&
            (config->max_jerk_mps3 > 0.0f) &&
            (config->speed_response_s > 0.0f) &&
            (config->measured_speed_blend >= 0.0f) &&
            (config->measured_speed_blend <= 1.0f))
               ? 1u
               : 0u;
}

void E25SpeedPlanner_Init(e25_speed_planner_t *planner,
                          const e25_speed_planner_config_t *config)
{
    if (planner == NULL) {
        return;
    }
    *planner = (e25_speed_planner_t){0};
    if (ConfigValid(config) == 0u) {
        return;
    }
    planner->config = *config;
    for (uint8_t index = 0u;
         index < E25_SPEED_PLANNER_SEGMENT_COUNT;
         ++index) {
        planner->marker_distance_m[index] =
            config->nominal_marker_distance_m;
    }
    planner->output.expected_marker_distance_m =
        config->nominal_marker_distance_m;
}

void E25SpeedPlanner_Reset(e25_speed_planner_t *planner,
                           float speed_mps)
{
    if (planner == NULL) {
        return;
    }
    planner->output = (e25_speed_planner_output_t){0};
    planner->output.speed_mps = (speed_mps > 0.0f) ? speed_mps : 0.0f;
    planner->output.speed_limit_mps = planner->output.speed_mps;
    planner->output.expected_marker_distance_m =
        planner->config.nominal_marker_distance_m;
}

void E25SpeedPlanner_Sync(e25_speed_planner_t *planner,
                          float speed_mps)
{
    if (planner == NULL) {
        return;
    }
    planner->output.speed_mps = (speed_mps > 0.0f) ? speed_mps : 0.0f;
    planner->output.speed_limit_mps = planner->output.speed_mps;
    planner->output.acceleration_mps2 = 0.0f;
    planner->output.jerk_mps3 = 0.0f;
    planner->output.braking_active = 0u;
}

void E25SpeedPlanner_NoteMarker(e25_speed_planner_t *planner,
                                uint8_t segment_index,
                                float segment_distance_m)
{
    float bounded_distance;
    float previous;

    if ((planner == NULL) ||
        (segment_index >= E25_SPEED_PLANNER_SEGMENT_COUNT) ||
        (segment_distance_m <= 0.0f)) {
        return;
    }
    bounded_distance = ClampFloat(
        segment_distance_m,
        planner->config.marker_distance_min_m,
        planner->config.marker_distance_max_m);
    previous = planner->marker_distance_m[segment_index];
    planner->marker_distance_m[segment_index] =
        previous + planner->config.marker_distance_alpha *
                       (bounded_distance - previous);
}

float E25SpeedPlanner_Update(e25_speed_planner_t *planner,
                             uint8_t segment_index,
                             float segment_distance_m,
                             float requested_speed_mps,
                             float measured_speed_mps,
                             float dt_s)
{
    float expected_distance;
    float speed_match_distance;
    float remaining_distance;
    float entry_speed;
    float speed_limit;
    float reference_speed;
    float braking_reference_speed;
    float jerk_braking_distance_m;
    float desired_acceleration;
    float previous_acceleration;
    float maximum_acceleration_delta;
    float next_speed;

    if ((planner == NULL) ||
        (ConfigValid(&planner->config) == 0u)) {
        return 0.0f;
    }
    if ((dt_s <= 0.0f) || (dt_s > 0.10f)) {
        E25SpeedPlanner_Sync(planner, measured_speed_mps);
        return planner->output.speed_mps;
    }
    if (segment_index >= E25_SPEED_PLANNER_SEGMENT_COUNT) {
        segment_index = 0u;
    }
    requested_speed_mps = (requested_speed_mps > 0.0f)
                              ? requested_speed_mps
                              : 0.0f;
    measured_speed_mps = fabsf(measured_speed_mps);
    segment_distance_m = (segment_distance_m > 0.0f)
                             ? segment_distance_m
                             : 0.0f;
    expected_distance = planner->marker_distance_m[segment_index];
    speed_match_distance =
        expected_distance - planner->config.braking_margin_m;
    remaining_distance = speed_match_distance - segment_distance_m;
    if (remaining_distance < 0.0f) {
        remaining_distance = 0.0f;
    }
    entry_speed = (requested_speed_mps < planner->config.entry_speed_mps)
                      ? requested_speed_mps
                      : planner->config.entry_speed_mps;
    speed_limit = sqrtf(
        entry_speed * entry_speed +
        2.0f * planner->config.max_decel_mps2 * remaining_distance);
    speed_limit = ClampFloat(speed_limit,
                             entry_speed,
                             requested_speed_mps);

    reference_speed =
        planner->output.speed_mps +
        planner->config.measured_speed_blend *
            (measured_speed_mps - planner->output.speed_mps);
    braking_reference_speed =
        (measured_speed_mps > reference_speed)
            ? measured_speed_mps
            : reference_speed;
    jerk_braking_distance_m =
        JerkLimitedBrakingDistanceM(planner,
                                    braking_reference_speed,
                                    entry_speed);

    /* The square-root limit assumes full deceleration is available
     * immediately.  Begin the smooth acceleration reversal as soon as the
     * jerk-limited braking path consumes the available distance. */
    if (jerk_braking_distance_m >= remaining_distance) {
        speed_limit = entry_speed;
    }
    desired_acceleration =
        (speed_limit - reference_speed) /
        planner->config.speed_response_s;
    desired_acceleration = ClampFloat(
        desired_acceleration,
        -planner->config.max_decel_mps2,
        planner->config.max_accel_mps2);
    previous_acceleration = planner->output.acceleration_mps2;
    maximum_acceleration_delta = planner->config.max_jerk_mps3 * dt_s;
    planner->output.acceleration_mps2 = SlewToward(
        previous_acceleration,
        desired_acceleration,
        maximum_acceleration_delta);
    next_speed = planner->output.speed_mps +
                 planner->output.acceleration_mps2 * dt_s;

    if (((planner->output.speed_mps <= speed_limit) &&
         (next_speed > speed_limit)) ||
        ((planner->output.speed_mps >= speed_limit) &&
         (next_speed < speed_limit))) {
        next_speed = speed_limit;
    }
    next_speed = ClampFloat(next_speed, 0.0f, requested_speed_mps);
    planner->output.speed_mps = next_speed;
    planner->output.speed_limit_mps = speed_limit;
    planner->output.jerk_mps3 =
        (planner->output.acceleration_mps2 - previous_acceleration) /
        dt_s;
    planner->output.segment_distance_m = segment_distance_m;
    planner->output.remaining_distance_m = remaining_distance;
    planner->output.expected_marker_distance_m = expected_distance;
    planner->output.braking_active =
        (speed_limit < (requested_speed_mps - 1e-4f)) ? 1u : 0u;
    return planner->output.speed_mps;
}
