#include "e25_corner_nav.h"

#include <stddef.h>
#include <string.h>

#include "wrap_math.h"

#define E25_CORNER_DEG_TO_RAD 0.01745329252f
#define E25_CORNER_RAD_TO_DEG 57.29577951f

static uint8_t ConfigValid(const e25_corner_nav_config_t *config)
{
    return ((config != NULL) &&
            (config->advance_distance_m > 0.0f) &&
            (config->advance_speed_mps > 0.0f) &&
            (config->advance_max_angular_speed_radps > 0.0f) &&
            (config->advance_timeout_ms > 0u) &&
            ((config->rolling_turn_enable == 0u) ||
             ((config->rolling_turn_speed_mps > 0.0f) &&
              (config->rolling_turn_radius_m > 0.0f) &&
              (config->rolling_wheel_base_m > 0.0f) &&
              (config->rolling_turn_radius_m >
               0.5f * config->rolling_wheel_base_m) &&
              (config->rolling_entry_ramp_ms > 0u) &&
              (config->rolling_turn_slew_rate_radps2 > 0.0f) &&
              (config->rolling_brake_response_s >= 0.0f) &&
              (config->rolling_brake_response_s <= 0.50f) &&
              (config->rolling_exit_speed_mps > 0.0f) &&
              (config->rolling_exit_speed_mps <=
               config->rolling_turn_speed_mps))) &&
            (config->turn_angle_deg > 0.0f) &&
            (config->turn_angle_deg <= 180.0f) &&
            (config->turn_brake_angle_deg > 0.0f) &&
            (config->turn_brake_angle_deg < config->turn_angle_deg) &&
            (config->turn_tolerance_deg > 0.0f) &&
            (config->turn_tolerance_deg < config->turn_angle_deg) &&
            (config->turn_min_angular_speed_radps > 0.0f) &&
            (config->turn_max_angular_speed_radps >=
             config->turn_min_angular_speed_radps) &&
            ((config->rolling_turn_enable == 0u) ||
             ((config->rolling_turn_speed_mps /
               config->rolling_turn_radius_m) <=
              config->turn_max_angular_speed_radps)) &&
            (config->turn_timeout_ms > 0u) &&
            (config->wrong_direction_fault_deg > 0.0f) &&
            (config->reacquire_preview_mask != 0u) &&
            (config->reacquire_preview_min_angle_deg > 0.0f) &&
            (config->reacquire_preview_min_angle_deg <
             config->turn_brake_angle_deg) &&
            (config->reacquire_line_mask != 0u) &&
            (config->reacquire_max_active_sensors > 0u) &&
            (config->reacquire_max_active_sensors <= 7u) &&
            (config->reacquire_position_tolerance >= 0.0f) &&
            (config->reacquire_position_tolerance <= 1.0f) &&
            (config->reacquire_confirm_ms > 0u) &&
            (config->reacquire_final_tolerance_deg > 0.0f) &&
            (config->reacquire_final_tolerance_deg <=
             config->turn_tolerance_deg) &&
            (config->reacquire_final_min_angular_speed_radps > 0.0f) &&
            (config->reacquire_final_min_angular_speed_radps <=
             config->reacquire_angular_speed_radps) &&
            (config->reacquire_gyro_confirm_ms > 0u) &&
            (config->reacquire_max_gyro_dps > 0.0f) &&
            (config->reacquire_angular_speed_radps > 0.0f) &&
            (config->reacquire_reverse_max_angular_speed_radps > 0.0f) &&
            (config->reacquire_reverse_max_angular_speed_radps <=
             config->reacquire_angular_speed_radps) &&
            (config->reacquire_angle_kp_radps_per_deg > 0.0f) &&
            (config->reacquire_gyro_kd_radps_per_dps > 0.0f) &&
            (config->reacquire_line_kp_radps >= 0.0f) &&
            (config->reacquire_slew_rate_radps2 > 0.0f) &&
            (config->reacquire_creep_speed_mps > 0.0f) &&
            (config->reacquire_creep_speed_mps <=
             config->advance_speed_mps) &&
            (config->reacquire_creep_min_angle_deg >=
             config->reacquire_preview_min_angle_deg) &&
            (config->reacquire_creep_min_angle_deg <
             config->turn_angle_deg) &&
            (config->reacquire_creep_max_gyro_dps >
             config->reacquire_max_gyro_dps) &&
            (config->reacquire_creep_stop_gyro_dps >
             config->reacquire_creep_max_gyro_dps) &&
            (config->reacquire_creep_max_abs_line_position > 0.0f) &&
            (config->reacquire_creep_max_abs_line_position <= 1.0f) &&
            (config->reacquire_min_angle_deg <
             config->reacquire_preview_min_angle_deg) &&
            (config->reacquire_max_angle_deg > config->turn_angle_deg) &&
            (config->reacquire_timeout_ms > 0u) &&
            (config->align_line_max_abs_position >
             config->reacquire_position_tolerance) &&
            (config->align_line_max_abs_position <= 1.0f) &&
            (config->align_line_speed_mps > 0.0f) &&
            ((config->rolling_turn_enable == 0u) ||
             (config->align_line_speed_mps <=
              config->rolling_turn_speed_mps)) &&
            (config->align_line_timeout_ms > 0u) &&
            (config->edge_recover_speed_mps > 0.0f) &&
            (config->edge_recover_speed_mps <=
             config->align_line_speed_mps) &&
            (config->edge_recover_timeout_ms > 0u))
               ? 1u
               : 0u;
}

static float AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static uint16_t ElapsedU16(uint32_t now_ms, uint32_t since_ms)
{
    const uint32_t elapsed_ms = WrapMath_ElapsedU32(now_ms, since_ms);

    return (elapsed_ms > UINT16_MAX)
               ? UINT16_MAX
               : (uint16_t)elapsed_ms;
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

static float SlewToward(float current,
                        float target,
                        float maximum_delta)
{
    const float delta = target - current;

    if (delta > maximum_delta) {
        return current + maximum_delta;
    }
    if (delta < -maximum_delta) {
        return current - maximum_delta;
    }
    return target;
}

static float SmoothStep01(float value)
{
    const float bounded = ClampFloat(value, 0.0f, 1.0f);

    return bounded * bounded * (3.0f - 2.0f * bounded);
}

static float RollingTurnRateRadps(const e25_corner_nav_t *navigation)
{
    if ((navigation == NULL) ||
        (navigation->config.rolling_turn_radius_m <= 0.0f)) {
        return 0.0f;
    }
    return navigation->config.rolling_turn_speed_mps /
           navigation->config.rolling_turn_radius_m;
}

static float RollingReacquireSpeedMps(
    const e25_corner_nav_t *navigation,
    float command_radps)
{
    if (navigation == NULL) {
        return 0.0f;
    }
    return ClampFloat(
        AbsFloat(command_radps) *
            navigation->config.rolling_turn_radius_m,
        navigation->config.rolling_exit_speed_mps,
        navigation->config.rolling_turn_speed_mps);
}

static float RollingPredictedStopProgressDeg(
    const e25_corner_nav_t *navigation,
    float turn_progress_deg,
    float gyro_z_dps)
{
    float yaw_rate_radps;
    float remaining_turn_rad;

    if ((navigation == NULL) ||
        (navigation->config.rolling_turn_enable == 0u) ||
        (navigation->config.reacquire_slew_rate_radps2 <= 0.0f)) {
        return turn_progress_deg;
    }
    yaw_rate_radps = ClampFloat(
        gyro_z_dps * E25_CORNER_DEG_TO_RAD,
        0.0f,
        navigation->config.turn_max_angular_speed_radps);
    remaining_turn_rad =
        yaw_rate_radps * navigation->config.rolling_brake_response_s +
        yaw_rate_radps * yaw_rate_radps /
            (2.0f * navigation->config.reacquire_slew_rate_radps2);
    return turn_progress_deg +
           remaining_turn_rad * E25_CORNER_RAD_TO_DEG;
}

static void UpdateRollingTurnCommand(e25_corner_nav_t *navigation,
                                     uint32_t now_ms,
                                     float target_radps)
{
    uint32_t elapsed_ms;
    float maximum_delta;

    if (navigation == NULL) {
        return;
    }
    elapsed_ms = WrapMath_ElapsedU32(now_ms,
                                     navigation->last_command_ms);
    if (elapsed_ms > 100u) {
        elapsed_ms = 100u;
    }
    maximum_delta =
        navigation->config.rolling_turn_slew_rate_radps2 *
        ((float)elapsed_ms / 1000.0f);
    navigation->turn_command_radps = SlewToward(
        navigation->turn_command_radps,
        target_radps,
        maximum_delta);
    navigation->last_command_ms = now_ms;
}

static void ClearEvents(e25_corner_nav_output_t *output)
{
    output->corner_started_event = 0u;
    output->corner_completed_event = 0u;
    output->fault_event = 0u;
}

static void SetState(e25_corner_nav_t *navigation,
                     e25_corner_nav_state_t state,
                     uint32_t now_ms)
{
    navigation->output.state = state;
    navigation->state_started_ms = now_ms;
    navigation->last_command_ms = now_ms;
    navigation->line_candidate_active = 0u;
    navigation->gyro_candidate_active = 0u;
    navigation->reacquire_linear_speed_mps = 0.0f;
    navigation->reacquire_command_radps = 0.0f;
    navigation->reacquire_creep_active = 0u;
    if ((state == E25_CORNER_NAV_ADVANCE) ||
        (state == E25_CORNER_NAV_REACQUIRE) ||
        (state == E25_CORNER_NAV_ALIGN_LINE) ||
        (state == E25_CORNER_NAV_EDGE_RECOVER) ||
        (state == E25_CORNER_NAV_FAULT)) {
        navigation->output.reacquire_line_evidence_ms = 0u;
        navigation->output.reacquire_gyro_evidence_ms = 0u;
        navigation->output.reacquire_gate_flags = 0u;
    }
}

static void EnterFault(e25_corner_nav_t *navigation,
                       e25_corner_nav_fault_t fault,
                       uint32_t now_ms)
{
    SetState(navigation, E25_CORNER_NAV_FAULT, now_ms);
    navigation->output.fault = fault;
    navigation->output.fault_event = 1u;
}

static void RefreshCommand(e25_corner_nav_t *navigation)
{
    e25_corner_nav_output_t *output = &navigation->output;

    output->line_required = 0u;
    output->linear_speed_mps = 0.0f;
    output->angular_speed_radps = 0.0f;
    output->target_yaw_deg = navigation->trigger_yaw_deg;

    switch (output->state) {
    case E25_CORNER_NAV_TRACK:
        output->command = E25_CORNER_NAV_COMMAND_LINE;
        output->line_required = 1u;
        break;
    case E25_CORNER_NAV_ADVANCE:
        if (navigation->config.rolling_turn_enable != 0u) {
            output->command = E25_CORNER_NAV_COMMAND_TWIST;
            output->linear_speed_mps =
                navigation->rolling_entry_linear_speed_mps;
            output->angular_speed_radps =
                navigation->turn_command_radps;
        } else {
            output->command = E25_CORNER_NAV_COMMAND_HEADING;
            output->linear_speed_mps = navigation->config.advance_speed_mps;
        }
        break;
    case E25_CORNER_NAV_SETTLE:
        output->command = E25_CORNER_NAV_COMMAND_STOP;
        break;
    case E25_CORNER_NAV_TURN_LEFT:
        output->command =
            (navigation->config.rolling_turn_enable != 0u)
                ? E25_CORNER_NAV_COMMAND_TWIST
                : E25_CORNER_NAV_COMMAND_HEADING;
        if (navigation->config.rolling_turn_enable != 0u) {
            output->linear_speed_mps =
                navigation->config.rolling_turn_speed_mps;
            output->angular_speed_radps =
                navigation->turn_command_radps;
        }
        output->target_yaw_deg =
            navigation->trigger_yaw_deg + navigation->config.turn_angle_deg;
        break;
    case E25_CORNER_NAV_REACQUIRE:
        output->command = E25_CORNER_NAV_COMMAND_TWIST;
        output->linear_speed_mps =
            navigation->reacquire_linear_speed_mps;
        output->target_yaw_deg =
            navigation->trigger_yaw_deg + navigation->config.turn_angle_deg;
        output->angular_speed_radps =
            navigation->reacquire_command_radps;
        break;
    case E25_CORNER_NAV_ALIGN_LINE:
        output->command = E25_CORNER_NAV_COMMAND_LINE;
        output->line_required = 1u;
        output->linear_speed_mps =
            navigation->config.align_line_speed_mps;
        output->target_yaw_deg =
            navigation->trigger_yaw_deg + navigation->config.turn_angle_deg;
        break;
    case E25_CORNER_NAV_EDGE_RECOVER:
        output->command = E25_CORNER_NAV_COMMAND_LINE;
        output->line_required = 1u;
        output->linear_speed_mps =
            navigation->config.edge_recover_speed_mps;
        output->target_yaw_deg =
            navigation->trigger_yaw_deg + navigation->config.turn_angle_deg;
        break;
    case E25_CORNER_NAV_FAULT:
    default:
        output->command = E25_CORNER_NAV_COMMAND_STOP;
        break;
    }
}

void E25CornerNav_Init(e25_corner_nav_t *navigation,
                       const e25_corner_nav_config_t *config)
{
    if (navigation == NULL) {
        return;
    }

    memset(navigation, 0, sizeof(*navigation));
    if (config != NULL) {
        navigation->config = *config;
    }
    navigation->output.state = E25_CORNER_NAV_TRACK;
    if (ConfigValid(&navigation->config) == 0u) {
        navigation->output.state = E25_CORNER_NAV_FAULT;
        navigation->output.fault = E25_CORNER_NAV_FAULT_INVALID_CONFIG;
    }
    RefreshCommand(navigation);
}

void E25CornerNav_Reset(e25_corner_nav_t *navigation)
{
    e25_corner_nav_config_t config;

    if (navigation == NULL) {
        return;
    }
    config = navigation->config;
    E25CornerNav_Init(navigation, &config);
}

void E25CornerNav_Step(e25_corner_nav_t *navigation,
                       const e25_corner_nav_input_t *input)
{
    float turn_progress_deg;

    if ((navigation == NULL) || (input == NULL)) {
        return;
    }

    ClearEvents(&navigation->output);
    turn_progress_deg =
        input->yaw_unwrapped_deg - navigation->trigger_yaw_unwrapped_deg;
    navigation->output.turn_progress_deg = turn_progress_deg;

    switch (navigation->output.state) {
    case E25_CORNER_NAV_TRACK:
        navigation->output.turn_progress_deg = 0.0f;
        if (input->corner_search_expired != 0u) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_MARKER_NOT_FOUND,
                       input->now_ms);
        } else if (input->corner_trigger != 0u) {
            const float rolling_rate_radps =
                RollingTurnRateRadps(navigation);

            navigation->trigger_distance_m = input->distance_m;
            navigation->trigger_yaw_deg = input->yaw_deg;
            navigation->trigger_yaw_unwrapped_deg =
                input->yaw_unwrapped_deg;
            navigation->output.turn_progress_deg = 0.0f;
            navigation->output.corner_started_event = 1u;
            SetState(navigation,
                     E25_CORNER_NAV_ADVANCE,
                     input->now_ms);
            navigation->rolling_entry_start_speed_mps =
                (input->linear_speed_mps >
                 navigation->config.rolling_turn_speed_mps)
                    ? input->linear_speed_mps
                    : navigation->config.rolling_turn_speed_mps;
            navigation->rolling_entry_linear_speed_mps =
                navigation->rolling_entry_start_speed_mps;
            navigation->turn_command_radps =
                (navigation->config.rolling_turn_enable != 0u)
                    ? ClampFloat(
                          input->gyro_z_dps * E25_CORNER_DEG_TO_RAD,
                          0.0f,
                          rolling_rate_radps)
                    : 0.0f;
        }
        break;

    case E25_CORNER_NAV_ADVANCE:
        if (navigation->config.rolling_turn_enable != 0u) {
            const uint32_t elapsed_ms =
                WrapMath_ElapsedU32(input->now_ms,
                                    navigation->state_started_ms);
            const float rolling_rate_radps =
                RollingTurnRateRadps(navigation);
            const float ramp = SmoothStep01(
                (float)elapsed_ms /
                (float)navigation->config.rolling_entry_ramp_ms);

            navigation->rolling_entry_linear_speed_mps =
                navigation->rolling_entry_start_speed_mps +
                (navigation->config.rolling_turn_speed_mps -
                 navigation->rolling_entry_start_speed_mps) * ramp;

            UpdateRollingTurnCommand(navigation,
                                     input->now_ms,
                                     rolling_rate_radps * ramp);
            if (turn_progress_deg <=
                -navigation->config.wrong_direction_fault_deg) {
                EnterFault(navigation,
                           E25_CORNER_NAV_FAULT_WRONG_DIRECTION,
                           input->now_ms);
            } else if (elapsed_ms >=
                       navigation->config.rolling_entry_ramp_ms) {
                const float command_radps =
                    navigation->turn_command_radps;

                SetState(navigation,
                         E25_CORNER_NAV_TURN_LEFT,
                         input->now_ms);
                navigation->turn_command_radps = command_radps;
            }
        } else if ((input->distance_m - navigation->trigger_distance_m) >=
                   navigation->config.advance_distance_m) {
            SetState(navigation, E25_CORNER_NAV_SETTLE, input->now_ms);
        } else if (WrapMath_ElapsedU32(input->now_ms,
                                       navigation->state_started_ms) >=
                   navigation->config.advance_timeout_ms) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_ADVANCE_TIMEOUT,
                       input->now_ms);
        }
        break;

    case E25_CORNER_NAV_SETTLE:
        if (WrapMath_ElapsedU32(input->now_ms,
                                navigation->state_started_ms) >=
            navigation->config.settle_ms) {
            SetState(navigation, E25_CORNER_NAV_TURN_LEFT, input->now_ms);
        }
        break;

    case E25_CORNER_NAV_TURN_LEFT: {
        const float predicted_stop_progress_deg =
            RollingPredictedStopProgressDeg(navigation,
                                            turn_progress_deg,
                                            input->gyro_z_dps);
        const uint8_t preview_detected =
            ((input->line_detected != 0u) &&
             ((input->line_bits &
               navigation->config.reacquire_preview_mask) != 0u) &&
             (turn_progress_deg >=
              navigation->config.reacquire_preview_min_angle_deg))
                ? 1u
                : 0u;

        if (navigation->config.rolling_turn_enable != 0u) {
            UpdateRollingTurnCommand(navigation,
                                     input->now_ms,
                                     RollingTurnRateRadps(navigation));
        }

        if (turn_progress_deg <=
            -navigation->config.wrong_direction_fault_deg) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_WRONG_DIRECTION,
                       input->now_ms);
        } else if ((preview_detected != 0u) ||
                   ((navigation->config.rolling_turn_enable != 0u) &&
                    (predicted_stop_progress_deg >=
                     (navigation->config.turn_angle_deg -
                      navigation->config.turn_tolerance_deg))) ||
                   (turn_progress_deg >=
                    navigation->config.turn_brake_angle_deg)) {
            const float handoff_command_radps =
                (navigation->config.rolling_turn_enable != 0u)
                    ? navigation->turn_command_radps
                    : navigation->config.turn_min_angular_speed_radps;

            SetState(navigation, E25_CORNER_NAV_REACQUIRE, input->now_ms);
            navigation->reacquire_command_radps =
                handoff_command_radps;
            if (navigation->config.rolling_turn_enable != 0u) {
                navigation->reacquire_linear_speed_mps =
                    RollingReacquireSpeedMps(
                        navigation,
                        navigation->reacquire_command_radps);
            }
        } else if (WrapMath_ElapsedU32(input->now_ms,
                                       navigation->state_started_ms) >=
                   navigation->config.turn_timeout_ms) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_TURN_TIMEOUT,
                       input->now_ms);
        }
        break;
    }

    case E25_CORNER_NAV_REACQUIRE: {
        const uint32_t elapsed_ms =
            WrapMath_ElapsedU32(input->now_ms,
                                navigation->state_started_ms);
        uint32_t command_elapsed_ms =
            WrapMath_ElapsedU32(input->now_ms,
                                navigation->last_command_ms);
        const uint8_t pattern_valid =
            ((input->line_pattern_contiguous != 0u) &&
             (input->line_active_count <=
              navigation->config.reacquire_max_active_sensors))
                ? 1u
                : 0u;
        const uint8_t centered =
            ((input->line_detected != 0u) &&
             ((input->line_bits &
               navigation->config.reacquire_line_mask) != 0u) &&
             (pattern_valid != 0u) &&
             (AbsFloat(input->line_position_normalized) <=
              navigation->config.reacquire_position_tolerance))
                ? 1u
                : 0u;
        const uint8_t angle_acceptable =
            ((turn_progress_deg >=
              (navigation->config.turn_angle_deg -
               navigation->config.turn_tolerance_deg)) &&
             (turn_progress_deg <=
              (navigation->config.turn_angle_deg +
               navigation->config.turn_tolerance_deg)))
                ? 1u
                : 0u;
        const uint8_t final_angle_acceptable =
            ((turn_progress_deg >=
              (navigation->config.turn_angle_deg -
               navigation->config.reacquire_final_tolerance_deg)) &&
             (turn_progress_deg <=
              (navigation->config.turn_angle_deg +
               navigation->config.reacquire_final_tolerance_deg)))
                ? 1u
                : 0u;
        const float angle_error_deg =
            navigation->config.turn_angle_deg - turn_progress_deg;
        const float final_min_angle_deg =
            navigation->config.turn_angle_deg -
            navigation->config.reacquire_final_tolerance_deg;
        const float normalized_line_position =
            (pattern_valid != 0u)
                ? ClampFloat(input->line_position_normalized,
                             -1.0f,
                             1.0f)
                : 0.0f;
        float target_command_radps;
        float maximum_delta;
        uint8_t final_approach_boost = 0u;

        if (((navigation->config.rolling_turn_enable == 0u) &&
             (turn_progress_deg <
              navigation->config.reacquire_min_angle_deg)) ||
            (turn_progress_deg > navigation->config.reacquire_max_angle_deg)) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_REACQUIRE_ANGLE,
                       input->now_ms);
            break;
        }
        if (elapsed_ms >=
            navigation->config.reacquire_timeout_ms) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_REACQUIRE_TIMEOUT,
                       input->now_ms);
            break;
        }

        if (navigation->config.rolling_turn_enable != 0u) {
            target_command_radps =
                navigation->config.reacquire_angle_kp_radps_per_deg *
                    angle_error_deg -
                navigation->config.reacquire_gyro_kd_radps_per_dps *
                    input->gyro_z_dps +
                navigation->config.reacquire_line_kp_radps *
                    normalized_line_position;
            /* Build spatial confidence as soon as the outgoing line is
             * centered inside the wider protected angle window.  Residual
             * yaw rate does not discard already-valid line evidence. */
            if ((centered != 0u) && (angle_acceptable != 0u)) {
                if (navigation->line_candidate_active == 0u) {
                    navigation->line_candidate_active = 1u;
                    navigation->line_candidate_since_ms = input->now_ms;
                }
            } else {
                navigation->line_candidate_active = 0u;
            }

            /* Do not crawl through the final degree after line evidence has
             * become valid.  The floor is deliberately limited to the
             * centered 88..89-degree approach; it is removed immediately on
             * entering the final window so gyro settling remains authoritative. */
            if ((centered != 0u) &&
                (angle_acceptable != 0u) &&
                (turn_progress_deg < final_min_angle_deg) &&
                (target_command_radps <
                 navigation->config
                     .reacquire_final_min_angular_speed_radps)) {
                target_command_radps =
                    navigation->config
                        .reacquire_final_min_angular_speed_radps;
                final_approach_boost = 1u;
            }

            /* Settle yaw independently of lateral placement.  Once this gate
             * is ready, centered patterns may complete immediately while
             * near/outer patterns are delegated to line-based recovery. */
            if (final_angle_acceptable != 0u) {
                target_command_radps = 0.0f;
                if (AbsFloat(input->gyro_z_dps) <=
                    navigation->config.reacquire_max_gyro_dps) {
                    if (navigation->gyro_candidate_active == 0u) {
                        navigation->gyro_candidate_active = 1u;
                        navigation->gyro_candidate_since_ms = input->now_ms;
                    }
                } else {
                    navigation->gyro_candidate_active = 0u;
                }
            } else {
                navigation->gyro_candidate_active = 0u;
            }

            navigation->output.reacquire_line_evidence_ms =
                (navigation->line_candidate_active != 0u)
                    ? ElapsedU16(input->now_ms,
                                 navigation->line_candidate_since_ms)
                    : 0u;
            navigation->output.reacquire_gyro_evidence_ms =
                (navigation->gyro_candidate_active != 0u)
                    ? ElapsedU16(input->now_ms,
                                 navigation->gyro_candidate_since_ms)
                    : 0u;
            navigation->output.reacquire_gate_flags =
                (uint8_t)(((centered != 0u)
                               ? E25_CORNER_NAV_GATE_CENTERED
                               : 0u) |
                          ((angle_acceptable != 0u)
                               ? E25_CORNER_NAV_GATE_PREQUAL_ANGLE
                               : 0u) |
                          ((navigation->output
                                    .reacquire_line_evidence_ms >=
                            navigation->config.reacquire_confirm_ms)
                               ? E25_CORNER_NAV_GATE_LINE_READY
                               : 0u) |
                          ((final_angle_acceptable != 0u)
                               ? E25_CORNER_NAV_GATE_FINAL_ANGLE
                               : 0u) |
                          (((centered != 0u) &&
                            (final_angle_acceptable != 0u) &&
                            (AbsFloat(input->gyro_z_dps) <=
                             navigation->config.reacquire_max_gyro_dps))
                               ? E25_CORNER_NAV_GATE_GYRO_STABLE
                               : 0u) |
                          ((navigation->output
                                    .reacquire_gyro_evidence_ms >=
                            navigation->config.reacquire_gyro_confirm_ms)
                               ? E25_CORNER_NAV_GATE_GYRO_READY
                               : 0u) |
                          ((final_approach_boost != 0u)
                               ? E25_CORNER_NAV_GATE_FINAL_APPROACH_BOOST
                               : 0u) |
                          (((input->line_detected != 0u) &&
                            (pattern_valid != 0u) &&
                            (centered == 0u))
                               ? E25_CORNER_NAV_GATE_LINE_ALIGNMENT_ACTIVE
                               : 0u));

            if ((navigation->output.reacquire_gate_flags &
                 (E25_CORNER_NAV_GATE_LINE_READY |
                  E25_CORNER_NAV_GATE_GYRO_READY)) ==
                (E25_CORNER_NAV_GATE_LINE_READY |
                 E25_CORNER_NAV_GATE_GYRO_READY)) {
                SetState(navigation,
                         E25_CORNER_NAV_TRACK,
                         input->now_ms);
                navigation->output.corner_completed_event = 1u;
                break;
            }
            if (((navigation->output.reacquire_gate_flags &
                  E25_CORNER_NAV_GATE_GYRO_READY) != 0u) &&
                (input->line_detected != 0u) &&
                (pattern_valid != 0u)) {
                SetState(
                    navigation,
                    (AbsFloat(normalized_line_position) <=
                     navigation->config.align_line_max_abs_position)
                        ? E25_CORNER_NAV_ALIGN_LINE
                        : E25_CORNER_NAV_EDGE_RECOVER,
                    input->now_ms);
                break;
            }
            target_command_radps = ClampFloat(
                target_command_radps,
                -navigation->config.reacquire_reverse_max_angular_speed_radps,
                navigation->config.reacquire_angular_speed_radps);
            if (command_elapsed_ms > 100u) {
                command_elapsed_ms = 100u;
            }
            maximum_delta =
                navigation->config.reacquire_slew_rate_radps2 *
                ((float)command_elapsed_ms / 1000.0f);
            navigation->reacquire_command_radps = SlewToward(
                navigation->reacquire_command_radps,
                target_command_radps,
                maximum_delta);
            navigation->reacquire_linear_speed_mps =
                RollingReacquireSpeedMps(
                    navigation,
                    navigation->reacquire_command_radps);
            navigation->last_command_ms = input->now_ms;
            break;
        }

        /* Keep forward-creep rate gating hysteretic around wheel transients. */
        if ((input->line_detected == 0u) ||
            (pattern_valid == 0u) ||
            (turn_progress_deg <
             navigation->config.reacquire_creep_min_angle_deg) ||
            (AbsFloat(normalized_line_position) >
             navigation->config.reacquire_creep_max_abs_line_position) ||
            (AbsFloat(input->gyro_z_dps) >=
             navigation->config.reacquire_creep_stop_gyro_dps)) {
            navigation->reacquire_creep_active = 0u;
        } else if (AbsFloat(input->gyro_z_dps) <=
                   navigation->config.reacquire_creep_max_gyro_dps) {
            navigation->reacquire_creep_active = 1u;
        }
        navigation->reacquire_linear_speed_mps =
            (navigation->reacquire_creep_active != 0u)
                ? navigation->config.reacquire_creep_speed_mps
                : 0.0f;

        /* Capture the valid pose first; only then wait for gyro stability. */
        if ((centered != 0u) && (angle_acceptable != 0u)) {
            navigation->reacquire_linear_speed_mps = 0.0f;
            navigation->reacquire_command_radps = 0.0f;
            navigation->last_command_ms = input->now_ms;
            if (AbsFloat(input->gyro_z_dps) >
                navigation->config.reacquire_max_gyro_dps) {
                navigation->line_candidate_active = 0u;
                break;
            }
            if (navigation->line_candidate_active == 0u) {
                navigation->line_candidate_active = 1u;
                navigation->line_candidate_since_ms = input->now_ms;
                break;
            }
            if (WrapMath_ElapsedU32(input->now_ms,
                                    navigation->line_candidate_since_ms) >=
                navigation->config.reacquire_confirm_ms) {
                SetState(navigation, E25_CORNER_NAV_TRACK, input->now_ms);
                navigation->output.corner_completed_event = 1u;
            }
            break;
        }
        navigation->line_candidate_active = 0u;

        target_command_radps =
            navigation->config.reacquire_angle_kp_radps_per_deg *
                angle_error_deg -
            navigation->config.reacquire_gyro_kd_radps_per_dps *
                input->gyro_z_dps +
            navigation->config.reacquire_line_kp_radps *
                normalized_line_position;
        target_command_radps = ClampFloat(
            target_command_radps,
            -navigation->config.reacquire_reverse_max_angular_speed_radps,
            navigation->config.reacquire_angular_speed_radps);
        if (command_elapsed_ms > 100u) {
            command_elapsed_ms = 100u;
        }
        maximum_delta =
            navigation->config.reacquire_slew_rate_radps2 *
            ((float)command_elapsed_ms / 1000.0f);
        navigation->reacquire_command_radps = SlewToward(
            navigation->reacquire_command_radps,
            target_command_radps,
            maximum_delta);
        navigation->last_command_ms = input->now_ms;
        break;
    }

    case E25_CORNER_NAV_ALIGN_LINE: {
        const uint32_t elapsed_ms =
            WrapMath_ElapsedU32(input->now_ms,
                                navigation->state_started_ms);
        const uint8_t pattern_valid =
            ((input->line_detected != 0u) &&
             (input->line_pattern_contiguous != 0u) &&
             (input->line_active_count <=
              navigation->config.reacquire_max_active_sensors))
                ? 1u
                : 0u;
        const float normalized_line_position =
            (pattern_valid != 0u)
                ? ClampFloat(input->line_position_normalized,
                             -1.0f,
                             1.0f)
                : 0.0f;
        const uint8_t centered =
            ((pattern_valid != 0u) &&
             ((input->line_bits &
               navigation->config.reacquire_line_mask) != 0u) &&
             (AbsFloat(normalized_line_position) <=
              navigation->config.reacquire_position_tolerance))
                ? 1u
                : 0u;
        const uint8_t angle_acceptable =
            ((turn_progress_deg >=
              (navigation->config.turn_angle_deg -
               navigation->config.turn_tolerance_deg)) &&
             (turn_progress_deg <=
              (navigation->config.turn_angle_deg +
               navigation->config.turn_tolerance_deg)))
                ? 1u
                : 0u;
        const uint8_t gyro_stable =
            (AbsFloat(input->gyro_z_dps) <=
             navigation->config.reacquire_max_gyro_dps)
                ? 1u
                : 0u;

        if (elapsed_ms >= navigation->config.align_line_timeout_ms) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_REACQUIRE_TIMEOUT,
                       input->now_ms);
            break;
        }
        if ((turn_progress_deg <
             navigation->config.reacquire_min_angle_deg) ||
            (turn_progress_deg >
             navigation->config.reacquire_max_angle_deg)) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_REACQUIRE_ANGLE,
                       input->now_ms);
            break;
        }
        if ((pattern_valid != 0u) &&
            (AbsFloat(normalized_line_position) >
             navigation->config.align_line_max_abs_position)) {
            SetState(navigation,
                     E25_CORNER_NAV_EDGE_RECOVER,
                     input->now_ms);
            break;
        }

        navigation->output.reacquire_gate_flags =
            (uint8_t)(E25_CORNER_NAV_GATE_LINE_ALIGNMENT_ACTIVE |
                      ((centered != 0u)
                           ? E25_CORNER_NAV_GATE_CENTERED
                           : 0u) |
                      ((angle_acceptable != 0u)
                           ? (E25_CORNER_NAV_GATE_PREQUAL_ANGLE |
                              E25_CORNER_NAV_GATE_FINAL_ANGLE)
                           : 0u) |
                      ((gyro_stable != 0u)
                           ? E25_CORNER_NAV_GATE_GYRO_STABLE
                           : 0u));
        if ((centered != 0u) &&
            (angle_acceptable != 0u) &&
            (gyro_stable != 0u)) {
            if (navigation->line_candidate_active == 0u) {
                navigation->line_candidate_active = 1u;
                navigation->line_candidate_since_ms = input->now_ms;
            }
        } else {
            navigation->line_candidate_active = 0u;
        }
        navigation->output.reacquire_line_evidence_ms =
            (navigation->line_candidate_active != 0u)
                ? ElapsedU16(input->now_ms,
                             navigation->line_candidate_since_ms)
                : 0u;
        if (navigation->output.reacquire_line_evidence_ms >=
            navigation->config.reacquire_confirm_ms) {
            navigation->output.reacquire_gate_flags |=
                (E25_CORNER_NAV_GATE_LINE_READY |
                 E25_CORNER_NAV_GATE_GYRO_READY);
            SetState(navigation, E25_CORNER_NAV_TRACK, input->now_ms);
            navigation->output.corner_completed_event = 1u;
        }
        break;
    }

    case E25_CORNER_NAV_EDGE_RECOVER: {
        const uint32_t elapsed_ms =
            WrapMath_ElapsedU32(input->now_ms,
                                navigation->state_started_ms);
        const uint8_t pattern_valid =
            ((input->line_detected != 0u) &&
             (input->line_pattern_contiguous != 0u) &&
             (input->line_active_count <=
              navigation->config.reacquire_max_active_sensors))
                ? 1u
                : 0u;
        const float normalized_line_position =
            (pattern_valid != 0u)
                ? ClampFloat(input->line_position_normalized,
                             -1.0f,
                             1.0f)
                : 0.0f;

        navigation->output.reacquire_gate_flags =
            E25_CORNER_NAV_GATE_LINE_ALIGNMENT_ACTIVE;
        if (elapsed_ms >= navigation->config.edge_recover_timeout_ms) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_REACQUIRE_TIMEOUT,
                       input->now_ms);
            break;
        }
        if ((turn_progress_deg <
             navigation->config.reacquire_min_angle_deg) ||
            (turn_progress_deg >
             navigation->config.reacquire_max_angle_deg)) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_REACQUIRE_ANGLE,
                       input->now_ms);
            break;
        }
        if ((pattern_valid != 0u) &&
            (AbsFloat(normalized_line_position) <=
             navigation->config.align_line_max_abs_position)) {
            SetState(navigation,
                     E25_CORNER_NAV_ALIGN_LINE,
                     input->now_ms);
        }
        break;
    }

    case E25_CORNER_NAV_FAULT:
    default:
        break;
    }

    RefreshCommand(navigation);
}

const char *E25CornerNav_StateName(e25_corner_nav_state_t state)
{
    switch (state) {
    case E25_CORNER_NAV_TRACK:
        return "TRACK";
    case E25_CORNER_NAV_ADVANCE:
        return "ADVANCE";
    case E25_CORNER_NAV_SETTLE:
        return "SETTLE";
    case E25_CORNER_NAV_TURN_LEFT:
        return "TURN_LEFT";
    case E25_CORNER_NAV_REACQUIRE:
        return "REACQUIRE";
    case E25_CORNER_NAV_FAULT:
        return "FAULT";
    case E25_CORNER_NAV_ALIGN_LINE:
        return "ALIGN_LINE";
    case E25_CORNER_NAV_EDGE_RECOVER:
        return "EDGE_RECOVER";
    default:
        return "UNKNOWN";
    }
}

const char *E25CornerNav_FaultName(e25_corner_nav_fault_t fault)
{
    switch (fault) {
    case E25_CORNER_NAV_FAULT_NONE:
        return "NONE";
    case E25_CORNER_NAV_FAULT_INVALID_CONFIG:
        return "INVALID_CONFIG";
    case E25_CORNER_NAV_FAULT_ADVANCE_TIMEOUT:
        return "ADVANCE_TIMEOUT";
    case E25_CORNER_NAV_FAULT_TURN_TIMEOUT:
        return "TURN_TIMEOUT";
    case E25_CORNER_NAV_FAULT_WRONG_DIRECTION:
        return "WRONG_DIRECTION";
    case E25_CORNER_NAV_FAULT_REACQUIRE_TIMEOUT:
        return "REACQUIRE_TIMEOUT";
    case E25_CORNER_NAV_FAULT_REACQUIRE_ANGLE:
        return "REACQUIRE_ANGLE";
    case E25_CORNER_NAV_FAULT_MARKER_NOT_FOUND:
        return "MARKER_NOT_FOUND";
    default:
        return "UNKNOWN";
    }
}
