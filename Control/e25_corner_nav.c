#include "e25_corner_nav.h"

#include <stddef.h>
#include <string.h>

#include "wrap_math.h"

static uint8_t ConfigValid(const e25_corner_nav_config_t *config)
{
    return ((config != NULL) &&
            (config->advance_distance_m > 0.0f) &&
            (config->advance_speed_mps > 0.0f) &&
            (config->advance_max_angular_speed_radps > 0.0f) &&
            (config->advance_timeout_ms > 0u) &&
            (config->turn_angle_deg > 0.0f) &&
            (config->turn_angle_deg <= 180.0f) &&
            (config->turn_brake_angle_deg > 0.0f) &&
            (config->turn_brake_angle_deg < config->turn_angle_deg) &&
            (config->turn_tolerance_deg > 0.0f) &&
            (config->turn_tolerance_deg < config->turn_angle_deg) &&
            (config->turn_min_angular_speed_radps > 0.0f) &&
            (config->turn_max_angular_speed_radps >=
             config->turn_min_angular_speed_radps) &&
            (config->turn_timeout_ms > 0u) &&
            (config->wrong_direction_fault_deg > 0.0f) &&
            (config->reacquire_line_mask != 0u) &&
            (config->reacquire_brake_ms > 0u) &&
            (config->reacquire_confirm_ms > 0u) &&
            (config->reacquire_max_gyro_dps > 0.0f) &&
            (config->reacquire_angular_speed_radps > 0.0f) &&
            (config->reacquire_min_angle_deg <
             config->turn_brake_angle_deg) &&
            (config->reacquire_max_angle_deg > config->turn_angle_deg) &&
            (config->reacquire_timeout_ms > 0u))
               ? 1u
               : 0u;
}

static float AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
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
    navigation->line_candidate_active = 0u;
    navigation->reacquire_command_radps = 0.0f;
    navigation->reacquire_direction = 0;
    navigation->reacquire_braked = 0u;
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
        output->command = E25_CORNER_NAV_COMMAND_HEADING;
        output->linear_speed_mps = navigation->config.advance_speed_mps;
        break;
    case E25_CORNER_NAV_SETTLE:
        output->command = E25_CORNER_NAV_COMMAND_STOP;
        break;
    case E25_CORNER_NAV_TURN_LEFT:
        output->command = E25_CORNER_NAV_COMMAND_HEADING;
        output->target_yaw_deg =
            navigation->trigger_yaw_deg + navigation->config.turn_angle_deg;
        break;
    case E25_CORNER_NAV_REACQUIRE:
        output->command = E25_CORNER_NAV_COMMAND_TWIST;
        output->angular_speed_radps =
            navigation->reacquire_command_radps;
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
        if (input->corner_trigger != 0u) {
            navigation->trigger_distance_m = input->distance_m;
            navigation->trigger_yaw_deg = input->yaw_deg;
            navigation->trigger_yaw_unwrapped_deg = input->yaw_unwrapped_deg;
            navigation->output.turn_progress_deg = 0.0f;
            navigation->output.corner_started_event = 1u;
            SetState(navigation, E25_CORNER_NAV_ADVANCE, input->now_ms);
        }
        break;

    case E25_CORNER_NAV_ADVANCE:
        if ((input->distance_m - navigation->trigger_distance_m) >=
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

    case E25_CORNER_NAV_TURN_LEFT:
        if (turn_progress_deg <=
            -navigation->config.wrong_direction_fault_deg) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_WRONG_DIRECTION,
                       input->now_ms);
        } else if (turn_progress_deg >=
                   navigation->config.turn_brake_angle_deg) {
            SetState(navigation, E25_CORNER_NAV_REACQUIRE, input->now_ms);
        } else if (WrapMath_ElapsedU32(input->now_ms,
                                       navigation->state_started_ms) >=
                   navigation->config.turn_timeout_ms) {
            EnterFault(navigation,
                       E25_CORNER_NAV_FAULT_TURN_TIMEOUT,
                       input->now_ms);
        }
        break;

    case E25_CORNER_NAV_REACQUIRE: {
        const uint32_t elapsed_ms =
            WrapMath_ElapsedU32(input->now_ms,
                                navigation->state_started_ms);
        const uint8_t centered =
            ((input->line_detected != 0u) &&
             ((input->line_bits & navigation->config.reacquire_line_mask) ==
              navigation->config.reacquire_line_mask))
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

        navigation->reacquire_command_radps = 0.0f;
        if ((turn_progress_deg < navigation->config.reacquire_min_angle_deg) ||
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
        if (navigation->reacquire_braked == 0u) {
            if ((elapsed_ms >= navigation->config.reacquire_brake_ms) &&
                (AbsFloat(input->gyro_z_dps) <=
                 navigation->config.reacquire_max_gyro_dps)) {
                navigation->reacquire_braked = 1u;
            }
            navigation->line_candidate_active = 0u;
            break;
        }

        if ((centered != 0u) && (angle_acceptable != 0u)) {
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
        if (input->line_detected != 0u) {
            if (input->line_position > 0) {
                navigation->reacquire_direction = 1;
            } else if (input->line_position < 0) {
                navigation->reacquire_direction = -1;
            } else if (navigation->reacquire_direction == 0) {
                navigation->reacquire_direction =
                    (turn_progress_deg < navigation->config.turn_angle_deg)
                        ? 1
                        : -1;
            }
        } else if (navigation->reacquire_direction == 0) {
            navigation->reacquire_direction =
                (turn_progress_deg < navigation->config.turn_angle_deg)
                    ? 1
                    : -1;
        }
        if ((turn_progress_deg >=
             (navigation->config.reacquire_max_angle_deg - 2.0f)) &&
            (navigation->reacquire_direction > 0)) {
            navigation->reacquire_direction = -1;
        } else if ((turn_progress_deg <=
                    (navigation->config.reacquire_min_angle_deg + 2.0f)) &&
                   (navigation->reacquire_direction < 0)) {
            navigation->reacquire_direction = 1;
        }
        navigation->reacquire_command_radps =
            (float)navigation->reacquire_direction *
            navigation->config.reacquire_angular_speed_radps;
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
    default:
        return "UNKNOWN";
    }
}
