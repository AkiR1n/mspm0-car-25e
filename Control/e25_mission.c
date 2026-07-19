#include "e25_mission.h"

#include <stddef.h>
#include <string.h>

#include "wrap_math.h"

static uint8_t ConfigValid(const e25_mission_config_t *config)
{
    return ((config != NULL) &&
            (config->cruise_speed_mps > 0.0f) &&
            (config->max_runtime_ms > 0u) &&
            (config->line_loss_fault_ms > 0u) &&
            (config->stop_timeout_ms >= config->stopped_confirm_ms) &&
            (config->vertices_per_lap > 0u) &&
            (config->max_laps > 0u) &&
            (config->max_laps <= 5u))
               ? 1u
               : 0u;
}

static void ClearEvents(e25_mission_output_t *output)
{
    output->corner_event = 0u;
    output->lap_event = 0u;
    output->stop_event = 0u;
    output->finish_event = 0u;
    output->fault_event = 0u;
}

static void EnterFault(e25_mission_t *mission,
                       e25_fault_t fault,
                       uint32_t now_ms)
{
    (void)now_ms;
    mission->output.state = E25_MISSION_FAULT;
    mission->output.fault = (fault == E25_FAULT_NONE)
                                ? E25_FAULT_ABORTED
                                : fault;
    mission->output.drive_enabled = 0u;
    mission->output.requested_speed_mps = 0.0f;
    mission->output.fault_event = 1u;
}

static void UpdatePhase(e25_mission_t *mission, float distance_m)
{
    float side_fraction = 0.0f;

    if ((mission->output.state == E25_MISSION_STOPPING) ||
        (mission->output.state == E25_MISSION_FINISHED)) {
        mission->output.phase = 1.0f;
        return;
    }
    if (mission->output.state == E25_MISSION_FAULT) {
        return;
    }
    if ((mission->output.state != E25_MISSION_RUNNING) ||
        (mission->config.vertices_per_lap == 0u)) {
        mission->output.phase = 0.0f;
        return;
    }
    if (mission->config.expected_side_length_m > 0.0f) {
        side_fraction =
            (distance_m - mission->last_corner_distance_m) /
            mission->config.expected_side_length_m;
        if (side_fraction < 0.0f) {
            side_fraction = 0.0f;
        } else if (side_fraction > 0.999f) {
            side_fraction = 0.999f;
        }
    }
    mission->output.phase =
        ((float)mission->output.vertex_in_lap + side_fraction) /
        (float)mission->config.vertices_per_lap;
}

void E25Mission_Init(e25_mission_t *mission,
                     const e25_mission_config_t *config)
{
    if (mission == NULL) {
        return;
    }

    memset(mission, 0, sizeof(*mission));
    if (config != NULL) {
        mission->config = *config;
    }
    mission->output.state = E25_MISSION_IDLE;
    if (ConfigValid(&mission->config) == 0u) {
        mission->output.state = E25_MISSION_FAULT;
        mission->output.fault = E25_FAULT_INVALID_CONFIG;
    }
}

void E25Mission_Reset(e25_mission_t *mission)
{
    e25_mission_config_t config;

    if (mission == NULL) {
        return;
    }
    config = mission->config;
    E25Mission_Init(mission, &config);
}

uint8_t E25Mission_Arm(e25_mission_t *mission,
                       uint8_t target_laps,
                       uint32_t now_ms,
                       float distance_m)
{
    if ((mission == NULL) ||
        (mission->output.state != E25_MISSION_IDLE) ||
        (ConfigValid(&mission->config) == 0u) ||
        (target_laps == 0u) ||
        (target_laps > mission->config.max_laps)) {
        return 0u;
    }

    memset(&mission->output, 0, sizeof(mission->output));
    mission->output.state = E25_MISSION_READY;
    mission->output.target_laps = target_laps;
    mission->armed_ms = now_ms;
    mission->started_distance_m = distance_m;
    mission->last_corner_distance_m = distance_m;
    mission->line_loss_active = 0u;
    mission->stopped_active = 0u;
    return 1u;
}

uint8_t E25Mission_Start(e25_mission_t *mission,
                         uint32_t now_ms,
                         float distance_m)
{
    if ((mission == NULL) ||
        (mission->output.state != E25_MISSION_READY)) {
        return 0u;
    }

    mission->output.state = E25_MISSION_RUNNING;
    mission->output.drive_enabled = 0u;
    mission->output.requested_speed_mps = mission->config.cruise_speed_mps;
    mission->started_ms = now_ms;
    mission->started_distance_m = distance_m;
    mission->last_corner_distance_m = distance_m;
    mission->line_loss_active = 0u;
    mission->stopped_active = 0u;
    return 1u;
}

void E25Mission_Abort(e25_mission_t *mission,
                      e25_fault_t fault,
                      uint32_t now_ms)
{
    if (mission == NULL) {
        return;
    }
    ClearEvents(&mission->output);
    EnterFault(mission, fault, now_ms);
}

void E25Mission_Step(e25_mission_t *mission,
                     const e25_mission_input_t *input)
{
    if ((mission == NULL) || (input == NULL)) {
        return;
    }

    ClearEvents(&mission->output);
    if ((mission->output.state == E25_MISSION_RUNNING) ||
        (mission->output.state == E25_MISSION_STOPPING) ||
        (mission->output.state == E25_MISSION_FINISHED)) {
        mission->output.elapsed_ms =
            WrapMath_ElapsedU32(input->now_ms, mission->started_ms);
    }

    if (mission->output.state == E25_MISSION_RUNNING) {
        mission->output.requested_speed_mps =
            mission->config.cruise_speed_mps;

        if ((mission->config.require_imu != 0u) &&
            (input->imu_healthy == 0u)) {
            EnterFault(mission, E25_FAULT_IMU, input->now_ms);
            return;
        }
        if ((mission->config.require_supervisor_link != 0u) &&
            (input->supervisor_link_healthy == 0u)) {
            EnterFault(mission, E25_FAULT_SUPERVISOR_LINK,
                       input->now_ms);
            return;
        }
        if (mission->output.elapsed_ms >= mission->config.max_runtime_ms) {
            EnterFault(mission, E25_FAULT_RUNTIME_TIMEOUT,
                       input->now_ms);
            return;
        }
        if (input->corner_navigation_healthy == 0u) {
            EnterFault(mission, E25_FAULT_CORNER_NAVIGATION,
                       input->now_ms);
            return;
        }

        if ((input->line_loss_allowed == 0u) &&
            (input->line_detected == 0u)) {
            mission->output.drive_enabled = 0u;
            if (mission->line_loss_active == 0u) {
                mission->line_loss_active = 1u;
                mission->line_lost_since_ms = input->now_ms;
            } else if (WrapMath_ElapsedU32(input->now_ms,
                                           mission->line_lost_since_ms) >=
                       mission->config.line_loss_fault_ms) {
                EnterFault(mission, E25_FAULT_LINE_LOST,
                           input->now_ms);
            }
            UpdatePhase(mission, input->distance_m);
            return;
        }

        mission->line_loss_active = 0u;
        mission->output.drive_enabled = 1u;
        if (input->corner_event != 0u) {
            ++mission->output.total_vertices;
            mission->output.vertex_in_lap =
                (uint8_t)(mission->output.total_vertices %
                          mission->config.vertices_per_lap);
            mission->output.completed_laps =
                (uint8_t)(mission->output.total_vertices /
                          mission->config.vertices_per_lap);
            mission->last_corner_distance_m = input->distance_m;
            mission->output.corner_event = 1u;
            if (mission->output.vertex_in_lap == 0u) {
                mission->output.lap_event = 1u;
            }
            if (mission->output.completed_laps >=
                mission->output.target_laps) {
                mission->output.state = E25_MISSION_STOPPING;
                mission->output.drive_enabled = 0u;
                mission->output.requested_speed_mps = 0.0f;
                mission->output.stop_event = 1u;
                mission->stop_started_ms = input->now_ms;
                mission->stopped_active = 0u;
            }
        }
        UpdatePhase(mission, input->distance_m);
        return;
    }

    if (mission->output.state == E25_MISSION_STOPPING) {
        mission->output.drive_enabled = 0u;
        mission->output.requested_speed_mps = 0.0f;
        if (input->vehicle_stopped != 0u) {
            if (mission->stopped_active == 0u) {
                mission->stopped_active = 1u;
                mission->stopped_since_ms = input->now_ms;
            } else if (WrapMath_ElapsedU32(input->now_ms,
                                           mission->stopped_since_ms) >=
                       mission->config.stopped_confirm_ms) {
                mission->output.state = E25_MISSION_FINISHED;
                mission->output.finish_event = 1u;
            }
        } else {
            mission->stopped_active = 0u;
        }
        if ((mission->output.state == E25_MISSION_STOPPING) &&
            (WrapMath_ElapsedU32(input->now_ms,
                                 mission->stop_started_ms) >=
             mission->config.stop_timeout_ms)) {
            EnterFault(mission, E25_FAULT_STOP_TIMEOUT,
                       input->now_ms);
            return;
        }
        UpdatePhase(mission, input->distance_m);
        return;
    }

    mission->output.drive_enabled = 0u;
    mission->output.requested_speed_mps = 0.0f;
    UpdatePhase(mission, input->distance_m);
}

void E25Mission_GetOutput(const e25_mission_t *mission,
                          e25_mission_output_t *output)
{
    if ((mission == NULL) || (output == NULL)) {
        return;
    }
    *output = mission->output;
}

const char *E25Mission_StateName(e25_mission_state_t state)
{
    switch (state) {
    case E25_MISSION_IDLE:
        return "IDLE";
    case E25_MISSION_READY:
        return "READY";
    case E25_MISSION_RUNNING:
        return "RUNNING";
    case E25_MISSION_STOPPING:
        return "STOPPING";
    case E25_MISSION_FINISHED:
        return "FINISHED";
    case E25_MISSION_FAULT:
        return "FAULT";
    default:
        return "UNKNOWN";
    }
}

const char *E25Mission_FaultName(e25_fault_t fault)
{
    switch (fault) {
    case E25_FAULT_NONE:
        return "NONE";
    case E25_FAULT_INVALID_CONFIG:
        return "INVALID_CONFIG";
    case E25_FAULT_LINE_LOST:
        return "LINE_LOST";
    case E25_FAULT_IMU:
        return "IMU";
    case E25_FAULT_SUPERVISOR_LINK:
        return "SUPERVISOR_LINK";
    case E25_FAULT_RUNTIME_TIMEOUT:
        return "RUNTIME_TIMEOUT";
    case E25_FAULT_STOP_TIMEOUT:
        return "STOP_TIMEOUT";
    case E25_FAULT_ESTOP:
        return "ESTOP";
    case E25_FAULT_ABORTED:
        return "ABORTED";
    case E25_FAULT_CORNER_NAVIGATION:
        return "CORNER_NAVIGATION";
    default:
        return "UNKNOWN";
    }
}
