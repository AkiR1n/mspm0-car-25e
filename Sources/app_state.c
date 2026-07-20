#include "app_state.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

static app_state_snapshot_t s_state;

static void Lock(void) { taskENTER_CRITICAL(); }

static void Unlock(void) { taskEXIT_CRITICAL(); }

void AppState_Init(void) {
    memset(&s_state, 0, sizeof(s_state));
    s_state.active_mode = APP_MODE_BOOT;
    s_state.request.requested_mode = APP_MODE_IDLE;
    s_state.request.manual_type = CHASSIS_COMMAND_TWIST;
    s_state.request.e25_target_laps = 1u;
}

void AppState_SetBootComplete(uint8_t complete) {
    Lock();
    s_state.boot_complete = (complete != 0u) ? 1u : 0u;
    Unlock();
}

void AppState_SetModeRequest(app_mode_t mode) {
    Lock();
    s_state.request.requested_mode = mode;
    ++s_state.request.sequence;
    Unlock();
}

void AppState_SetManualTwist(float v_mps, float w_radps) {
    Lock();
    s_state.request.manual_type = CHASSIS_COMMAND_TWIST;
    s_state.request.manual_v_mps = v_mps;
    s_state.request.manual_w_radps = w_radps;
    s_state.request.manual_updated_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    ++s_state.request.sequence;
    Unlock();
}

void AppState_SetManualWheels(float left_mps, float right_mps) {
    Lock();
    s_state.request.manual_type = CHASSIS_COMMAND_WHEELS;
    s_state.request.manual_left_mps = left_mps;
    s_state.request.manual_right_mps = right_mps;
    s_state.request.manual_updated_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    ++s_state.request.sequence;
    Unlock();
}

void AppState_SetLineSpeed(float speed_mps) {
    Lock();
    s_state.request.line_speed_mps = speed_mps;
    ++s_state.request.sequence;
    Unlock();
}

void AppState_SetTargetYaw(float yaw_deg) {
    Lock();
    s_state.request.target_yaw_deg = yaw_deg;
    ++s_state.request.sequence;
    Unlock();
}

void AppState_SetE25TargetLaps(uint8_t target_laps) {
    Lock();
    s_state.request.e25_target_laps = target_laps;
    ++s_state.request.sequence;
    Unlock();
}

void AppState_RequestE25Start(void) {
    Lock();
    if (s_state.estop_latched == 0u) {
        ++s_state.request.e25_start_sequence;
        ++s_state.request.sequence;
    }
    Unlock();
}

void AppState_RequestE25Reset(void) {
    Lock();
    ++s_state.request.e25_reset_sequence;
    ++s_state.request.sequence;
    Unlock();
}

uint32_t AppState_RequestTuning(const car_tuning_t *tuning) {
    uint32_t revision = 0u;

    if ((tuning == NULL) || (CarTuning_IsValid(tuning) == 0u)) {
        return 0u;
    }
    Lock();
    revision = s_state.request.tuning.revision + 1u;
    s_state.request.tuning = *tuning;
    s_state.request.tuning.revision = revision;
    ++s_state.request.sequence;
    Unlock();
    return revision;
}

void AppState_SetEstop(uint8_t latched) {
    Lock();
    s_state.estop_latched = (latched != 0u) ? 1u : 0u;
    if (s_state.estop_latched != 0u) {
        s_state.request.requested_mode = APP_MODE_ESTOP;
    } else {
        /* Clearing ESTOP must never resume a request queued while latched. */
        s_state.request.requested_mode = APP_MODE_IDLE;
    }
    ++s_state.request.sequence;
    Unlock();
}

void AppState_SetActiveMode(app_mode_t mode) {
    Lock();
    s_state.active_mode = mode;
    Unlock();
}

void AppState_GetRequest(app_request_t *request) {
    if (request == NULL) {
        return;
    }
    Lock();
    *request = s_state.request;
    Unlock();
}

uint8_t AppState_IsTuningAllowed(void) {
    uint8_t allowed;

    Lock();
    allowed = ((s_state.active_mode == APP_MODE_IDLE) &&
               (s_state.command.enabled == 0u) &&
               (s_state.sensors.left_speed_mps > -0.01f) &&
               (s_state.sensors.left_speed_mps < 0.01f) &&
               (s_state.sensors.right_speed_mps > -0.01f) &&
               (s_state.sensors.right_speed_mps < 0.01f))
                  ? 1u
                  : 0u;
    Unlock();
    return allowed;
}

void AppState_GetTuning(car_tuning_t *active, car_tuning_t *requested) {
    Lock();
    if (active != NULL) {
        *active = s_state.tuning;
    }
    if (requested != NULL) {
        *requested = s_state.request.tuning;
    }
    Unlock();
}

void AppState_PublishCommand(const chassis_command_t *command) {
    if (command == NULL) {
        return;
    }
    Lock();
    s_state.command = *command;
    Unlock();
}

void AppState_GetCommand(chassis_command_t *command) {
    if (command == NULL) {
        return;
    }
    Lock();
    *command = s_state.command;
    Unlock();
}

void AppState_PublishSensors(const car_sensor_snapshot_t *sensors) {
    if (sensors == NULL) {
        return;
    }
    Lock();
    s_state.sensors = *sensors;
    Unlock();
}

void AppState_PublishImu(const bmi088_yaw_output_t *imu) {
    if (imu == NULL) {
        return;
    }
    Lock();
    s_state.imu = *imu;
    Unlock();
}

void AppState_PublishControl(const chassis_debug_t *control, uint8_t stopped) {
    if (control == NULL) {
        return;
    }
    Lock();
    s_state.control = *control;
    if (stopped != 0u) {
        ++s_state.control_stop_count;
    }
    Unlock();
}

void AppState_PublishLateral(
    const lateral_controller_output_t *lateral) {
    if (lateral == NULL) {
        return;
    }
    Lock();
    s_state.lateral = *lateral;
    Unlock();
}

void AppState_PublishE25(const e25_mission_output_t *output) {
    if (output == NULL) {
        return;
    }
    Lock();
    s_state.e25 = *output;
    Unlock();
}

void AppState_PublishE25Navigation(const e25_corner_nav_output_t *output) {
    if (output == NULL) {
        return;
    }
    Lock();
    s_state.e25_navigation = *output;
    Unlock();
}

void AppState_PublishE25SpeedPlanner(
    const e25_speed_planner_output_t *output) {
    if (output == NULL) {
        return;
    }
    Lock();
    s_state.e25_speed_planner = *output;
    Unlock();
}

void AppState_PublishTuning(const car_tuning_t *tuning) {
    if (tuning == NULL) {
        return;
    }
    Lock();
    s_state.tuning = *tuning;
    Unlock();
}

void AppState_SetLastEvent(uint32_t event) {
    Lock();
    s_state.last_event = event;
    Unlock();
}

void AppState_GetSnapshot(app_state_snapshot_t *snapshot) {
    if (snapshot == NULL) {
        return;
    }
    Lock();
    s_state.uptime_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    *snapshot = s_state;
    Unlock();
}

const char *AppState_ModeName(app_mode_t mode) {
    switch (mode) {
    case APP_MODE_BOOT:
        return "BOOT";
    case APP_MODE_IDLE:
        return "IDLE";
    case APP_MODE_MANUAL:
        return "MANUAL";
    case APP_MODE_LINE_FOLLOW:
        return "LINE";
    case APP_MODE_YAW_HOLD:
        return "YAW";
    case APP_MODE_E25:
        return "E25";
    case APP_MODE_ESTOP:
        return "ESTOP";
    default:
        return "UNKNOWN";
    }
}
