#include "app_task.h"

#include <string.h>

#include "FreeRTOS.h"
#include "app_state.h"
#include "button_drv.h"
#include "car_config.h"
#include "chassis_system.h"
#include "feature_config.h"
#include "signal_driver.h"
#include "task.h"
#include "task_config.h"

static void HandleButton(const button_event_t *event, const app_state_snapshot_t *state) {
    if ((event == NULL) || (state == NULL)) {
        return;
    }
    SignalDriver_Emit(SIGNAL_EVENT_CLICK);
    AppState_SetLastEvent(((uint32_t)event->id << 8u) | (uint32_t)event->type);

    if (event->type == BUTTON_EVENT_LONG) {
        if (event->id == BUTTON_ID_4) {
            AppState_SetEstop(1u);
        }
        return;
    }

    switch (event->id) {
    case BUTTON_ID_1:
        AppState_SetManualTwist(0.0f, 0.0f);
        AppState_SetModeRequest(APP_MODE_IDLE);
        break;
    case BUTTON_ID_2:
        AppState_SetModeRequest(APP_MODE_LINE_FOLLOW);
        break;
    case BUTTON_ID_3:
        AppState_SetTargetYaw(state->imu.yaw_deg);
        AppState_SetModeRequest(APP_MODE_YAW_HOLD);
        break;
    case BUTTON_ID_4:
        if (state->estop_latched == 0u) {
            AppState_SetModeRequest(APP_MODE_IDLE);
        }
        break;
    default:
        break;
    }
}

static void OnModeChanged(app_mode_t previous, app_mode_t next) {
    LineController_Reset(ChassisSystem_GetLineController());
    YawController_Reset(ChassisSystem_GetYawController());
    if (next == APP_MODE_ESTOP) {
        SignalDriver_Emit(SIGNAL_EVENT_FAULT);
    } else if ((previous == APP_MODE_IDLE) && (next != APP_MODE_IDLE)) {
        SignalDriver_Emit(SIGNAL_EVENT_START);
    } else if ((next == APP_MODE_IDLE) && (previous != APP_MODE_BOOT)) {
        SignalDriver_Emit(SIGNAL_EVENT_STOP);
    }
}

void AppTask(void *argument) {
    TickType_t next = xTaskGetTickCount();
    app_mode_t active_mode = APP_MODE_BOOT;
    const float dt_s = (float)CAR_APP_PERIOD_MS / 1000.0f;

    (void)argument;
    AppState_SetBootComplete(1u);
#if !CAR_ENABLE_BMI088
    SignalDriver_Emit(SIGNAL_EVENT_READY);
#endif

    for (;;) {
        app_state_snapshot_t state;
        app_request_t request;
        chassis_command_t command;
        button_event_t event;
        app_mode_t requested_mode;

#if CAR_ENABLE_BUTTONS
        Buttons_Update(CAR_APP_PERIOD_MS);
#endif
        AppState_GetSnapshot(&state);
#if CAR_ENABLE_BUTTONS
        while (Buttons_GetEvent(&event) != 0) {
            HandleButton(&event, &state);
        }
#else
        (void)event;
#endif
        AppState_GetRequest(&request);
        requested_mode = (state.estop_latched != 0u) ? APP_MODE_ESTOP : request.requested_mode;
        if (requested_mode != active_mode) {
            OnModeChanged(active_mode, requested_mode);
            active_mode = requested_mode;
            AppState_SetActiveMode(active_mode);
        }

        memset(&command, 0, sizeof(command));
        command.source_mode = active_mode;
        command.updated_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        switch (active_mode) {
        case APP_MODE_MANUAL:
            command.enabled = 1u;
            command.updated_ms = request.manual_updated_ms;
            command.type = request.manual_type;
            command.v_mps = request.manual_v_mps;
            command.w_radps = request.manual_w_radps;
            command.left_mps = request.manual_left_mps;
            command.right_mps = request.manual_right_mps;
            break;
        case APP_MODE_LINE_FOLLOW:
#if CAR_ENABLE_LINE_SENSOR
            if (state.sensors.line_detected != 0u) {
                float line_error = (float)state.sensors.line_position / 30.0f;
                float steer = LineController_Update(ChassisSystem_GetLineController(), line_error,
                                                    state.sensors.line_bits,
                                                    state.sensors.line_detected, dt_s);

                command.enabled = 1u;
                command.type = CHASSIS_COMMAND_TWIST;
                command.v_mps = CAR_LINE_DEFAULT_SPEED_MPS;
                command.w_radps = CAR_LINE_STEER_SIGN * steer;
            }
#endif
            break;
        case APP_MODE_YAW_HOLD:
            if ((state.imu.ready != 0u) && (state.imu.fault_flags == 0u)) {
                command.enabled = 1u;
                command.type = CHASSIS_COMMAND_TWIST;
                command.v_mps = 0.0f;
                command.w_radps =
                    YawController_Update(ChassisSystem_GetYawController(), request.target_yaw_deg,
                                         state.imu.yaw_deg, state.imu.gyro_z_dps, dt_s);
            }
            break;
        case APP_MODE_BOOT:
        case APP_MODE_IDLE:
        case APP_MODE_ESTOP:
        default:
            break;
        }

        AppState_PublishCommand(&command);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_APP_PERIOD_MS));
    }
}
