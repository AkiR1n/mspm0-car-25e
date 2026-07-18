#include "control_task.h"

#include "FreeRTOS.h"
#include "app_state.h"
#include "car_config.h"
#include "chassis_system.h"
#include "task.h"
#include "task_config.h"
#include "wrap_math.h"

static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

void ControlTask(void *argument)
{
    TickType_t next = xTaskGetTickCount();
    const float dt_s = (float)CAR_CONTROL_PERIOD_MS / 1000.0f;

    (void)argument;
    for (;;) {
        app_state_snapshot_t state;
        chassis_debug_t debug;
        uint32_t now_ms =
            (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        uint8_t stopped = 0u;

        AppState_GetSnapshot(&state);
        if ((state.estop_latched != 0u) ||
            (state.command.enabled == 0u) ||
            (WrapMath_ElapsedU32(now_ms, state.command.updated_ms) >
             CAR_COMMAND_TIMEOUT_MS)) {
            ChassisSystem_Stop(&debug);
            stopped = 1u;
        } else {
            if (state.command.type == CHASSIS_COMMAND_WHEELS) {
                ChassisSystem_SetWheelSpeeds(
                    Clamp(state.command.left_mps,
                          -CAR_MAX_LINEAR_SPEED_MPS,
                          CAR_MAX_LINEAR_SPEED_MPS),
                    Clamp(state.command.right_mps,
                          -CAR_MAX_LINEAR_SPEED_MPS,
                          CAR_MAX_LINEAR_SPEED_MPS));
            } else {
                ChassisSystem_SetTwist(
                    Clamp(state.command.v_mps,
                          -CAR_MAX_LINEAR_SPEED_MPS,
                          CAR_MAX_LINEAR_SPEED_MPS),
                    Clamp(state.command.w_radps,
                          -CAR_MAX_ANGULAR_SPEED_RADPS,
                          CAR_MAX_ANGULAR_SPEED_RADPS));
            }
            ChassisSystem_ControlStep(dt_s, &debug);
        }
        AppState_PublishControl(&debug, stopped);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_CONTROL_PERIOD_MS));
    }
}
