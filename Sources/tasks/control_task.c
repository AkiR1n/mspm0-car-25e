#include "control_task.h"

#include "FreeRTOS.h"
#include "app_state.h"
#include "car_config.h"
#include "chassis_system.h"
#include "task.h"
#include "task_config.h"
#include "wrap_math.h"

#include <stdint.h>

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

static uint8_t ApplyLateralTuning(lateral_controller_t *controller,
                                  const car_tuning_t *tuning)
{
    lateral_controller_config_t config;

    if ((controller == NULL) ||
        (CarTuning_IsValid(tuning) == 0u)) {
        return 0u;
    }
    config = CAR_LATERAL_CONTROLLER_CONFIG;
    config.sensor_pitch_m = tuning->line_sensor_pitch_mm / 1000.0f;
    config.lookahead_m = tuning->line_lookahead_m;
    config.maximum_heading_offset_deg =
        tuning->line_max_heading_deg;
    config.lateral_gain = tuning->line_kp;
    config.heading_kp = tuning->line_heading_kp;
    config.yaw_rate_kp = tuning->line_gyro_damping;
    config.maximum_angular_speed_radps =
        tuning->line_max_w_radps;
    return LateralController_SetConfig(controller, &config);
}

void ControlTask(void *argument)
{
    TickType_t next = xTaskGetTickCount();
    const float dt_s = (float)CAR_CONTROL_PERIOD_MS / 1000.0f;
    lateral_controller_t *lateral_controller =
        ChassisSystem_GetLateralController();
    uint32_t last_tuning_revision = UINT32_MAX;
    uint8_t previous_line_command = 0u;

    (void)argument;
    for (;;) {
        app_state_snapshot_t state;
        chassis_debug_t debug;
        uint32_t now_ms =
            (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        uint8_t stopped = 0u;
        uint8_t line_command;
        lateral_controller_output_t lateral_output = {0};

        AppState_GetSnapshot(&state);
        if (state.tuning.revision != last_tuning_revision) {
            if (ApplyLateralTuning(lateral_controller,
                                   &state.tuning) != 0u) {
                last_tuning_revision = state.tuning.revision;
            }
        }
        line_command =
            (state.command.type == CHASSIS_COMMAND_LINE) ? 1u : 0u;
        if ((line_command != 0u) &&
            (previous_line_command == 0u)) {
            LateralController_Reset(lateral_controller);
        } else if ((line_command == 0u) &&
                   (previous_line_command != 0u)) {
            LateralController_Reset(lateral_controller);
        }
        if ((state.estop_latched != 0u) ||
            (state.command.enabled == 0u) ||
            (WrapMath_ElapsedU32(now_ms, state.command.updated_ms) >
             CAR_COMMAND_TIMEOUT_MS)) {
            if (line_command != 0u) {
                LateralController_Reset(lateral_controller);
            }
            ChassisSystem_Stop(&debug);
            stopped = 1u;
        } else {
            if (state.command.type == CHASSIS_COMMAND_LINE) {
                const lateral_controller_input_t input = {
                    .forward_speed_mps = state.command.v_mps,
                    .line_position_normalized =
                        state.sensors.line_position_normalized,
                    .line_detected = state.sensors.line_detected,
                    .line_active_count =
                        state.sensors.line_active_count,
                    .line_pattern_contiguous =
                        state.sensors.line_pattern_contiguous,
                    .yaw_deg = state.imu.yaw_deg,
                    .gyro_z_dps = state.imu.gyro_z_dps,
                    .imu_healthy =
                        ((state.imu.ready != 0u) &&
                         (state.imu.fault_flags == 0u))
                            ? 1u
                            : 0u,
                    .segment_yaw_deg =
                        state.command.line_segment_yaw_deg,
                    .segment_yaw_valid =
                        state.command.line_segment_yaw_valid,
                    .dt_s = dt_s,
                };

                lateral_output =
                    LateralController_Update(lateral_controller,
                                             &input);
                if (lateral_output.valid != 0u) {
                    ChassisSystem_SetTwist(
                        Clamp(state.command.v_mps,
                              -CAR_MAX_LINEAR_SPEED_MPS,
                              CAR_MAX_LINEAR_SPEED_MPS),
                        lateral_output.command_w_radps);
                } else {
                    ChassisSystem_Stop(&debug);
                    stopped = 1u;
                }
            } else if (state.command.type == CHASSIS_COMMAND_WHEELS) {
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
            if (stopped == 0u) {
                ChassisSystem_ControlStep(dt_s, &debug);
            }
        }
        if (line_command == 0u) {
            lateral_output = lateral_controller->output;
        }
        previous_line_command = line_command;
        AppState_PublishControl(&debug, stopped);
        AppState_PublishLateral(&lateral_output);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_CONTROL_PERIOD_MS));
    }
}
