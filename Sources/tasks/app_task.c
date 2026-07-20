#include "app_task.h"

#include <math.h>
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
        } else if ((event->id == BUTTON_ID_2) &&
                   (state->estop_latched == 0u)) {
            AppState_RequestE25Reset();
            AppState_SetModeRequest(APP_MODE_E25);
        }
        return;
    }

    if (state->active_mode == APP_MODE_E25) {
        switch (event->id) {
        case BUTTON_ID_1:
            if (state->e25.state == E25_MISSION_READY) {
                const uint8_t laps =
                    (state->request.e25_target_laps > 1u)
                        ? (uint8_t)(state->request.e25_target_laps - 1u)
                        : 5u;
                AppState_SetE25TargetLaps(laps);
                AppState_RequestE25Reset();
            }
            break;
        case BUTTON_ID_2:
            if (state->e25.state == E25_MISSION_READY) {
                const uint8_t laps =
                    (state->request.e25_target_laps < 5u)
                        ? (uint8_t)(state->request.e25_target_laps + 1u)
                        : 1u;
                AppState_SetE25TargetLaps(laps);
                AppState_RequestE25Reset();
            }
            break;
        case BUTTON_ID_3:
            if (state->e25.state == E25_MISSION_READY) {
                AppState_RequestE25Start();
            }
            break;
        case BUTTON_ID_4:
            AppState_SetModeRequest(APP_MODE_IDLE);
            break;
        default:
            break;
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
    YawController_Reset(ChassisSystem_GetYawController());
    if (next == APP_MODE_ESTOP) {
        SignalDriver_Emit(SIGNAL_EVENT_FAULT);
    } else if ((previous == APP_MODE_IDLE) &&
               (next != APP_MODE_IDLE) &&
               (next != APP_MODE_E25)) {
        SignalDriver_Emit(SIGNAL_EVENT_START);
    } else if ((next == APP_MODE_IDLE) && (previous != APP_MODE_BOOT)) {
        SignalDriver_Emit(SIGNAL_EVENT_STOP);
    }
}

static float EncoderDistanceM(int64_t count, const encoder_cfg_t *config)
{
    if ((config == NULL) || (config->pulses_per_revolution == 0u)) {
        return 0.0f;
    }
    return (float)count * (2.0f * 3.14159265f * config->wheel_radius_m) /
           (float)config->pulses_per_revolution;
}

static float AverageDistanceM(const car_sensor_snapshot_t *sensors)
{
    if (sensors == NULL) {
        return 0.0f;
    }
    return 0.5f *
           (EncoderDistanceM(sensors->left_count, &CAR_LEFT_ENCODER_CONFIG) +
            EncoderDistanceM(sensors->right_count, &CAR_RIGHT_ENCODER_CONFIG));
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

static float WrapAngleDeg(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static void ApplyTuning(const car_tuning_t *tuning,
                        e25_mission_t *e25_mission,
                        e25_corner_nav_t *e25_navigation,
                        e25_speed_planner_t *e25_speed_planner)
{
    e25_speed_planner_config_t speed_planner_config;

    if ((CarTuning_IsValid(tuning) == 0u) ||
        (e25_mission == NULL) || (e25_navigation == NULL) ||
        (e25_speed_planner == NULL)) {
        return;
    }
    ChassisSystem_SetRightForwardScale(tuning->right_forward_scale);
    e25_mission->config.cruise_speed_mps = tuning->e25_cruise_speed_mps;
    e25_navigation->config.rolling_turn_speed_mps =
        tuning->e25_turn_speed_mps;
    e25_navigation->config.rolling_turn_radius_m =
        tuning->e25_turn_radius_m;
    e25_navigation->config.rolling_exit_speed_mps =
        tuning->e25_exit_speed_mps;
    e25_speed_planner->config.entry_speed_mps =
        tuning->e25_entry_speed_mps;
    e25_speed_planner->config.max_decel_mps2 =
        tuning->e25_comfort_decel_mps2;
    e25_speed_planner->config.max_jerk_mps3 =
        tuning->e25_max_jerk_mps3;
    e25_speed_planner->config.nominal_marker_distance_m =
        tuning->e25_marker_distance_m;
    e25_speed_planner->config.braking_margin_m =
        tuning->e25_braking_margin_m;
    E25Mission_Reset(e25_mission);
    E25CornerNav_Reset(e25_navigation);
    speed_planner_config = e25_speed_planner->config;
    E25SpeedPlanner_Init(e25_speed_planner,
                         &speed_planner_config);
}

static void InitE25CornerDetector(e25_corner_detector_t *detector,
                                  uint32_t now_ms,
                                  float distance_m)
{
    e25_corner_detector_config_t config = CAR_E25_CORNER_CONFIG;

    E25CornerDetector_Init(detector, &config, now_ms, distance_m);
}

void AppTask(void *argument) {
    TickType_t next = xTaskGetTickCount();
    app_mode_t active_mode = APP_MODE_BOOT;
    const float dt_s = (float)CAR_APP_PERIOD_MS / 1000.0f;
    e25_mission_t e25_mission;
    e25_corner_detector_t e25_corner;
    e25_corner_nav_t e25_navigation;
    e25_speed_planner_t e25_speed_planner;
    e25_corner_nav_state_t last_e25_navigation_state;
    uint32_t last_e25_start_sequence = 0u;
    uint32_t last_e25_reset_sequence = 0u;
    uint32_t last_tuning_revision;
    car_tuning_t active_tuning;
    float e25_route_yaw_origin_deg = 0.0f;
    uint8_t e25_route_yaw_valid = 0u;

    (void)argument;
    E25Mission_Init(&e25_mission, &CAR_E25_MISSION_CONFIG);
    E25CornerNav_Init(&e25_navigation, &CAR_E25_CORNER_NAV_CONFIG);
    E25SpeedPlanner_Init(&e25_speed_planner,
                         &CAR_E25_SPEED_PLANNER_CONFIG);
    E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
    CarConfig_GetDefaultTuning(&active_tuning);
    active_tuning.revision = AppState_RequestTuning(&active_tuning);
    last_tuning_revision = active_tuning.revision;
    AppState_PublishTuning(&active_tuning);
    last_e25_navigation_state = e25_navigation.output.state;
    AppState_PublishE25Navigation(&e25_navigation.output);
    AppState_SetLineSpeed(CAR_LINE_DEFAULT_SPEED_MPS);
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
        uint8_t entered_e25 = 0u;
        uint8_t line_tracking_valid = 0u;
        const uint32_t now_ms =
            (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

#if CAR_ENABLE_BUTTONS
        Buttons_Update(CAR_APP_PERIOD_MS);
#endif
        AppState_GetSnapshot(&state);
#if CAR_ENABLE_LINE_SENSOR
        line_tracking_valid =
            ((state.sensors.line_detected != 0u) &&
             (state.sensors.line_pattern_contiguous != 0u) &&
             (state.sensors.line_active_count > 0u) &&
             (state.sensors.line_active_count <= 4u))
                ? 1u
                : 0u;
#endif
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
            if ((active_mode == APP_MODE_E25) &&
                (requested_mode != APP_MODE_E25) &&
                ((e25_mission.output.state == E25_MISSION_READY) ||
                 (e25_mission.output.state == E25_MISSION_RUNNING) ||
                 (e25_mission.output.state == E25_MISSION_STOPPING))) {
                E25Mission_Abort(&e25_mission,
                                 (requested_mode == APP_MODE_ESTOP)
                                     ? E25_FAULT_ESTOP
                                     : E25_FAULT_ABORTED,
                                 now_ms);
                AppState_PublishE25(&e25_mission.output);
            }
            if ((active_mode == APP_MODE_E25) &&
                (requested_mode != APP_MODE_E25)) {
                E25CornerNav_Reset(&e25_navigation);
                E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
                last_e25_navigation_state = e25_navigation.output.state;
                AppState_PublishE25Navigation(&e25_navigation.output);
            }
            OnModeChanged(active_mode, requested_mode);
            active_mode = requested_mode;
            AppState_SetActiveMode(active_mode);
            if (active_mode == APP_MODE_E25) {
                const float distance_m = AverageDistanceM(&state.sensors);

                E25Mission_Reset(&e25_mission);
                (void)E25Mission_Arm(&e25_mission,
                                     request.e25_target_laps,
                                     now_ms,
                                     distance_m);
                InitE25CornerDetector(&e25_corner,
                                      now_ms,
                                      distance_m);
                E25CornerNav_Reset(&e25_navigation);
                E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
                last_e25_navigation_state = e25_navigation.output.state;
                AppState_PublishE25Navigation(&e25_navigation.output);
                entered_e25 = 1u;
                e25_route_yaw_valid = 0u;
            }
        }

        if ((request.tuning.revision != last_tuning_revision) &&
            (active_mode == APP_MODE_IDLE) &&
            (state.command.enabled == 0u) &&
            (fabsf(state.sensors.left_speed_mps) < 0.01f) &&
            (fabsf(state.sensors.right_speed_mps) < 0.01f) &&
            (CarTuning_IsValid(&request.tuning) != 0u)) {
            ApplyTuning(&request.tuning,
                        &e25_mission,
                        &e25_navigation,
                        &e25_speed_planner);
            active_tuning = request.tuning;
            last_tuning_revision = active_tuning.revision;
            AppState_PublishTuning(&active_tuning);
            AppState_PublishE25(&e25_mission.output);
        }

        if (request.e25_reset_sequence != last_e25_reset_sequence) {
            last_e25_reset_sequence = request.e25_reset_sequence;
            if (active_mode == APP_MODE_E25) {
                const float distance_m = AverageDistanceM(&state.sensors);

                E25Mission_Reset(&e25_mission);
                (void)E25Mission_Arm(&e25_mission,
                                     request.e25_target_laps,
                                     now_ms,
                                     distance_m);
                InitE25CornerDetector(&e25_corner,
                                      now_ms,
                                      distance_m);
                E25CornerNav_Reset(&e25_navigation);
                E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
                last_e25_navigation_state = e25_navigation.output.state;
                AppState_PublishE25Navigation(&e25_navigation.output);
                e25_route_yaw_valid = 0u;
            }
        }
        if (request.e25_start_sequence != last_e25_start_sequence) {
            last_e25_start_sequence = request.e25_start_sequence;
            if (active_mode == APP_MODE_E25) {
                const float distance_m = AverageDistanceM(&state.sensors);

                if (entered_e25 == 0u) {
                    InitE25CornerDetector(
                        &e25_corner,
                        now_ms,
                        distance_m);
                }
                if (E25Mission_Start(&e25_mission,
                                     now_ms,
                                     distance_m) != 0u) {
                    e25_route_yaw_origin_deg = state.imu.yaw_deg;
                    e25_route_yaw_valid = 1u;
                    E25CornerNav_Reset(&e25_navigation);
                    E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
                    last_e25_navigation_state =
                        e25_navigation.output.state;
                    AppState_PublishE25Navigation(&e25_navigation.output);
                    SignalDriver_Emit(SIGNAL_EVENT_START);
                }
            }
        }

        memset(&command, 0, sizeof(command));
        command.source_mode = active_mode;
        command.updated_ms = now_ms;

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
            command.enabled =
                ((line_tracking_valid != 0u) &&
                 (state.imu.ready != 0u) &&
                 (state.imu.fault_flags == 0u))
                    ? 1u
                    : 0u;
            command.type = CHASSIS_COMMAND_LINE;
            command.v_mps = request.line_speed_mps;
            command.line_segment_yaw_valid = 0u;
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
        case APP_MODE_E25: {
            const float distance_m = AverageDistanceM(&state.sensors);
            uint8_t corner_trigger = 0u;
            e25_mission_input_t input = {
                .now_ms = now_ms,
                .distance_m = distance_m,
                .line_detected = line_tracking_valid,
                .line_loss_allowed =
                    (e25_navigation.output.line_required == 0u) ? 1u : 0u,
                .imu_healthy = ((state.imu.ready != 0u) &&
                                (state.imu.fault_flags == 0u))
                                   ? 1u
                                   : 0u,
                .supervisor_link_healthy = 1u,
                .corner_navigation_healthy =
                    (e25_navigation.output.state != E25_CORNER_NAV_FAULT)
                        ? 1u
                        : 0u,
                .vehicle_stopped =
                    ((fabsf(state.sensors.left_speed_mps) < 0.01f) &&
                     (fabsf(state.sensors.right_speed_mps) < 0.01f))
                        ? 1u
                        : 0u,
                .corner_event = 0u,
            };

#if CAR_ENABLE_LINE_SENSOR
            if ((e25_mission.output.state == E25_MISSION_RUNNING) &&
                (e25_navigation.output.state == E25_CORNER_NAV_TRACK)) {
                corner_trigger =
                    E25CornerDetector_Update(&e25_corner,
                                             now_ms,
                                             distance_m,
                                             state.sensors.line_detected,
                                             state.sensors.line_bits);
                if (corner_trigger != 0u) {
                    E25SpeedPlanner_NoteMarker(
                        &e25_speed_planner,
                        (uint8_t)(e25_mission.output.total_vertices %
                                  E25_SPEED_PLANNER_SEGMENT_COUNT),
                        E25CornerDetector_LastEventSegmentDistance(
                            &e25_corner));
                }
            }
#endif
            if (e25_mission.output.state == E25_MISSION_RUNNING) {
                const e25_corner_nav_input_t navigation_input = {
                    .now_ms = now_ms,
                    .distance_m = distance_m,
                    .yaw_deg = state.imu.yaw_deg,
                    .yaw_unwrapped_deg = state.imu.yaw_unwrapped_deg,
                    .gyro_z_dps = state.imu.gyro_z_dps,
                    .linear_speed_mps =
                        e25_speed_planner.output.speed_mps,
                    .line_detected = state.sensors.line_detected,
                    .line_bits = state.sensors.line_bits,
                    .line_position_normalized =
                        state.sensors.line_position_normalized,
                    .line_active_count =
                        state.sensors.line_active_count,
                    .line_pattern_contiguous =
                        state.sensors.line_pattern_contiguous,
                    .corner_trigger = corner_trigger,
                    .corner_search_expired =
                        E25CornerDetector_SearchExpired(&e25_corner),
                };

                E25CornerNav_Step(&e25_navigation, &navigation_input);
                if (e25_navigation.output.state !=
                    last_e25_navigation_state) {
                    YawController_Reset(ChassisSystem_GetYawController());
                    last_e25_navigation_state =
                        e25_navigation.output.state;
                }
                input.line_loss_allowed =
                    (e25_navigation.output.line_required == 0u) ? 1u : 0u;
                input.corner_navigation_healthy =
                    (e25_navigation.output.state != E25_CORNER_NAV_FAULT)
                        ? 1u
                        : 0u;
                input.corner_event =
                    e25_navigation.output.corner_completed_event;
            }
            AppState_PublishE25Navigation(&e25_navigation.output);
            E25Mission_Step(&e25_mission, &input);
            AppState_PublishE25(&e25_mission.output);
            if (e25_mission.output.fault_event != 0u) {
                SignalDriver_Emit(SIGNAL_EVENT_FAULT);
            } else if (e25_mission.output.finish_event != 0u) {
                SignalDriver_Emit(SIGNAL_EVENT_STOP);
            }
#if CAR_ENABLE_LINE_SENSOR
            if (e25_mission.output.drive_enabled != 0u) {
                switch (e25_navigation.output.command) {
                case E25_CORNER_NAV_COMMAND_LINE: {
                    float target_speed_mps;
                    const uint8_t alignment_active =
                        ((e25_navigation.output.state ==
                          E25_CORNER_NAV_ALIGN_LINE) ||
                         (e25_navigation.output.state ==
                          E25_CORNER_NAV_EDGE_RECOVER))
                            ? 1u
                            : 0u;

                    command.enabled =
                        ((line_tracking_valid != 0u) &&
                         (state.imu.ready != 0u) &&
                         (state.imu.fault_flags == 0u))
                            ? 1u
                            : 0u;
                    command.type = CHASSIS_COMMAND_LINE;
                    target_speed_mps =
                        (alignment_active != 0u)
                            ? e25_navigation.output.linear_speed_mps
                            : E25SpeedPlanner_Update(
                                  &e25_speed_planner,
                                  (uint8_t)(
                                      e25_mission.output.total_vertices %
                                      E25_SPEED_PLANNER_SEGMENT_COUNT),
                                  e25_corner.distance_since_reference_m,
                                  e25_mission.output.requested_speed_mps,
                                  0.5f *
                                      (fabsf(state.sensors.left_speed_mps) +
                                       fabsf(state.sensors.right_speed_mps)),
                                  dt_s);
                    if (alignment_active != 0u) {
                        E25SpeedPlanner_Sync(&e25_speed_planner,
                                             target_speed_mps);
                    }
                    command.v_mps = target_speed_mps;
                    if (command.enabled == 0u) {
                        E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
                        command.v_mps = 0.0f;
                    }
                    command.line_segment_yaw_deg =
                        WrapAngleDeg(
                            e25_route_yaw_origin_deg +
                            90.0f *
                                (float)(e25_mission.output.total_vertices +
                                        ((alignment_active != 0u)
                                             ? 1u
                                             : 0u)));
                    command.line_segment_yaw_valid =
                        e25_route_yaw_valid;
                    break;
                }
                case E25_CORNER_NAV_COMMAND_HEADING:
                    if ((state.imu.ready != 0u) &&
                        (state.imu.fault_flags == 0u)) {
                        float yaw_command = YawController_Update(
                            ChassisSystem_GetYawController(),
                            e25_navigation.output.target_yaw_deg,
                            state.imu.yaw_deg,
                            state.imu.gyro_z_dps,
                            dt_s);

                        if (e25_navigation.output.state ==
                            E25_CORNER_NAV_TURN_LEFT) {
                            yaw_command = ClampFloat(
                                yaw_command,
                                e25_navigation.config
                                    .turn_min_angular_speed_radps,
                                e25_navigation.config
                                    .turn_max_angular_speed_radps);
                        } else {
                            yaw_command = ClampFloat(
                                yaw_command,
                                -e25_navigation.config
                                     .advance_max_angular_speed_radps,
                                e25_navigation.config
                                    .advance_max_angular_speed_radps);
                        }
                        command.enabled = 1u;
                        command.type = CHASSIS_COMMAND_TWIST;
                        command.v_mps =
                            e25_navigation.output.linear_speed_mps;
                        E25SpeedPlanner_Sync(&e25_speed_planner,
                                             command.v_mps);
                        command.w_radps = yaw_command;
                    }
                    break;
                case E25_CORNER_NAV_COMMAND_TWIST:
                    command.enabled = 1u;
                    command.type = CHASSIS_COMMAND_TWIST;
                    command.v_mps =
                        e25_navigation.output.linear_speed_mps;
                    E25SpeedPlanner_Sync(&e25_speed_planner,
                                         command.v_mps);
                    command.w_radps =
                        e25_navigation.output.angular_speed_radps;
                    break;
                case E25_CORNER_NAV_COMMAND_STOP:
                default:
                    E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
                    break;
                }
            } else {
                E25SpeedPlanner_Reset(&e25_speed_planner, 0.0f);
            }
#endif
            AppState_PublishE25SpeedPlanner(
                &e25_speed_planner.output);
            break;
        }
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
