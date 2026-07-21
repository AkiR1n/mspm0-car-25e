#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "e25_corner_detector.h"
#include "e25_corner_nav.h"
#include "e25_mission.h"
#include "e25_speed_planner.h"
#include "line_observation.h"

static e25_mission_config_t MakeConfig(void)
{
    const e25_mission_config_t config = {
        .cruise_speed_mps = 0.12f,
        .expected_side_length_m = 1.0f,
        .max_runtime_ms = 100000u,
        .line_loss_fault_ms = 50u,
        .stopped_confirm_ms = 40u,
        .stop_timeout_ms = 500u,
        .vertices_per_lap = 4u,
        .max_laps = 5u,
        .require_imu = 1u,
        .require_supervisor_link = 0u,
    };
    return config;
}

static e25_mission_input_t MakeInput(uint32_t now_ms, float distance_m)
{
    const e25_mission_input_t input = {
        .now_ms = now_ms,
        .distance_m = distance_m,
        .line_detected = 1u,
        .line_loss_allowed = 0u,
        .imu_healthy = 1u,
        .supervisor_link_healthy = 1u,
        .corner_navigation_healthy = 1u,
        .vehicle_stopped = 0u,
        .corner_event = 0u,
    };
    return input;
}

static void StartMission(e25_mission_t *mission,
                         const e25_mission_config_t *config,
                         uint8_t laps,
                         uint32_t now_ms)
{
    E25Mission_Init(mission, config);
    assert(E25Mission_Arm(mission, laps, now_ms, 0.0f) != 0u);
    assert(E25Mission_Start(mission, now_ms, 0.0f) != 0u);
}

static void TestOneToFiveLapsAndSingleFinish(void)
{
    const e25_mission_config_t config = MakeConfig();

    for (uint8_t laps = 1u; laps <= 5u; ++laps) {
        e25_mission_t mission;
        uint32_t now_ms = 100u;
        float distance_m = 0.0f;

        StartMission(&mission, &config, laps, now_ms);
        for (uint32_t vertex = 0u; vertex < (uint32_t)laps * 4u;
             ++vertex) {
            e25_mission_input_t input;

            now_ms += 500u;
            distance_m += 1.0f;
            input = MakeInput(now_ms, distance_m);
            input.corner_event = 1u;
            E25Mission_Step(&mission, &input);
            assert(mission.output.corner_event != 0u);
            if (vertex + 1u < (uint32_t)laps * 4u) {
                assert(mission.output.state == E25_MISSION_RUNNING);
                assert(mission.output.stop_event == 0u);
            }
        }

        assert(mission.output.state == E25_MISSION_STOPPING);
        assert(mission.output.completed_laps == laps);
        assert(mission.output.stop_event != 0u);
        assert(mission.output.drive_enabled == 0u);

        e25_mission_input_t stopped = MakeInput(now_ms + 10u, distance_m);
        stopped.vehicle_stopped = 1u;
        E25Mission_Step(&mission, &stopped);
        assert(mission.output.state == E25_MISSION_STOPPING);
        assert(mission.output.stop_event == 0u);

        stopped.now_ms += config.stopped_confirm_ms;
        E25Mission_Step(&mission, &stopped);
        assert(mission.output.state == E25_MISSION_FINISHED);
        assert(mission.output.finish_event != 0u);

        ++stopped.now_ms;
        E25Mission_Step(&mission, &stopped);
        assert(mission.output.state == E25_MISSION_FINISHED);
        assert(mission.output.finish_event == 0u);
        assert(mission.output.drive_enabled == 0u);
    }
}

static void TestLineLossStopsImmediatelyThenLatches(void)
{
    const e25_mission_config_t config = MakeConfig();
    e25_mission_t mission;
    e25_mission_input_t input;

    StartMission(&mission, &config, 1u, 0u);
    input = MakeInput(10u, 0.01f);
    E25Mission_Step(&mission, &input);
    assert(mission.output.drive_enabled != 0u);

    input.now_ms = 20u;
    input.line_detected = 0u;
    E25Mission_Step(&mission, &input);
    assert(mission.output.state == E25_MISSION_RUNNING);
    assert(mission.output.drive_enabled == 0u);

    input.now_ms += config.line_loss_fault_ms;
    E25Mission_Step(&mission, &input);
    assert(mission.output.state == E25_MISSION_FAULT);
    assert(mission.output.fault == E25_FAULT_LINE_LOST);
}

static void TestLineLossIsScopedToTracking(void)
{
    const e25_mission_config_t config = MakeConfig();
    e25_mission_t mission;
    e25_mission_input_t input;

    StartMission(&mission, &config, 1u, 0u);
    input = MakeInput(10u, 0.01f);
    input.line_detected = 0u;
    input.line_loss_allowed = 1u;
    E25Mission_Step(&mission, &input);
    assert(mission.output.state == E25_MISSION_RUNNING);
    assert(mission.output.drive_enabled != 0u);

    input.now_ms = 20u;
    input.corner_navigation_healthy = 0u;
    E25Mission_Step(&mission, &input);
    assert(mission.output.state == E25_MISSION_FAULT);
    assert(mission.output.fault == E25_FAULT_CORNER_NAVIGATION);
}

static void TestFaultsRequireExplicitReset(void)
{
    e25_mission_config_t config = MakeConfig();
    e25_mission_t mission;
    e25_mission_input_t input;

    StartMission(&mission, &config, 1u, 0u);
    E25Mission_Abort(&mission, E25_FAULT_ESTOP, 10u);
    assert(mission.output.state == E25_MISSION_FAULT);
    assert(E25Mission_Arm(&mission, 1u, 20u, 0.0f) == 0u);
    E25Mission_Reset(&mission);
    assert(E25Mission_Arm(&mission, 1u, 20u, 0.0f) != 0u);

    config.require_supervisor_link = 1u;
    StartMission(&mission, &config, 1u, 0u);
    input = MakeInput(1u, 0.0f);
    input.supervisor_link_healthy = 0u;
    E25Mission_Step(&mission, &input);
    assert(mission.output.fault == E25_FAULT_SUPERVISOR_LINK);

    StartMission(&mission, &config, 1u, 0u);
    input = MakeInput(1u, 0.0f);
    input.imu_healthy = 0u;
    E25Mission_Step(&mission, &input);
    assert(mission.output.fault == E25_FAULT_IMU);
}

static void TestTimeWrapAndRuntimeTimeout(void)
{
    e25_mission_config_t config = MakeConfig();
    e25_mission_t mission;
    e25_mission_input_t input;
    const uint32_t started = UINT32_MAX - 20u;

    config.max_runtime_ms = 100u;
    StartMission(&mission, &config, 1u, started);
    input = MakeInput(30u, 0.1f);
    E25Mission_Step(&mission, &input);
    assert(mission.output.elapsed_ms == 51u);
    assert(mission.output.state == E25_MISSION_RUNNING);

    input.now_ms = 100u;
    E25Mission_Step(&mission, &input);
    assert(mission.output.state == E25_MISSION_FAULT);
    assert(mission.output.fault == E25_FAULT_RUNTIME_TIMEOUT);
}

static void TestCornerDebounceAndSeparation(void)
{
    const e25_corner_detector_config_t config = {
        .required_active_mask = 0x07u,
        .max_active_sensors = 4u,
        .confirm_ms = 10u,
        .accumulation_window_ms = 40u,
        .release_ms = 10u,
        .initial_guard_ms = 20u,
        .min_event_interval_ms = 100u,
        .initial_guard_distance_m = 0.10f,
        .min_event_distance_m = 0.20f,
        .search_start_distance_m = 0.50f,
        .search_end_distance_m = 0.70f,
        .approach_ramp_distance_m = 0.10f,
        .approach_speed_mps = 0.20f,
    };
    e25_corner_detector_t detector;

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector, 24u, 0.15f, 1u, 0x70u) == 0u);
    assert(E25CornerDetector_Update(&detector, 25u, 0.15f, 1u, 0x7Fu) == 0u);
    assert(E25CornerDetector_Update(&detector, 26u, 0.15f, 1u, 0x07u) == 0u);
    assert(E25CornerDetector_Update(&detector, 37u, 0.15f, 1u, 0x0Fu) != 0u);
    /* A broad sample still contains the complete marker and must not release
     * the detector merely because it exceeds max_active_sensors. */
    assert(E25CornerDetector_Update(&detector, 50u, 0.16f, 1u, 0x1Fu) == 0u);
    assert(detector.armed == 0u);

    /* A normal biased line may keep OUT1..OUT3 partially active. It releases
     * the complete 0x07 marker pattern and must rearm after release_ms. */
    assert(E25CornerDetector_Update(&detector, 60u, 0.17f, 1u, 0x04u) == 0u);
    assert(E25CornerDetector_Update(&detector, 71u, 0.18f, 1u, 0x0Cu) == 0u);
    assert(detector.armed != 0u);
    assert(E25CornerDetector_Update(&detector, 200u, 0.40f, 1u, 0x0Fu) == 0u);
    assert(E25CornerDetector_Update(&detector, 211u, 0.40f, 1u, 0x0Fu) != 0u);
    assert(detector.event_count == 2u);
}

static void TestCornerSearchWindowAccumulatesMarkerWithoutBlindFallback(void)
{
    const e25_corner_detector_config_t config = {
        .required_active_mask = 0x07u,
        .max_active_sensors = 4u,
        .confirm_ms = 20u,
        .accumulation_window_ms = 60u,
        .release_ms = 20u,
        .initial_guard_ms = 100u,
        .min_event_interval_ms = 300u,
        .initial_guard_distance_m = 0.10f,
        .min_event_distance_m = 0.20f,
        .search_start_distance_m = 0.70f,
        .search_end_distance_m = 1.10f,
        .approach_ramp_distance_m = 0.20f,
        .approach_speed_mps = 0.20f,
        .final_approach_start_distance_m = 0.95f,
        .final_approach_ramp_distance_m = 0.02f,
        .final_approach_speed_mps = 0.10f,
    };
    e25_corner_detector_t detector;
    float limited_speed_mps;

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector,
                                    500u,
                                    0.70f,
                                    1u,
                                    0x01u) == 0u);
    assert(E25CornerDetector_IsApproaching(&detector) != 0u);
    assert(E25CornerDetector_Update(&detector,
                                    520u,
                                    0.72f,
                                    1u,
                                    0x02u) == 0u);
    assert(E25CornerDetector_Update(&detector,
                                    540u,
                                    0.74f,
                                    1u,
                                    0x04u) != 0u);
    assert(detector.event_count == 1u);

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector,
                                    700u,
                                    0.90f,
                                    1u,
                                    0x08u) == 0u);
    assert(E25CornerDetector_IsApproaching(&detector) != 0u);
    assert(E25CornerDetector_SearchExpired(&detector) == 0u);
    limited_speed_mps = E25CornerDetector_LimitSpeed(&detector, 0.45f);
    assert(limited_speed_mps > 0.199f);
    assert(limited_speed_mps < 0.201f);
    assert(E25CornerDetector_Update(&detector,
                                    710u,
                                    0.96f,
                                    1u,
                                    0x08u) == 0u);
    limited_speed_mps = E25CornerDetector_LimitSpeed(&detector, 0.45f);
    assert(limited_speed_mps > 0.149f);
    assert(limited_speed_mps < 0.151f);
    assert(E25CornerDetector_Update(&detector,
                                    715u,
                                    0.98f,
                                    1u,
                                    0x08u) == 0u);
    limited_speed_mps = E25CornerDetector_LimitSpeed(&detector, 0.45f);
    assert(limited_speed_mps > 0.099f);
    assert(limited_speed_mps < 0.101f);
    limited_speed_mps = E25CornerDetector_LimitSpeedForTurn(
        &detector,
        0.45f,
        0.08f);
    assert(limited_speed_mps > 0.079f);
    assert(limited_speed_mps < 0.081f);
    assert(E25CornerDetector_Update(&detector,
                                    720u,
                                    1.10f,
                                    1u,
                                    0x08u) == 0u);
    assert(E25CornerDetector_SearchExpired(&detector) == 0u);
    assert(E25CornerDetector_Update(&detector,
                                    740u,
                                    1.101f,
                                    1u,
                                    0x08u) == 0u);
    assert(E25CornerDetector_SearchExpired(&detector) != 0u);
    assert(detector.event_count == 0u);

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector,
                                    500u,
                                    0.80f,
                                    1u,
                                    0x01u) == 0u);
    assert(E25CornerDetector_Update(&detector,
                                    540u,
                                    0.82f,
                                    1u,
                                    0x02u) == 0u);
    assert(E25CornerDetector_Update(&detector,
                                    570u,
                                    0.84f,
                                    1u,
                                    0x04u) == 0u);
    assert(detector.event_count == 0u);
}

static void TestCornerSearchAcceptsOnlyContiguousFiveSensorMarker(void)
{
    const e25_corner_detector_config_t config = {
        .required_active_mask = 0x07u,
        .max_active_sensors = 5u,
        .confirm_ms = 20u,
        .accumulation_window_ms = 60u,
        .release_ms = 20u,
        .initial_guard_ms = 100u,
        .min_event_interval_ms = 300u,
        .initial_guard_distance_m = 0.10f,
        .min_event_distance_m = 0.20f,
        .search_start_distance_m = 0.65f,
        .search_end_distance_m = 1.10f,
        .approach_ramp_distance_m = 0.25f,
        .approach_speed_mps = 0.35f,
    };
    e25_corner_detector_t detector;

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector,
                                    800u,
                                    0.95f,
                                    1u,
                                    0x1Fu) != 0u);
    assert(detector.event_count == 1u);

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector,
                                    800u,
                                    0.95f,
                                    1u,
                                    0x3Fu) == 0u);
    assert(E25CornerDetector_Update(&detector,
                                    820u,
                                    0.96f,
                                    1u,
                                    0x7Fu) == 0u);
    assert(E25CornerDetector_Update(&detector,
                                    840u,
                                    0.97f,
                                    1u,
                                    0x57u) == 0u);
    assert(detector.event_count == 0u);
}

static e25_corner_nav_config_t MakeCornerNavConfig(void)
{
    const e25_corner_nav_config_t config = {
        .advance_distance_m = 0.07f,
        .advance_speed_mps = 0.08f,
        .advance_max_angular_speed_radps = 0.4f,
        .advance_timeout_ms = 1000u,
        .settle_ms = 100u,
        .turn_angle_deg = 90.0f,
        .turn_brake_angle_deg = 75.0f,
        .turn_tolerance_deg = 5.0f,
        .turn_min_angular_speed_radps = 0.75f,
        .turn_max_angular_speed_radps = 1.8f,
        .turn_timeout_ms = 2000u,
        .wrong_direction_fault_deg = 10.0f,
        .reacquire_preview_mask = 0x04u,
        .reacquire_preview_min_angle_deg = 65.0f,
        .reacquire_line_mask = 0x1Cu,
        .reacquire_max_active_sensors = 3u,
        .reacquire_position_tolerance = 0.40f,
        .reacquire_confirm_ms = 120u,
        .reacquire_final_tolerance_deg = 2.0f,
        .reacquire_final_min_angular_speed_radps = 0.25f,
        .reacquire_gyro_confirm_ms = 20u,
        .reacquire_max_gyro_dps = 3.0f,
        .reacquire_angular_speed_radps = 0.75f,
        .reacquire_reverse_max_angular_speed_radps = 0.25f,
        .reacquire_angle_kp_radps_per_deg = 0.035f,
        .reacquire_gyro_kd_radps_per_dps = 0.008f,
        .reacquire_line_kp_radps = 0.15f,
        .reacquire_slew_rate_radps2 = 4.0f,
        .reacquire_creep_speed_mps = 0.05f,
        .reacquire_creep_min_angle_deg = 80.0f,
        .reacquire_creep_max_gyro_dps = 15.0f,
        .reacquire_creep_stop_gyro_dps = 30.0f,
        .reacquire_creep_max_abs_line_position = 0.50f,
        .reacquire_min_angle_deg = 60.0f,
        .reacquire_max_angle_deg = 110.0f,
        .reacquire_timeout_ms = 2500u,
        .align_line_max_abs_position = 0.80f,
        .align_line_speed_mps = 0.12f,
        .align_line_timeout_ms = 1800u,
        .edge_recover_speed_mps = 0.08f,
        .edge_recover_timeout_ms = 1000u,
    };
    return config;
}

static e25_corner_nav_config_t MakeRollingCornerNavConfig(void)
{
    e25_corner_nav_config_t config = MakeCornerNavConfig();

    config.rolling_turn_enable = 1u;
    config.rolling_turn_speed_mps = 0.20f;
    config.rolling_turn_radius_m = 0.075f;
    config.rolling_wheel_base_m = 0.120f;
    config.rolling_entry_ramp_ms = 100u;
    config.rolling_turn_slew_rate_radps2 = 20.0f;
    config.rolling_brake_response_s = 0.180f;
    config.rolling_exit_speed_mps = 0.12f;
    config.turn_angle_deg = 91.0f;
    config.turn_tolerance_deg = 3.0f;
    config.turn_max_angular_speed_radps = 3.40f;
    config.reacquire_confirm_ms = 40u;
    config.reacquire_final_tolerance_deg = 2.0f;
    config.reacquire_final_min_angular_speed_radps = 0.25f;
    config.reacquire_gyro_confirm_ms = 20u;
    config.reacquire_max_gyro_dps = 12.0f;
    config.reacquire_angular_speed_radps = 1.40f;
    config.reacquire_reverse_max_angular_speed_radps = 0.30f;
    config.reacquire_angle_kp_radps_per_deg = 0.050f;
    config.reacquire_gyro_kd_radps_per_dps = 0.010f;
    config.reacquire_line_kp_radps = 0.20f;
    config.reacquire_slew_rate_radps2 = 12.0f;
    config.reacquire_line_mask = 0x7Fu;
    config.reacquire_position_tolerance = 0.45f;
    config.reacquire_min_angle_deg = 35.0f;
    config.reacquire_max_angle_deg = 115.0f;
    config.align_line_max_abs_position = 0.80f;
    config.align_line_speed_mps = 0.18f;
    config.align_line_timeout_ms = 1800u;
    config.edge_recover_speed_mps = 0.12f;
    config.edge_recover_timeout_ms = 1000u;
    return config;
}

static void SetCornerNavLine(e25_corner_nav_input_t *input,
                             uint8_t bits)
{
    const line_observation_t observation =
        LineObservation_FromBits(bits, -1);

    input->line_detected =
        (observation.active_count != 0u) ? 1u : 0u;
    input->line_bits = bits;
    input->line_position_normalized =
        observation.position_normalized;
    input->line_active_count = observation.active_count;
    input->line_pattern_contiguous = observation.contiguous;
}

static e25_corner_nav_input_t MakeCornerNavInput(uint32_t now_ms,
                                                  float distance_m,
                                                  float yaw_deg,
                                                  float yaw_unwrapped_deg)
{
    e25_corner_nav_input_t input = {
        .now_ms = now_ms,
        .distance_m = distance_m,
        .yaw_deg = yaw_deg,
        .yaw_unwrapped_deg = yaw_unwrapped_deg,
        .gyro_z_dps = 0.0f,
        .corner_trigger = 0u,
    };

    SetCornerNavLine(&input, 0x08u);
    return input;
}

static void EnterCornerTurn(e25_corner_nav_t *navigation,
                            const e25_corner_nav_config_t *config)
{
    e25_corner_nav_input_t input;

    E25CornerNav_Init(navigation, config);
    input = MakeCornerNavInput(0u, 0.0f, 0.0f, 0.0f);
    input.corner_trigger = 1u;
    E25CornerNav_Step(navigation, &input);
    input = MakeCornerNavInput(100u, 0.071f, 0.0f, 0.0f);
    E25CornerNav_Step(navigation, &input);
    input.now_ms += config->settle_ms;
    E25CornerNav_Step(navigation, &input);
    assert(navigation->output.state == E25_CORNER_NAV_TURN_LEFT);
}

static uint32_t EnterCornerReacquire(
    e25_corner_nav_t *navigation,
    const e25_corner_nav_config_t *config)
{
    e25_corner_nav_input_t input;
    uint32_t now_ms;

    EnterCornerTurn(navigation, config);
    now_ms = 100u + config->settle_ms + 20u;
    input = MakeCornerNavInput(now_ms,
                               0.071f,
                               config->turn_brake_angle_deg,
                               config->turn_brake_angle_deg);
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(navigation, &input);
    assert(navigation->output.state == E25_CORNER_NAV_REACQUIRE);
    return now_ms;
}

static void TestCornerNavigationHappyPathAcrossYawWrap(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;

    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_LINE);
    assert(navigation.output.line_required != 0u);

    input = MakeCornerNavInput(100u, 1.0f, 170.0f, 170.0f);
    SetCornerNavLine(&input, 0x07u);
    input.corner_trigger = 1u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_ADVANCE);
    assert(navigation.output.corner_started_event != 0u);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_HEADING);
    assert(navigation.output.line_required == 0u);
    assert(navigation.output.target_yaw_deg == 170.0f);

    input = MakeCornerNavInput(700u, 1.071f, 170.0f, 170.0f);
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_SETTLE);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_STOP);

    input.now_ms = 800u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_HEADING);
    assert(navigation.output.target_yaw_deg == 260.0f);

    input = MakeCornerNavInput(1400u, 1.071f, -120.0f, 240.0f);
    SetCornerNavLine(&input, 0x04u);
    input.gyro_z_dps = 40.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_TWIST);
    assert(navigation.output.angular_speed_radps ==
           config.turn_min_angular_speed_radps);
    assert(navigation.output.linear_speed_mps == 0.0f);

    input = MakeCornerNavInput(1420u, 1.071f, -118.0f, 242.0f);
    SetCornerNavLine(&input, 0x04u);
    input.gyro_z_dps = 35.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);
    assert(navigation.output.angular_speed_radps > 0.0f);
    assert(navigation.output.angular_speed_radps <
           config.turn_min_angular_speed_radps);

    input = MakeCornerNavInput(1520u, 1.071f, -101.0f, 259.0f);
    SetCornerNavLine(&input, 0x08u);
    input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);
    assert(navigation.output.line_required != 0u);

    input.now_ms += 20u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.corner_completed_event == 0u);
}

static void TestRollingCornerNavigationKeepsBothWheelsForward(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    const float half_wheel_base_m = 0.060f;
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;
    float left_target_mps;
    float right_target_mps;

    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);

    input = MakeCornerNavInput(0u, 1.0f, 170.0f, 170.0f);
    SetCornerNavLine(&input, 0x07u);
    input.corner_trigger = 1u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_ADVANCE);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_TWIST);
    assert(fabsf(navigation.output.linear_speed_mps - 0.20f) < 1e-6f);
    assert(fabsf(navigation.output.angular_speed_radps) < 1e-6f);

    input = MakeCornerNavInput(20u, 1.004f, 170.5f, 170.5f);
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_ADVANCE);
    assert(navigation.output.angular_speed_radps > 0.0f);

    input.now_ms = config.rolling_entry_ramp_ms;
    input.yaw_deg = 178.0f;
    input.yaw_unwrapped_deg = 178.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_TWIST);
    assert(navigation.output.angular_speed_radps > 0.0f);
    left_target_mps = navigation.output.linear_speed_mps -
                      navigation.output.angular_speed_radps *
                          half_wheel_base_m;
    right_target_mps = navigation.output.linear_speed_mps +
                       navigation.output.angular_speed_radps *
                           half_wheel_base_m;
    assert(left_target_mps > 0.0f);
    assert(right_target_mps > left_target_mps);

    input = MakeCornerNavInput(180u, 1.030f, -120.0f, 240.0f);
    SetCornerNavLine(&input, 0x04u);
    input.gyro_z_dps = 120.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_TWIST);
    assert(fabsf(navigation.output.linear_speed_mps -
                 config.rolling_turn_speed_mps) < 1e-6f);
    assert(navigation.output.angular_speed_radps > 0.0f);
    left_target_mps = navigation.output.linear_speed_mps -
                      navigation.output.angular_speed_radps *
                          half_wheel_base_m;
    assert(left_target_mps > 0.0f);

    input = MakeCornerNavInput(300u, 1.050f, -100.0f, 260.0f);
    SetCornerNavLine(&input, 0x08u);
    input.gyro_z_dps = 5.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);
    assert(navigation.output.linear_speed_mps >=
           config.rolling_exit_speed_mps);
    assert(navigation.output.linear_speed_mps <
           config.rolling_turn_speed_mps);
    left_target_mps = navigation.output.linear_speed_mps -
                      navigation.output.angular_speed_radps *
                          half_wheel_base_m;
    assert(left_target_mps > 0.0f);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_LINE);
}

static void TestRollingCornerUsesTwoStageReacquireGate(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;
    const uint32_t started_ms =
        EnterCornerReacquire(&navigation, &config);

    /* The wider 88..94-degree window starts accumulating stable line
     * evidence even while residual yaw rate remains above the final gate. */
    input = MakeCornerNavInput(started_ms + 20u,
                               0.12f,
                               88.0f,
                               88.0f);
    SetCornerNavLine(&input, 0x08u);
    input.gyro_z_dps = 20.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.line_candidate_active != 0u);
    assert(navigation.gyro_candidate_active == 0u);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.line_candidate_active != 0u);
    assert(navigation.gyro_candidate_active == 0u);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += 20u;
    input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.line_candidate_active != 0u);
    assert(navigation.gyro_candidate_active == 0u);
    assert(navigation.output.corner_completed_event == 0u);
    assert(navigation.output.angular_speed_radps >=
           config.reacquire_final_min_angular_speed_radps - 1e-6f);
    assert((navigation.output.reacquire_gate_flags &
            E25_CORNER_NAV_GATE_FINAL_APPROACH_BOOST) != 0u);

    /* Entering the tighter 89..93-degree final window does not complete
     * until gyro Z has independently remained stable for 20 ms. */
    input.now_ms += 20u;
    input.yaw_deg = 89.2f;
    input.yaw_unwrapped_deg = 89.2f;
    input.gyro_z_dps = 20.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.line_candidate_active != 0u);
    assert(navigation.gyro_candidate_active == 0u);

    input.now_ms += 20u;
    input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.gyro_candidate_active != 0u);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += config.reacquire_gyro_confirm_ms - 1u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += 1u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);
}

static void TestRollingCornerDelegatesBiasedLineRecovery(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t near_navigation;
    e25_corner_nav_t opposite_navigation;
    e25_corner_nav_t edge_navigation;
    e25_corner_nav_input_t input;
    uint32_t started_ms =
        EnterCornerReacquire(&near_navigation, &config);

    input = MakeCornerNavInput(started_ms + 100u,
                               0.12f,
                               89.0f,
                               89.0f);
    SetCornerNavLine(&input, 0x02u);
    input.gyro_z_dps = 0.0f;
    E25CornerNav_Step(&near_navigation, &input);
    input.now_ms += config.reacquire_gyro_confirm_ms;
    E25CornerNav_Step(&near_navigation, &input);
    assert(near_navigation.output.state == E25_CORNER_NAV_ALIGN_LINE);
    assert(near_navigation.output.command == E25_CORNER_NAV_COMMAND_LINE);
    assert(near_navigation.output.line_required != 0u);
    assert(fabsf(near_navigation.output.linear_speed_mps -
                 config.align_line_speed_mps) < 1e-6f);

    started_ms = EnterCornerReacquire(&opposite_navigation, &config);
    input = MakeCornerNavInput(started_ms + 100u,
                               0.12f,
                               89.0f,
                               89.0f);
    SetCornerNavLine(&input, 0x20u);
    input.gyro_z_dps = 0.0f;
    E25CornerNav_Step(&opposite_navigation, &input);
    input.now_ms += config.reacquire_gyro_confirm_ms;
    E25CornerNav_Step(&opposite_navigation, &input);
    assert(opposite_navigation.output.state == E25_CORNER_NAV_ALIGN_LINE);

    started_ms = EnterCornerReacquire(&edge_navigation, &config);
    input = MakeCornerNavInput(started_ms + 100u,
                               0.12f,
                               89.0f,
                               89.0f);
    SetCornerNavLine(&input, 0x01u);
    input.gyro_z_dps = 0.0f;
    E25CornerNav_Step(&edge_navigation, &input);
    input.now_ms += config.reacquire_gyro_confirm_ms;
    E25CornerNav_Step(&edge_navigation, &input);
    assert(edge_navigation.output.state == E25_CORNER_NAV_EDGE_RECOVER);
    assert(edge_navigation.output.command == E25_CORNER_NAV_COMMAND_LINE);
    assert(fabsf(edge_navigation.output.linear_speed_mps -
                 config.edge_recover_speed_mps) < 1e-6f);

    SetCornerNavLine(&input, 0x02u);
    input.now_ms += 20u;
    E25CornerNav_Step(&edge_navigation, &input);
    assert(edge_navigation.output.state == E25_CORNER_NAV_ALIGN_LINE);

    SetCornerNavLine(&input, 0x08u);
    input.now_ms += 20u;
    E25CornerNav_Step(&edge_navigation, &input);
    assert(edge_navigation.output.state == E25_CORNER_NAV_ALIGN_LINE);
    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&edge_navigation, &input);
    assert(edge_navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(edge_navigation.output.corner_completed_event != 0u);
}

static void TestRollingCornerNavigationRejectsUnsafeGeometry(void)
{
    e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t navigation;

    config.rolling_turn_speed_mps = 0.35f;
    config.rolling_turn_radius_m = 0.065f;
    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_INVALID_CONFIG);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_STOP);

    config = MakeRollingCornerNavConfig();
    config.rolling_turn_radius_m = 0.060f;
    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_INVALID_CONFIG);

    config = MakeRollingCornerNavConfig();
    config.reacquire_final_tolerance_deg =
        config.turn_tolerance_deg + 1.0f;
    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_INVALID_CONFIG);

    config = MakeRollingCornerNavConfig();
    config.reacquire_gyro_confirm_ms = 0u;
    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_INVALID_CONFIG);

    config = MakeRollingCornerNavConfig();
    config.reacquire_final_min_angular_speed_radps =
        config.reacquire_angular_speed_radps + 0.1f;
    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_INVALID_CONFIG);

    config = MakeRollingCornerNavConfig();
    config.align_line_max_abs_position =
        config.reacquire_position_tolerance;
    E25CornerNav_Init(&navigation, &config);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_INVALID_CONFIG);
}

static void TestRollingCornerUsesModerateBrakingFromPhysicalTrace(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;

    E25CornerNav_Init(&navigation, &config);
    input = MakeCornerNavInput(0u, 1.0f, 0.0f, 0.0f);
    SetCornerNavLine(&input, 0x07u);
    input.corner_trigger = 1u;
    E25CornerNav_Step(&navigation, &input);

    input = MakeCornerNavInput(100u, 1.02f, 0.0f, 0.0f);
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);

    input = MakeCornerNavInput(150u, 1.03f, 35.60f, 35.60f);
    SetCornerNavLine(&input, 0u);
    input.gyro_z_dps = 136.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);

    input = MakeCornerNavInput(200u, 1.04f, 42.69f, 42.69f);
    SetCornerNavLine(&input, 0u);
    input.gyro_z_dps = 137.4f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);

    input = MakeCornerNavInput(220u, 1.045f, 49.79f, 49.79f);
    SetCornerNavLine(&input, 0u);
    input.gyro_z_dps = 143.8f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_TWIST);
    assert(fabsf(navigation.output.linear_speed_mps -
                 config.rolling_turn_speed_mps) < 1e-6f);
}

static void TestRollingCornerAllowsPredictiveBrakingBeforeMinimumAngle(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;

    E25CornerNav_Init(&navigation, &config);
    input = MakeCornerNavInput(0u, 1.0f, 0.0f, 0.0f);
    SetCornerNavLine(&input, 0x07u);
    input.corner_trigger = 1u;
    E25CornerNav_Step(&navigation, &input);

    input = MakeCornerNavInput(100u, 1.02f, 0.0f, 0.0f);
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);

    input = MakeCornerNavInput(180u, 1.04f, 30.6f, 30.6f);
    SetCornerNavLine(&input, 0u);
    input.gyro_z_dps = 199.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);

    input = MakeCornerNavInput(200u, 1.045f, 33.0f, 33.0f);
    SetCornerNavLine(&input, 0u);
    input.gyro_z_dps = 180.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_NONE);

    input = MakeCornerNavInput(400u, 1.09f, 92.0f, 92.0f);
    SetCornerNavLine(&input, 0x0Cu);
    input.gyro_z_dps = 5.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);
}

static void TestRollingCornerRequiresCentralAdjacentPair(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_t outer_navigation;
    e25_corner_nav_input_t input;
    e25_corner_nav_input_t outer_input;
    const uint32_t started_ms =
        EnterCornerReacquire(&navigation, &config);

    input = MakeCornerNavInput(started_ms + 500u,
                               0.12f,
                               90.0f,
                               90.0f);
    SetCornerNavLine(&input, 0x0Cu);
    input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);

    EnterCornerReacquire(&outer_navigation, &config);
    outer_input = MakeCornerNavInput(started_ms + 500u,
                                     0.12f,
                                     90.0f,
                                     90.0f);
    SetCornerNavLine(&outer_input, 0x02u);
    outer_input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&outer_navigation, &outer_input);
    outer_input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&outer_navigation, &outer_input);
    assert(outer_navigation.output.state == E25_CORNER_NAV_ALIGN_LINE);
    assert(outer_navigation.output.corner_completed_event == 0u);

    /* A pattern farther toward the edge must fall back to the slower
     * recovery tier rather than being counted as a completed corner. */
    SetCornerNavLine(&outer_input, 0x03u);
    outer_input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&outer_navigation, &outer_input);
    assert(outer_navigation.output.state == E25_CORNER_NAV_EDGE_RECOVER);
    assert(outer_navigation.output.corner_completed_event == 0u);
}

static void TestCornerNavigationFaultsStopTheManeuver(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;

    E25CornerNav_Init(&navigation, &config);
    input = MakeCornerNavInput(0u, 0.0f, 0.0f, 0.0f);
    input.corner_trigger = 1u;
    E25CornerNav_Step(&navigation, &input);
    input.now_ms = config.advance_timeout_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_ADVANCE_TIMEOUT);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_STOP);

    E25CornerNav_Init(&navigation, &config);
    input = MakeCornerNavInput(100u, 1.11f, 0.0f, 0.0f);
    input.corner_search_expired = 1u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault ==
           E25_CORNER_NAV_FAULT_MARKER_NOT_FOUND);
    assert(navigation.output.command == E25_CORNER_NAV_COMMAND_STOP);

    EnterCornerTurn(&navigation, &config);
    input = MakeCornerNavInput(100u + config.settle_ms + 20u,
                               0.071f,
                               -11.0f,
                               -11.0f);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_WRONG_DIRECTION);

    EnterCornerTurn(&navigation, &config);
    input = MakeCornerNavInput(100u + config.settle_ms +
                                   config.turn_timeout_ms,
                               0.071f,
                               0.0f,
                               0.0f);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_TURN_TIMEOUT);

    const uint32_t reacquire_started_ms =
        EnterCornerReacquire(&navigation, &config);
    input = MakeCornerNavInput(reacquire_started_ms + 20u,
                               0.071f,
                               111.0f,
                               111.0f);
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_REACQUIRE_ANGLE);

    const uint32_t reacquire_started_again_ms =
        EnterCornerReacquire(&navigation, &config);
    input = MakeCornerNavInput(reacquire_started_again_ms +
                                   config.reacquire_timeout_ms,
                               0.071f,
                               90.0f,
                               90.0f);
    SetCornerNavLine(&input, 0u);
    input.now_ms += 20u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_FAULT);
    assert(navigation.output.fault == E25_CORNER_NAV_FAULT_REACQUIRE_TIMEOUT);
}

static void TestCornerNavigationUsesPreviewAndFusedDeceleration(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_t opposite_line_navigation;
    e25_corner_nav_input_t input;

    EnterCornerTurn(&navigation, &config);
    input = MakeCornerNavInput(300u, 0.071f, 64.0f, 64.0f);
    SetCornerNavLine(&input, 0x04u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);

    input.now_ms += 20u;
    input.yaw_deg = config.reacquire_preview_min_angle_deg;
    input.yaw_unwrapped_deg = config.reacquire_preview_min_angle_deg;
    input.gyro_z_dps = 40.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.angular_speed_radps ==
           config.turn_min_angular_speed_radps);

    opposite_line_navigation = navigation;
    input.now_ms += 200u;
    input.yaw_deg = 84.0f;
    input.yaw_unwrapped_deg = 84.0f;
    input.gyro_z_dps = 5.0f;
    SetCornerNavLine(&input, 0x04u);
    E25CornerNav_Step(&navigation, &input);
    SetCornerNavLine(&input, 0x10u);
    E25CornerNav_Step(&opposite_line_navigation, &input);
    input.now_ms += 100u;
    SetCornerNavLine(&input, 0x04u);
    E25CornerNav_Step(&navigation, &input);
    SetCornerNavLine(&input, 0x10u);
    E25CornerNav_Step(&opposite_line_navigation, &input);
    assert(navigation.output.angular_speed_radps >
           opposite_line_navigation.output.angular_speed_radps);
    assert(navigation.output.angular_speed_radps <
           config.turn_min_angular_speed_radps);
    assert(navigation.output.linear_speed_mps ==
           config.reacquire_creep_speed_mps);
    assert(opposite_line_navigation.output.linear_speed_mps ==
           config.reacquire_creep_speed_mps);

    input.now_ms += 200u;
    input.yaw_deg = 88.0f;
    input.yaw_unwrapped_deg = 88.0f;
    input.gyro_z_dps = 30.0f;
    SetCornerNavLine(&input, 0x08u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.angular_speed_radps == 0.0f);
    assert(navigation.output.linear_speed_mps == 0.0f);
}

static void TestThirdRunTraceWouldDecelerateBeforeOut4(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;
    float previous_command;

    EnterCornerTurn(&navigation, &config);
    input = MakeCornerNavInput(300u, 0.071f, 71.8795f, 71.8795f);
    SetCornerNavLine(&input, 0x04u);
    input.gyro_z_dps = 42.0601f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    previous_command = navigation.output.angular_speed_radps;

    input.now_ms += 50u;
    input.yaw_deg = 74.0918f;
    input.yaw_unwrapped_deg = 74.0918f;
    input.gyro_z_dps = 45.8752f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.angular_speed_radps < previous_command);
    previous_command = navigation.output.angular_speed_radps;

    input.now_ms += 50u;
    input.yaw_deg = 76.4306f;
    input.yaw_unwrapped_deg = 76.4306f;
    input.gyro_z_dps = 46.0110f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.angular_speed_radps < previous_command);

    input.now_ms += 50u;
    input.yaw_deg = 77.7877f;
    input.yaw_unwrapped_deg = 77.7877f;
    input.gyro_z_dps = 11.9764f;
    E25CornerNav_Step(&navigation, &input);

    input.now_ms += 50u;
    input.yaw_deg = 79.8341f;
    input.yaw_unwrapped_deg = 79.8341f;
    input.gyro_z_dps = 15.9574f;
    SetCornerNavLine(&input, 0x0Cu);
    E25CornerNav_Step(&navigation, &input);

    input.now_ms += 50u;
    input.yaw_deg = 81.0434f;
    input.yaw_unwrapped_deg = 81.0434f;
    input.gyro_z_dps = 32.3489f;
    SetCornerNavLine(&input, 0x08u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.angular_speed_radps > 0.0f);
    assert(navigation.output.angular_speed_radps < 0.10f);

    input.now_ms += 50u;
    input.yaw_deg = 82.7695f;
    input.yaw_unwrapped_deg = 82.7695f;
    input.gyro_z_dps = 37.4005f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.angular_speed_radps < 0.0f);
}

static void TestFourthRunTraceUsesForwardCreepInsteadOfStalling(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;

    EnterCornerTurn(&navigation, &config);
    input = MakeCornerNavInput(300u, 0.071f, 70.9300f, 70.9300f);
    SetCornerNavLine(&input, 0x06u);
    input.gyro_z_dps = 45.6804f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.linear_speed_mps == 0.0f);

    input.now_ms += 310u;
    input.yaw_deg = 81.0298f;
    input.yaw_unwrapped_deg = 81.0298f;
    input.gyro_z_dps = 13.0181f;
    SetCornerNavLine(&input, 0x04u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps ==
           config.reacquire_creep_speed_mps);

    input.now_ms += 20u;
    input.gyro_z_dps = 22.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps ==
           config.reacquire_creep_speed_mps);

    input.now_ms += 20u;
    input.gyro_z_dps = 31.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps == 0.0f);

    input.now_ms += 20u;
    input.gyro_z_dps = 20.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps == 0.0f);

    input.now_ms += 20u;
    input.gyro_z_dps = 14.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps ==
           config.reacquire_creep_speed_mps);

    input.now_ms += 220u;
    input.yaw_deg = 82.4087f;
    input.yaw_unwrapped_deg = 82.4087f;
    input.gyro_z_dps = 1.8743f;
    SetCornerNavLine(&input, 0x0Cu);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps ==
           config.reacquire_creep_speed_mps);
    assert(navigation.output.angular_speed_radps > 0.0f);

    input.now_ms += 20u;
    SetCornerNavLine(&input, 0u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps == 0.0f);

    input.now_ms += 20u;
    SetCornerNavLine(&input, 0x01u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps == 0.0f);
}

static void TestFifthRunTraceCapturesPoseBeforeGyroSettles(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_t drift_navigation;
    e25_corner_nav_input_t input;

    EnterCornerTurn(&navigation, &config);
    input = MakeCornerNavInput(300u, 0.071f, 71.6024f, 71.6024f);
    SetCornerNavLine(&input, 0x06u);
    input.gyro_z_dps = 45.4814f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);

    input.now_ms += 900u;
    input.yaw_deg = 89.2807f;
    input.yaw_unwrapped_deg = 89.2807f;
    input.gyro_z_dps = 10.1651f;
    SetCornerNavLine(&input, 0x08u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);
    assert(navigation.output.linear_speed_mps == 0.0f);
    assert(navigation.output.angular_speed_radps == 0.0f);
    drift_navigation = navigation;

    input.now_ms += 60u;
    input.yaw_deg = 90.0f;
    input.yaw_unwrapped_deg = 90.0f;
    input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);
    assert(navigation.output.linear_speed_mps == 0.0f);
    assert(navigation.output.angular_speed_radps == 0.0f);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);

    input.now_ms -= config.reacquire_confirm_ms;
    input.yaw_deg = 91.2f;
    input.yaw_unwrapped_deg = 91.2f;
    E25CornerNav_Step(&drift_navigation, &input);
    assert(drift_navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(drift_navigation.output.corner_completed_event == 0u);
    assert(drift_navigation.output.linear_speed_mps == 0.0f);
    assert(drift_navigation.output.angular_speed_radps == 0.0f);
}

static void TestCornerNavigationRejectsEarlyCenteredLine(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input;
    const uint32_t started_ms = EnterCornerReacquire(&navigation, &config);

    input = MakeCornerNavInput(started_ms + 20u,
                               0.071f,
                               82.0f,
                               82.0f);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += 20u;
    input.yaw_deg = 90.0f;
    input.yaw_unwrapped_deg = 90.0f;
    input.gyro_z_dps = 10.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += 20u;
    input.gyro_z_dps = 2.0f;
    SetCornerNavLine(&input, 0x7Fu);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += 20u;
    SetCornerNavLine(&input, 0x08u);
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.corner_completed_event == 0u);
    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);
}

static void TestCornerNavigationHandsOffStableCentralNeighbor(void)
{
    const e25_corner_nav_config_t config = MakeCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_t outer_navigation;
    e25_corner_nav_input_t input;
    e25_corner_nav_input_t outer_input;
    const uint32_t started_ms =
        EnterCornerReacquire(&navigation, &config);

    /* Reproduce the first full-course trace: the vehicle has reached the
     * new straight on OUT5 while residual yaw rate is still settling. */
    input = MakeCornerNavInput(started_ms + 500u,
                               0.071f,
                               91.0f,
                               91.0f);
    SetCornerNavLine(&input, 0x10u);
    input.gyro_z_dps = 22.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.linear_speed_mps == 0.0f);
    assert(navigation.output.angular_speed_radps == 0.0f);

    input.now_ms += 120u;
    input.yaw_deg = 93.5f;
    input.yaw_unwrapped_deg = 93.5f;
    input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(navigation.output.corner_completed_event == 0u);

    input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TRACK);
    assert(navigation.output.corner_completed_event != 0u);

    /* OUT6 remains too far from center and must not be handed off. */
    EnterCornerReacquire(&outer_navigation, &config);
    outer_input = MakeCornerNavInput(started_ms + 500u,
                                     0.071f,
                                     93.5f,
                                     93.5f);
    SetCornerNavLine(&outer_input, 0x20u);
    outer_input.gyro_z_dps = 2.0f;
    E25CornerNav_Step(&outer_navigation, &outer_input);
    outer_input.now_ms += config.reacquire_confirm_ms;
    E25CornerNav_Step(&outer_navigation, &outer_input);
    assert(outer_navigation.output.state == E25_CORNER_NAV_REACQUIRE);
    assert(outer_navigation.output.corner_completed_event == 0u);
}

static void TestFourCornerPipelineRearmsAndFinishes(void)
{
    const e25_mission_config_t mission_config = MakeConfig();
    const e25_corner_detector_config_t detector_config = {
        .required_active_mask = 0x07u,
        .max_active_sensors = 4u,
        .confirm_ms = 20u,
        .accumulation_window_ms = 60u,
        .release_ms = 50u,
        .initial_guard_ms = 300u,
        .min_event_interval_ms = 500u,
        .initial_guard_distance_m = 0.10f,
        .min_event_distance_m = 0.15f,
        .search_start_distance_m = 10.0f,
        .search_end_distance_m = 11.0f,
        .approach_ramp_distance_m = 0.50f,
        .approach_speed_mps = 0.08f,
    };
    const e25_corner_nav_config_t navigation_config = MakeCornerNavConfig();
    e25_mission_t mission;
    e25_corner_detector_t detector;
    e25_corner_nav_t navigation;
    uint32_t now_ms = 0u;
    float distance_m = 0.0f;
    float yaw_unwrapped_deg = 0.0f;

    StartMission(&mission, &mission_config, 1u, now_ms);
    E25CornerDetector_Init(&detector,
                           &detector_config,
                           now_ms,
                           distance_m);
    E25CornerNav_Init(&navigation, &navigation_config);

    for (uint32_t corner = 0u; corner < 4u; ++corner) {
        e25_corner_nav_input_t navigation_input;
        e25_mission_input_t mission_input;
        uint8_t corner_trigger;

        now_ms += 600u;
        distance_m = 0.50f + (float)corner;
        assert(E25CornerDetector_Update(&detector,
                                        now_ms,
                                        distance_m,
                                        1u,
                                        0x07u) == 0u);
        now_ms += detector_config.confirm_ms;
        corner_trigger = E25CornerDetector_Update(&detector,
                                                   now_ms,
                                                   distance_m,
                                                   1u,
                                                   0x07u);
        assert(corner_trigger != 0u);

        navigation_input = MakeCornerNavInput(now_ms,
                                              distance_m,
                                              yaw_unwrapped_deg,
                                              yaw_unwrapped_deg);
        SetCornerNavLine(&navigation_input, 0x07u);
        navigation_input.corner_trigger = corner_trigger;
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.state == E25_CORNER_NAV_ADVANCE);

        now_ms += 100u;
        distance_m += navigation_config.advance_distance_m + 0.001f;
        navigation_input = MakeCornerNavInput(now_ms,
                                              distance_m,
                                              yaw_unwrapped_deg,
                                              yaw_unwrapped_deg);
        SetCornerNavLine(&navigation_input, 0u);
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.state == E25_CORNER_NAV_SETTLE);

        now_ms += navigation_config.settle_ms;
        navigation_input.now_ms = now_ms;
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);

        now_ms += 100u;
        navigation_input = MakeCornerNavInput(
            now_ms,
            distance_m,
            yaw_unwrapped_deg + navigation_config.turn_brake_angle_deg,
            yaw_unwrapped_deg + navigation_config.turn_brake_angle_deg);
        SetCornerNavLine(&navigation_input, 0u);
        navigation_input.gyro_z_dps = 50.0f;
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);

        now_ms += 20u;
        navigation_input = MakeCornerNavInput(
            now_ms,
            distance_m,
            yaw_unwrapped_deg + navigation_config.turn_angle_deg,
            yaw_unwrapped_deg + navigation_config.turn_angle_deg);
        navigation_input.gyro_z_dps = 0.0f;
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.state == E25_CORNER_NAV_REACQUIRE);

        now_ms += 10u;
        navigation_input.now_ms = now_ms;
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.corner_completed_event == 0u);

        now_ms += navigation_config.reacquire_confirm_ms;
        navigation_input.now_ms = now_ms;
        E25CornerNav_Step(&navigation, &navigation_input);
        assert(navigation.output.state == E25_CORNER_NAV_TRACK);
        assert(navigation.output.corner_completed_event != 0u);

        mission_input = MakeInput(now_ms, distance_m);
        mission_input.corner_event =
            navigation.output.corner_completed_event;
        E25Mission_Step(&mission, &mission_input);
        assert(mission.output.total_vertices == corner + 1u);
        if (corner < 3u) {
            assert(mission.output.state == E25_MISSION_RUNNING);

            now_ms += 10u;
            assert(E25CornerDetector_Update(&detector,
                                            now_ms,
                                            distance_m,
                                            1u,
                                            0x08u) == 0u);
            navigation_input.now_ms = now_ms;
            E25CornerNav_Step(&navigation, &navigation_input);
            mission_input = MakeInput(now_ms, distance_m);
            mission_input.corner_event =
                navigation.output.corner_completed_event;
            E25Mission_Step(&mission, &mission_input);
            assert(mission.output.total_vertices == corner + 1u);

            now_ms += detector_config.release_ms;
            assert(E25CornerDetector_Update(&detector,
                                            now_ms,
                                            distance_m,
                                            1u,
                                            0x08u) == 0u);
            assert(detector.armed != 0u);
        }
        yaw_unwrapped_deg += navigation_config.turn_angle_deg;
    }

    assert(detector.event_count == 4u);
    assert(mission.output.state == E25_MISSION_STOPPING);
    assert(mission.output.completed_laps == 1u);
    assert(mission.output.vertex_in_lap == 0u);
    assert(mission.output.stop_event != 0u);
    assert(mission.output.drive_enabled == 0u);

    e25_mission_input_t stopped = MakeInput(now_ms + 10u, distance_m);
    stopped.vehicle_stopped = 1u;
    E25Mission_Step(&mission, &stopped);
    stopped.now_ms += mission_config.stopped_confirm_ms;
    E25Mission_Step(&mission, &stopped);
    assert(mission.output.state == E25_MISSION_FINISHED);
    assert(mission.output.finish_event != 0u);
}

static e25_speed_planner_config_t MakeSpeedPlannerConfig(void)
{
    const e25_speed_planner_config_t config = {
        .nominal_marker_distance_m = 0.96f,
        .marker_distance_min_m = 0.85f,
        .marker_distance_max_m = 1.08f,
        .marker_distance_alpha = 0.20f,
        .braking_margin_m = 0.16f,
        .entry_speed_mps = 0.26f,
        .max_accel_mps2 = 1.20f,
        .max_decel_mps2 = 0.90f,
        .max_jerk_mps3 = 4.00f,
        .speed_response_s = 0.18f,
        .measured_speed_blend = 0.25f,
    };
    return config;
}

static void TestSpeedPlannerBoundsAccelerationAndJerk(void)
{
    const e25_speed_planner_config_t config = MakeSpeedPlannerConfig();
    e25_speed_planner_t planner;
    float distance_m = 0.0f;
    float previous_acceleration = 0.0f;

    E25SpeedPlanner_Init(&planner, &config);
    E25SpeedPlanner_Reset(&planner, 0.0f);
    for (unsigned sample = 0u; sample < 100u; ++sample) {
        const float speed = E25SpeedPlanner_Update(
            &planner, 0u, distance_m, 0.75f,
            planner.output.speed_mps, 0.02f);
        const float acceleration_delta =
            planner.output.acceleration_mps2 - previous_acceleration;

        assert(speed >= 0.0f);
        assert(speed <= 0.75001f);
        assert(planner.output.acceleration_mps2 <= 1.20001f);
        assert(planner.output.acceleration_mps2 >= -0.90001f);
        assert(fabsf(acceleration_delta) <= 0.08001f);
        assert(fabsf(planner.output.jerk_mps3) <= 4.0001f);
        previous_acceleration = planner.output.acceleration_mps2;
        distance_m += speed * 0.02f;
    }
}

static void TestSpeedPlannerReachesEntryBandWithoutUndershoot(void)
{
    const e25_speed_planner_config_t config = MakeSpeedPlannerConfig();
    e25_speed_planner_t planner;
    float distance_m = 0.0f;
    uint8_t reached_entry_speed = 0u;

    E25SpeedPlanner_Init(&planner, &config);
    E25SpeedPlanner_Reset(&planner, 0.0f);
    for (unsigned sample = 0u; sample < 500u && distance_m < 0.96f;
         ++sample) {
        const float measured_speed = planner.output.speed_mps * 0.98f;
        const float speed = E25SpeedPlanner_Update(
            &planner, 0u, distance_m, 0.75f,
            measured_speed, 0.02f);

        if (speed >= config.entry_speed_mps) {
            reached_entry_speed = 1u;
        }
        if (reached_entry_speed != 0u) {
            assert(speed >= config.entry_speed_mps - 1e-5f);
        }
        distance_m += speed * 0.02f;
    }
    assert(distance_m >= 0.92f);
    assert(planner.output.braking_active != 0u);
    assert(planner.output.speed_mps >= 0.26f - 1e-4f);
    assert(planner.output.speed_mps <= 0.30f);
}

static void TestSpeedPlannerLearnsBoundedPerSegmentDistance(void)
{
    const e25_speed_planner_config_t config = MakeSpeedPlannerConfig();
    e25_speed_planner_t planner;

    E25SpeedPlanner_Init(&planner, &config);
    E25SpeedPlanner_NoteMarker(&planner, 2u, 1.04f);
    assert(fabsf(planner.marker_distance_m[2] - 0.976f) < 1e-5f);
    E25SpeedPlanner_NoteMarker(&planner, 2u, 2.0f);
    assert(fabsf(planner.marker_distance_m[2] - 0.9968f) < 1e-4f);
    assert(fabsf(planner.marker_distance_m[1] - 0.96f) < 1e-5f);

    E25SpeedPlanner_Reset(&planner, 0.12f);
    assert(E25SpeedPlanner_Update(&planner,
                                  0u,
                                  0.90f,
                                  0.12f,
                                  0.12f,
                                  0.02f) <= 0.12001f);
}

static void TestSpeedPlannerFourSideComfortEnvelope(void)
{
    const e25_speed_planner_config_t config = MakeSpeedPlannerConfig();
    const float marker_distance_m[4] = {0.90f, 1.04f, 0.94f, 1.01f};
    const float dt_s = 0.02f;
    const float representative_turn_time_s = 0.81f;
    e25_speed_planner_t planner;
    float estimated_lap_time_s = 0.0f;

    E25SpeedPlanner_Init(&planner, &config);
    E25SpeedPlanner_Reset(&planner, 0.0f);
    for (uint8_t segment = 0u;
         segment < E25_SPEED_PLANNER_SEGMENT_COUNT;
         ++segment) {
        float distance_m = 0.0f;
        float previous_speed_mps = planner.output.speed_mps;
        float previous_acceleration_mps2 =
            planner.output.acceleration_mps2;
        unsigned samples = 0u;

        while ((distance_m < marker_distance_m[segment]) &&
               (samples < 250u)) {
            const float speed_mps = E25SpeedPlanner_Update(
                &planner,
                segment,
                distance_m,
                0.75f,
                planner.output.speed_mps,
                dt_s);

            assert(speed_mps >= 0.0f);
            assert(speed_mps <= 0.75001f);
            assert(fabsf(speed_mps - previous_speed_mps) <=
                   config.max_accel_mps2 * dt_s + 1e-5f);
            assert(planner.output.acceleration_mps2 <=
                   config.max_accel_mps2 + 1e-5f);
            assert(planner.output.acceleration_mps2 >=
                   -config.max_decel_mps2 - 1e-5f);
            assert(fabsf(planner.output.acceleration_mps2 -
                         previous_acceleration_mps2) <=
                   config.max_jerk_mps3 * dt_s + 1e-5f);

            previous_speed_mps = speed_mps;
            previous_acceleration_mps2 =
                planner.output.acceleration_mps2;
            distance_m += speed_mps * dt_s;
            estimated_lap_time_s += dt_s;
            ++samples;
        }

        assert(distance_m >= marker_distance_m[segment]);
        assert(planner.output.speed_mps >=
               config.entry_speed_mps - 1e-4f);
        assert(planner.output.speed_mps <= 0.32f);
        E25SpeedPlanner_NoteMarker(&planner,
                                   segment,
                                   marker_distance_m[segment]);

        estimated_lap_time_s += representative_turn_time_s;
        E25SpeedPlanner_Sync(&planner, 0.18f);
    }

    /* The host-only estimate excludes line-controller corrections, but keeps
     * the selected comfort limits inside the requested 10--12 second band. */
    assert(estimated_lap_time_s >= 10.0f);
    assert(estimated_lap_time_s <= 12.0f);
}

static void TestSpeedPlannerBrakesEarlyAfterLongCornerPath(void)
{
    const e25_speed_planner_config_t config = MakeSpeedPlannerConfig();
    const float dt_s = 0.02f;
    e25_speed_planner_t planner;
    float distance_m = 0.40f;
    float maximum_speed_mps = 0.0f;

    E25SpeedPlanner_Init(&planner, &config);
    E25SpeedPlanner_Sync(&planner, 0.18f);

    for (unsigned sample = 0u;
         (sample < 200u) && (distance_m < 0.96f);
         ++sample) {
        const float speed_mps = E25SpeedPlanner_Update(
            &planner,
            1u,
            distance_m,
            0.75f,
            planner.output.speed_mps,
            dt_s);

        if (speed_mps > maximum_speed_mps) {
            maximum_speed_mps = speed_mps;
        }
        distance_m += speed_mps * dt_s;
    }

    assert(distance_m >= 0.96f);
    assert(maximum_speed_mps < 0.58f);
    assert(planner.output.braking_active != 0u);
    assert(planner.output.speed_mps >= config.entry_speed_mps - 1e-5f);
    assert(planner.output.speed_mps <= 0.30f);
}

static void TestSpeedPlannerUsesFasterMeasuredSpeedForBraking(void)
{
    const e25_speed_planner_config_t config = MakeSpeedPlannerConfig();
    e25_speed_planner_t planner;

    E25SpeedPlanner_Init(&planner, &config);
    E25SpeedPlanner_Sync(&planner, 0.50f);
    planner.output.acceleration_mps2 = config.max_accel_mps2;

    (void)E25SpeedPlanner_Update(&planner,
                                2u,
                                0.55f,
                                0.75f,
                                0.70f,
                                0.02f);

    assert(planner.output.braking_active != 0u);
    assert(fabsf(planner.output.speed_limit_mps -
                 config.entry_speed_mps) < 1e-5f);
    assert(planner.output.acceleration_mps2 < config.max_accel_mps2);
}

static void TestRollingEntryPreservesLinearSpeedContinuity(void)
{
    const e25_corner_nav_config_t config = MakeRollingCornerNavConfig();
    e25_corner_nav_t navigation;
    e25_corner_nav_input_t input =
        MakeCornerNavInput(0u, 0.0f, 0.0f, 0.0f);

    E25CornerNav_Init(&navigation, &config);
    input.linear_speed_mps = 0.28f;
    input.corner_trigger = 1u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_ADVANCE);
    assert(fabsf(navigation.output.linear_speed_mps - 0.28f) < 1e-5f);

    input.corner_trigger = 0u;
    input.now_ms = config.rolling_entry_ramp_ms / 2u;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.linear_speed_mps < 0.28f);
    assert(navigation.output.linear_speed_mps >
           config.rolling_turn_speed_mps);

    input.now_ms = config.rolling_entry_ramp_ms;
    E25CornerNav_Step(&navigation, &input);
    assert(navigation.output.state == E25_CORNER_NAV_TURN_LEFT);
    assert(fabsf(navigation.output.linear_speed_mps -
                 config.rolling_turn_speed_mps) < 1e-5f);
}

int main(void)
{
    TestOneToFiveLapsAndSingleFinish();
    TestLineLossStopsImmediatelyThenLatches();
    TestLineLossIsScopedToTracking();
    TestFaultsRequireExplicitReset();
    TestTimeWrapAndRuntimeTimeout();
    TestCornerDebounceAndSeparation();
    TestCornerSearchWindowAccumulatesMarkerWithoutBlindFallback();
    TestCornerSearchAcceptsOnlyContiguousFiveSensorMarker();
    TestCornerNavigationHappyPathAcrossYawWrap();
    TestRollingCornerNavigationKeepsBothWheelsForward();
    TestRollingCornerUsesTwoStageReacquireGate();
    TestRollingCornerDelegatesBiasedLineRecovery();
    TestRollingCornerNavigationRejectsUnsafeGeometry();
    TestRollingCornerUsesModerateBrakingFromPhysicalTrace();
    TestRollingCornerAllowsPredictiveBrakingBeforeMinimumAngle();
    TestRollingCornerRequiresCentralAdjacentPair();
    TestCornerNavigationFaultsStopTheManeuver();
    TestCornerNavigationUsesPreviewAndFusedDeceleration();
    TestThirdRunTraceWouldDecelerateBeforeOut4();
    TestFourthRunTraceUsesForwardCreepInsteadOfStalling();
    TestFifthRunTraceCapturesPoseBeforeGyroSettles();
    TestCornerNavigationRejectsEarlyCenteredLine();
    TestCornerNavigationHandsOffStableCentralNeighbor();
    TestFourCornerPipelineRearmsAndFinishes();
    TestSpeedPlannerBoundsAccelerationAndJerk();
    TestSpeedPlannerReachesEntryBandWithoutUndershoot();
    TestSpeedPlannerLearnsBoundedPerSegmentDistance();
    TestSpeedPlannerFourSideComfortEnvelope();
    TestSpeedPlannerBrakesEarlyAfterLongCornerPath();
    TestSpeedPlannerUsesFasterMeasuredSpeedForBraking();
    TestRollingEntryPreservesLinearSpeedContinuity();
    puts("E25 mission tests passed");
    return 0;
}
