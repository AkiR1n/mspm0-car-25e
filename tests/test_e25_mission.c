#include <assert.h>
#include <stdio.h>

#include "e25_corner_detector.h"
#include "e25_mission.h"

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
        .imu_healthy = 1u,
        .supervisor_link_healthy = 1u,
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
        .min_active_sensors = 4u,
        .confirm_ms = 10u,
        .release_ms = 10u,
        .initial_guard_ms = 20u,
        .min_event_interval_ms = 100u,
        .initial_guard_distance_m = 0.10f,
        .min_event_distance_m = 0.20f,
    };
    e25_corner_detector_t detector;

    E25CornerDetector_Init(&detector, &config, 0u, 0.0f);
    assert(E25CornerDetector_Update(&detector, 25u, 0.15f, 1u, 0x0Fu) == 0u);
    assert(E25CornerDetector_Update(&detector, 36u, 0.15f, 1u, 0x0Fu) != 0u);
    assert(E25CornerDetector_Update(&detector, 50u, 0.16f, 1u, 0x0Fu) == 0u);
    assert(E25CornerDetector_Update(&detector, 60u, 0.17f, 1u, 0x01u) == 0u);
    assert(E25CornerDetector_Update(&detector, 71u, 0.18f, 1u, 0x01u) == 0u);
    assert(E25CornerDetector_Update(&detector, 200u, 0.40f, 1u, 0x0Fu) == 0u);
    assert(E25CornerDetector_Update(&detector, 211u, 0.40f, 1u, 0x0Fu) != 0u);
    assert(detector.event_count == 2u);
}

int main(void)
{
    TestOneToFiveLapsAndSingleFinish();
    TestLineLossStopsImmediatelyThenLatches();
    TestFaultsRequireExplicitReset();
    TestTimeWrapAndRuntimeTimeout();
    TestCornerDebounceAndSeparation();
    puts("E25 mission tests passed");
    return 0;
}
