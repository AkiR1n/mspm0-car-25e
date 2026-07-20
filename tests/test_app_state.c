#include <assert.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "app_state.h"

TickType_t g_test_tick_count;

static void TestEstopClearDiscardsQueuedMode(void) {
    app_request_t request;
    app_state_snapshot_t state;

    AppState_Init();
    AppState_SetModeRequest(APP_MODE_LINE_FOLLOW);
    AppState_SetEstop(1u);

    AppState_GetRequest(&request);
    assert(request.requested_mode == APP_MODE_ESTOP);

    /* Console commands may update the pending request while ESTOP is latched. */
    g_test_tick_count = 123u;
    AppState_SetManualWheels(0.15f, 0.15f);
    AppState_SetModeRequest(APP_MODE_MANUAL);
    AppState_SetEstop(0u);

    AppState_GetRequest(&request);
    assert(request.requested_mode == APP_MODE_IDLE);
    AppState_GetSnapshot(&state);
    assert(state.estop_latched == 0u);
}

static void TestEstopRejectsQueuedE25Start(void) {
    app_request_t before;
    app_request_t after;

    AppState_Init();
    AppState_GetRequest(&before);
    AppState_SetEstop(1u);
    AppState_RequestE25Start();
    AppState_GetRequest(&after);
    assert(after.e25_start_sequence == before.e25_start_sequence);

    AppState_SetEstop(0u);
    AppState_RequestE25Start();
    AppState_GetRequest(&after);
    assert(after.e25_start_sequence == before.e25_start_sequence + 1u);
}

static void TestLineSpeedRequest(void) {
    app_request_t request;

    AppState_Init();
    AppState_SetLineSpeed(0.05f);
    AppState_GetRequest(&request);
    assert(request.line_speed_mps == 0.05f);
}

static void TestTuningRequestAndPublish(void) {
    car_tuning_t tuning = {
        .line_kp = 0.4f,
        .line_ki = 0.0f,
        .line_kd = 0.002f,
        .line_max_w_radps = 0.8f,
        .line_gyro_damping = 0.55f,
        .line_heading_kp = 0.8f,
        .line_sensor_pitch_mm = 10.0f,
        .line_lookahead_m = 0.09f,
        .line_max_heading_deg = 14.0f,
        .right_forward_scale = 0.975f,
        .e25_cruise_speed_mps = 0.12f,
        .e25_turn_speed_mps = 0.20f,
        .e25_turn_radius_m = 0.075f,
        .e25_exit_speed_mps = 0.12f,
        .e25_entry_speed_mps = 0.26f,
        .e25_comfort_decel_mps2 = 0.90f,
        .e25_max_jerk_mps3 = 4.0f,
        .e25_marker_distance_m = 0.96f,
        .e25_braking_margin_m = 0.16f,
    };
    app_request_t request;
    app_state_snapshot_t state;

    AppState_Init();
    assert(AppState_RequestTuning(&tuning) == 1u);
    AppState_GetRequest(&request);
    assert(request.tuning.revision == 1u);
    assert(request.tuning.line_kp == 0.4f);
    tuning.line_kp = 0.6f;
    assert(AppState_RequestTuning(&tuning) == 2u);
    AppState_GetRequest(&request);
    AppState_PublishTuning(&request.tuning);
    AppState_GetSnapshot(&state);
    assert(state.tuning.revision == 2u);
    assert(state.tuning.line_kp == 0.6f);

    tuning.line_kp = 4.0f;
    assert(AppState_RequestTuning(&tuning) == 0u);
    AppState_GetRequest(&request);
    assert(request.tuning.revision == 2u);

    AppState_SetActiveMode(APP_MODE_IDLE);
    assert(AppState_IsTuningAllowed() == 1u);
    state.sensors.left_speed_mps = 0.01f;
    AppState_PublishSensors(&state.sensors);
    assert(AppState_IsTuningAllowed() == 0u);
    AppState_GetTuning(&tuning, &request.tuning);
    assert(tuning.revision == 2u);
    assert(request.tuning.revision == 2u);
}

int main(void) {
    TestEstopClearDiscardsQueuedMode();
    TestEstopRejectsQueuedE25Start();
    TestLineSpeedRequest();
    TestTuningRequestAndPublish();
    puts("app state tests passed");
    return 0;
}
