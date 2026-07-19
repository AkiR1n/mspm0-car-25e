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

int main(void) {
    TestEstopClearDiscardsQueuedMode();
    TestEstopRejectsQueuedE25Start();
    TestLineSpeedRequest();
    puts("app state tests passed");
    return 0;
}
