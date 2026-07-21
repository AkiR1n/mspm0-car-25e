#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "car_diag_telemetry.h"
#include "e25_diag_protocol.h"

static uint16_t ReadU16(const uint8_t *source)
{
    return (uint16_t)((uint16_t)source[0] |
                      ((uint16_t)source[1] << 8u));
}

static uint32_t ReadU32(const uint8_t *source)
{
    return (uint32_t)source[0] |
           ((uint32_t)source[1] << 8u) |
           ((uint32_t)source[2] << 16u) |
           ((uint32_t)source[3] << 24u);
}

static int64_t ReadI64(const uint8_t *source)
{
    uint64_t bits = 0u;
    int64_t value;

    for (uint8_t index = 0u; index < 8u; ++index) {
        bits |= (uint64_t)source[index] << (8u * index);
    }
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static float ReadFloat(const uint8_t *source)
{
    const uint32_t bits = (uint32_t)source[0] |
                          ((uint32_t)source[1] << 8u) |
                          ((uint32_t)source[2] << 16u) |
                          ((uint32_t)source[3] << 24u);
    float value;

    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void TestCrcAndCobsRoundTrip(void)
{
    const uint8_t known[] = "123456789";
    const uint8_t payload[] = {0u, 1u, 2u, 0u, 3u, 4u, 0u};
    uint8_t frame[E25_DIAG_MAX_ENCODED_FRAME];
    e25_diag_message_t decoded;
    const size_t length =
        E25Diag_EncodeFrame(E25_DIAG_DEVICE_CAR,
                            E25_DIAG_MESSAGE_CAR_TELEMETRY,
                            0x1234u,
                            0x89ABCDEFu,
                            payload,
                            sizeof(payload),
                            frame,
                            sizeof(frame));

    assert(E25Diag_Crc16(known, sizeof(known) - 1u) == 0x29B1u);
    assert(length > sizeof(payload));
    assert(frame[0] == 0u);
    assert(frame[length - 1u] == 0u);
    assert(E25Diag_DecodeFrame(frame, length, &decoded) != 0u);
    assert(decoded.device == E25_DIAG_DEVICE_CAR);
    assert(decoded.message_type == E25_DIAG_MESSAGE_CAR_TELEMETRY);
    assert(decoded.sequence == 0x1234u);
    assert(decoded.timestamp_ms == 0x89ABCDEFu);
    assert(decoded.payload_length == sizeof(payload));
    assert(memcmp(decoded.payload, payload, sizeof(payload)) == 0);

    frame[length - 2u] ^= 0x01u;
    assert(E25Diag_DecodeFrame(frame, length, &decoded) == 0u);
}

static void TestCarTelemetryLayout(void)
{
    app_state_snapshot_t state;
    uint8_t payload[CAR_DIAG_TELEMETRY_PAYLOAD_SIZE];
    uint8_t frame[E25_DIAG_MAX_ENCODED_FRAME];

    memset(&state, 0, sizeof(state));
    state.active_mode = APP_MODE_E25;
    state.estop_latched = 1u;
    state.command.enabled = 1u;
    state.command.type = CHASSIS_COMMAND_TWIST;
    state.sensors.line_detected = 1u;
    state.sensors.line_bits = 0x55u;
    state.sensors.line_position = -30;
    state.sensors.left_count = -1234567890123LL;
    state.sensors.right_count = 1234567890123LL;
    state.imu.ready = 1u;
    state.imu.yaw_deg = 12.5f;
    state.e25.state = E25_MISSION_RUNNING;
    state.e25.fault = E25_FAULT_NONE;
    state.e25.target_laps = 5u;
    state.e25.completed_laps = 2u;
    state.e25.phase = 0.625f;
    state.e25_navigation.state = E25_CORNER_NAV_TURN_LEFT;
    state.e25_navigation.fault = E25_CORNER_NAV_FAULT_WRONG_DIRECTION;
    state.e25_navigation.reacquire_gate_flags = 0x3Fu;
    state.e25_navigation.reacquire_line_evidence_ms = 40u;
    state.e25_navigation.reacquire_gyro_evidence_ms = 20u;
    state.imu.pitch_deg = 2.5f;
    state.imu.gyro_y_dps = -4.0f;
    state.imu.accel_x_mps2 = -0.8f;
    state.e25_speed_planner.speed_limit_mps = 0.31f;
    state.e25_speed_planner.acceleration_mps2 = -0.9f;
    state.e25_speed_planner.jerk_mps3 = 4.0f;
    state.e25_speed_planner.remaining_distance_m = 0.12f;
    state.e25_speed_planner.expected_marker_distance_m = 0.96f;
    state.control.left_measured_mps = 0.12f;
    state.tuning.line_kp = 0.6f;
    state.tuning.line_ki = 0.01f;
    state.tuning.line_kd = 0.002f;
    state.tuning.line_max_w_radps = 0.8f;
    state.tuning.line_gyro_damping = 0.55f;
    state.tuning.line_heading_kp = 0.8f;
    state.tuning.line_sensor_pitch_mm = 10.0f;
    state.tuning.line_lookahead_m = 0.09f;
    state.tuning.line_max_heading_deg = 14.0f;
    state.tuning.right_forward_scale = 0.975f;
    state.tuning.e25_cruise_speed_mps = 0.12f;
    state.tuning.e25_turn_speed_mps = 0.20f;
    state.tuning.e25_turn_radius_m = 0.075f;
    state.tuning.e25_exit_speed_mps = 0.12f;
    state.tuning.e25_entry_speed_mps = 0.26f;
    state.tuning.e25_comfort_decel_mps2 = 0.90f;
    state.tuning.e25_max_jerk_mps3 = 4.0f;
    state.tuning.e25_marker_distance_m = 0.96f;
    state.tuning.e25_braking_margin_m = 0.16f;
    state.tuning.revision = 42u;
    state.lateral.front_offset_m = 0.025f;
    state.lateral.compensated_offset_m = 0.012f;
    state.lateral.segment_yaw_deg = 90.0f;
    state.lateral.heading_offset_deg = 7.5f;
    state.lateral.target_yaw_deg = 97.5f;
    state.lateral.yaw_error_deg = 3.25f;
    state.lateral.yaw_rate_target_dps = 26.0f;
    state.lateral.yaw_rate_error_dps = 4.5f;
    state.lateral.line_confidence = 0.8f;
    state.lateral.command_w_radps = 0.42f;

    assert(CarDiagTelemetry_Encode(&state, payload, sizeof(payload)) ==
           CAR_DIAG_TELEMETRY_PAYLOAD_SIZE);
    assert(payload[0] == APP_MODE_E25);
    assert(payload[1] == 1u);
    assert(payload[6] == 0x55u);
    assert(payload[9] == 5u);
    assert(payload[13] ==
           (uint8_t)(E25_CORNER_NAV_TURN_LEFT |
                     (E25_CORNER_NAV_FAULT_WRONG_DIRECTION << 4u)));
    assert(ReadU16(&payload[14]) == (uint16_t)-30);
    assert(ReadI64(&payload[36]) == -1234567890123LL);
    assert(ReadI64(&payload[44]) == 1234567890123LL);
    assert(fabsf(ReadFloat(&payload[64]) - 0.12f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[84]) - 12.5f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[92]) - 0.625f) < 1e-6f);
    assert(ReadU32(&payload[100]) == 42u);
    assert(fabsf(ReadFloat(&payload[104]) - 0.025f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[108]) - 0.012f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[112]) - 90.0f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[116]) - 7.5f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[120]) - 97.5f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[124]) - 3.25f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[128]) - 26.0f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[132]) - 4.5f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[136]) - 0.8f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[140]) - 0.42f) < 1e-6f);
    assert(payload[144] == 0x3Fu);
    assert(ReadU16(&payload[145]) == 40u);
    assert(ReadU16(&payload[147]) == 20u);
    assert(fabsf(ReadFloat(&payload[149]) - 2.5f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[153]) + 4.0f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[157]) + 0.8f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[161]) - 0.31f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[165]) + 0.9f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[169]) - 4.0f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[173]) - 0.12f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[177]) - 0.96f) < 1e-6f);
    assert(E25Diag_EncodeFrame(E25_DIAG_DEVICE_CAR,
                               E25_DIAG_MESSAGE_CAR_TELEMETRY,
                               1u,
                               2u,
                               payload,
                               sizeof(payload),
                               frame,
                               sizeof(frame)) <= 240u);
}

static void TestTrajectoryTuningLayout(void)
{
    car_tuning_t tuning = {0};
    uint8_t payload[CAR_DIAG_TRAJECTORY_TUNING_PAYLOAD_SIZE];

    tuning.revision = 42u;
    tuning.line_kp = 0.6f;
    tuning.line_ki = 0.01f;
    tuning.line_kd = 0.002f;
    tuning.line_max_w_radps = 0.8f;
    tuning.line_gyro_damping = 0.55f;
    tuning.line_heading_kp = 0.8f;
    tuning.line_sensor_pitch_mm = 10.0f;
    tuning.line_lookahead_m = 0.09f;
    tuning.line_max_heading_deg = 14.0f;
    tuning.right_forward_scale = 0.975f;
    tuning.e25_cruise_speed_mps = 0.75f;
    tuning.e25_turn_speed_mps = 0.28f;
    tuning.e25_turn_radius_m = 0.070f;
    tuning.e25_exit_speed_mps = 0.45f;
    tuning.e25_entry_speed_mps = 0.26f;
    tuning.e25_comfort_decel_mps2 = 0.90f;
    tuning.e25_max_jerk_mps3 = 4.0f;
    tuning.e25_marker_distance_m = 0.96f;
    tuning.e25_braking_margin_m = 0.16f;

    assert(CarDiagTrajectoryTuning_Encode(
               &tuning, payload, sizeof(payload)) ==
           CAR_DIAG_TRAJECTORY_TUNING_PAYLOAD_SIZE);
    assert(ReadU32(&payload[0]) == 42u);
    assert(fabsf(ReadFloat(&payload[4]) - 0.6f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[20]) - 0.55f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[40]) - 0.975f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[44]) - 0.75f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[48]) - 0.28f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[52]) - 0.070f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[56]) - 0.45f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[60]) - 0.26f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[64]) - 0.90f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[68]) - 4.0f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[72]) - 0.96f) < 1e-6f);
    assert(fabsf(ReadFloat(&payload[76]) - 0.16f) < 1e-6f);
}

int main(void)
{
    TestCrcAndCobsRoundTrip();
    TestCarTelemetryLayout();
    TestTrajectoryTuningLayout();
    puts("diagnostic protocol tests passed");
    return 0;
}
