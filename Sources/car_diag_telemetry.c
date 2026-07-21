#include "car_diag_telemetry.h"

#include <string.h>

#include "e25_diag_protocol.h"

_Static_assert(sizeof(float) == 4u, "diagnostic protocol requires float32");
_Static_assert(sizeof(int64_t) == 8u, "diagnostic protocol requires int64");
_Static_assert(CAR_DIAG_TELEMETRY_PAYLOAD_SIZE <= E25_DIAG_MAX_PAYLOAD,
               "car telemetry exceeds diagnostic payload capacity");
/* The wireless DAPLink transports at most 240 UART bytes atomically. */
_Static_assert(CAR_DIAG_TELEMETRY_PAYLOAD_SIZE + 17u <= 240u,
               "car telemetry must fit one wireless DAPLink packet");

static void WriteU16(uint8_t *target, uint16_t value)
{
    target[0] = (uint8_t)(value & 0xFFu);
    target[1] = (uint8_t)(value >> 8u);
}

static void WriteU32(uint8_t *target, uint32_t value)
{
    target[0] = (uint8_t)(value & 0xFFu);
    target[1] = (uint8_t)((value >> 8u) & 0xFFu);
    target[2] = (uint8_t)((value >> 16u) & 0xFFu);
    target[3] = (uint8_t)(value >> 24u);
}

static void WriteI64(uint8_t *target, int64_t value)
{
    uint64_t bits;

    memcpy(&bits, &value, sizeof(bits));
    for (uint8_t index = 0u; index < 8u; ++index) {
        target[index] = (uint8_t)(bits >> (8u * index));
    }
}

static void WriteFloat(uint8_t *target, float value)
{
    uint32_t bits;

    memcpy(&bits, &value, sizeof(bits));
    WriteU32(target, bits);
}

size_t CarDiagTelemetry_Encode(const app_state_snapshot_t *state,
                               uint8_t *payload,
                               size_t payload_capacity)
{
    if ((state == NULL) || (payload == NULL) ||
        (payload_capacity < CAR_DIAG_TELEMETRY_PAYLOAD_SIZE)) {
        return 0u;
    }

    memset(payload, 0, CAR_DIAG_TELEMETRY_PAYLOAD_SIZE);
    payload[0] = (uint8_t)state->active_mode;
    payload[1] = state->estop_latched;
    payload[2] = state->command.enabled;
    payload[3] = (uint8_t)state->command.type;
    payload[4] = state->imu.ready;
    payload[5] = state->sensors.line_detected;
    payload[6] = state->sensors.line_bits;
    payload[7] = (uint8_t)state->e25.state;
    payload[8] = (uint8_t)state->e25.fault;
    payload[9] = state->e25.target_laps;
    payload[10] = state->e25.completed_laps;
    payload[11] = state->e25.vertex_in_lap;
    payload[12] = state->sensors.button_mask;
    payload[13] =
        (uint8_t)(((uint8_t)state->e25_navigation.state & 0x0Fu) |
                  (((uint8_t)state->e25_navigation.fault & 0x0Fu) << 4u));
    WriteU16(&payload[14], (uint16_t)state->sensors.line_position);
    WriteU32(&payload[16], state->uptime_ms);
    WriteU32(&payload[20], state->imu.fault_flags);
    WriteU32(&payload[24], state->e25.elapsed_ms);
    WriteU32(&payload[28], state->e25.total_vertices);
    WriteU32(&payload[32], state->control_stop_count);
    WriteI64(&payload[36], state->sensors.left_count);
    WriteI64(&payload[44], state->sensors.right_count);
    WriteFloat(&payload[52], state->command.v_mps);
    WriteFloat(&payload[56], state->command.w_radps);
    WriteFloat(&payload[60], state->control.left_target_mps);
    WriteFloat(&payload[64], state->control.left_measured_mps);
    WriteFloat(&payload[68], state->control.right_target_mps);
    WriteFloat(&payload[72], state->control.right_measured_mps);
    WriteFloat(&payload[76], state->control.left_motor_duty);
    WriteFloat(&payload[80], state->control.right_motor_duty);
    WriteFloat(&payload[84], state->imu.yaw_deg);
    WriteFloat(&payload[88], state->imu.gyro_z_dps);
    WriteFloat(&payload[92], state->e25.phase);
    WriteFloat(&payload[96], state->e25.requested_speed_mps);
    WriteU32(&payload[100], state->tuning.revision);
    WriteFloat(&payload[104], state->lateral.front_offset_m);
    WriteFloat(&payload[108], state->lateral.compensated_offset_m);
    WriteFloat(&payload[112], state->lateral.segment_yaw_deg);
    WriteFloat(&payload[116], state->lateral.heading_offset_deg);
    WriteFloat(&payload[120], state->lateral.target_yaw_deg);
    WriteFloat(&payload[124], state->lateral.yaw_error_deg);
    WriteFloat(&payload[128], state->lateral.yaw_rate_target_dps);
    WriteFloat(&payload[132], state->lateral.yaw_rate_error_dps);
    WriteFloat(&payload[136], state->lateral.line_confidence);
    WriteFloat(&payload[140], state->lateral.command_w_radps);
    payload[144] = state->e25_navigation.reacquire_gate_flags;
    WriteU16(&payload[145],
             state->e25_navigation.reacquire_line_evidence_ms);
    WriteU16(&payload[147],
             state->e25_navigation.reacquire_gyro_evidence_ms);
    WriteFloat(&payload[149], state->imu.pitch_deg);
    WriteFloat(&payload[153], state->imu.gyro_y_dps);
    WriteFloat(&payload[157], state->imu.accel_x_mps2);
    WriteFloat(&payload[161],
               state->e25_speed_planner.speed_limit_mps);
    WriteFloat(&payload[165],
               state->e25_speed_planner.acceleration_mps2);
    WriteFloat(&payload[169], state->e25_speed_planner.jerk_mps3);
    WriteFloat(&payload[173],
               state->e25_speed_planner.remaining_distance_m);
    WriteFloat(&payload[177],
               state->e25_speed_planner.expected_marker_distance_m);
    return CAR_DIAG_TELEMETRY_PAYLOAD_SIZE;
}

size_t CarDiagTrajectoryTuning_Encode(const car_tuning_t *tuning,
                                      uint8_t *payload,
                                      size_t payload_capacity)
{
    if ((tuning == NULL) || (payload == NULL) ||
        (payload_capacity < CAR_DIAG_TRAJECTORY_TUNING_PAYLOAD_SIZE)) {
        return 0u;
    }

    WriteU32(&payload[0], tuning->revision);
    WriteFloat(&payload[4], tuning->line_kp);
    WriteFloat(&payload[8], tuning->line_ki);
    WriteFloat(&payload[12], tuning->line_kd);
    WriteFloat(&payload[16], tuning->line_max_w_radps);
    WriteFloat(&payload[20], tuning->line_gyro_damping);
    WriteFloat(&payload[24], tuning->line_heading_kp);
    WriteFloat(&payload[28], tuning->line_sensor_pitch_mm);
    WriteFloat(&payload[32], tuning->line_lookahead_m);
    WriteFloat(&payload[36], tuning->line_max_heading_deg);
    WriteFloat(&payload[40], tuning->right_forward_scale);
    WriteFloat(&payload[44], tuning->e25_cruise_speed_mps);
    WriteFloat(&payload[48], tuning->e25_turn_speed_mps);
    WriteFloat(&payload[52], tuning->e25_turn_radius_m);
    WriteFloat(&payload[56], tuning->e25_exit_speed_mps);
    WriteFloat(&payload[60], tuning->e25_entry_speed_mps);
    WriteFloat(&payload[64], tuning->e25_comfort_decel_mps2);
    WriteFloat(&payload[68], tuning->e25_max_jerk_mps3);
    WriteFloat(&payload[72], tuning->e25_marker_distance_m);
    WriteFloat(&payload[76], tuning->e25_braking_margin_m);
    return CAR_DIAG_TRAJECTORY_TUNING_PAYLOAD_SIZE;
}
