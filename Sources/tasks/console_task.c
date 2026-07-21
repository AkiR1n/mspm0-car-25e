#include "console_task.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app_state.h"
#include "bmi088_drv.h"
#include "car_config.h"
#include "car_diag_telemetry.h"
#include "e25_diag_protocol.h"
#include "task.h"
#include "task_config.h"
#include "uart_console.h"
#include "wireless_uart.h"

#define COMMAND_LENGTH 96u
#define DIAG_MAX_STREAM_HZ 50u

typedef struct {
    char data[COMMAND_LENGTH];
    uint32_t length;
} command_buffer_t;

static uint8_t s_diag_stream_hz;
static uint16_t s_diag_sequence;
static uint32_t s_diag_last_ms;
static uint32_t s_diag_tuning_revision;

static void PrintTaskStackHighWater(const char *name)
{
    TaskHandle_t task = xTaskGetHandle(name);

    if (task != NULL) {
        const UBaseType_t free_words =
            uxTaskGetStackHighWaterMark(task);

        UartConsole_Printf(
            "stack name=%s free_words=%lu free_bytes=%lu\r\n",
            name,
            (unsigned long)free_words,
            (unsigned long)(free_words * sizeof(StackType_t)));
    }
}

/* newlib-nano does not format long long values in the text console. */
static void FormatSignedInt64(int64_t value, char *buffer, size_t capacity)
{
    char digits[20];
    size_t index = sizeof(digits);
    size_t length;
    uint64_t magnitude;
    int negative = (value < 0);

    if ((buffer == NULL) || (capacity == 0u)) {
        return;
    }

    if (negative) {
        magnitude = (uint64_t)(-(value + 1)) + 1u;
    } else {
        magnitude = (uint64_t)value;
    }

    do {
        digits[--index] = (char)('0' + (magnitude % 10u));
        magnitude /= 10u;
    } while (magnitude != 0u);

    length = sizeof(digits) - index;
    if (negative) {
        if (capacity <= length + 1u) {
            buffer[0] = '\0';
            return;
        }
        *buffer++ = '-';
        --capacity;
    } else if (capacity <= length) {
        buffer[0] = '\0';
        return;
    }

    memcpy(buffer, &digits[index], length);
    buffer[length] = '\0';
}

static int ParseFloat(const char *text, float *value)
{
    char *end;

    if ((text == NULL) || (value == NULL)) {
        return 0;
    }
    *value = strtof(text, &end);
    return ((*end == '\0') && (end != text)) ? 1 : 0;
}

static int ParseLaps(const char *text, uint8_t *laps)
{
    char *end;
    unsigned long value;

    if ((text == NULL) || (laps == NULL)) {
        return 0;
    }
    value = strtoul(text, &end, 10);
    if ((*end != '\0') || (end == text) || (value < 1u) || (value > 5u)) {
        return 0;
    }
    *laps = (uint8_t)value;
    return 1;
}

static int ParseDiagRate(const char *text, uint8_t *rate_hz)
{
    char *end;
    unsigned long value;

    if ((text == NULL) || (rate_hz == NULL)) {
        return 0;
    }
    value = strtoul(text, &end, 10);
    if ((*end != '\0') || (end == text) ||
        (value < 1u) || (value > DIAG_MAX_STREAM_HZ)) {
        return 0;
    }
    *rate_hz = (uint8_t)value;
    return 1;
}

static void SendDiagFrame(uint8_t message_type,
                          const uint8_t *payload,
                          uint16_t payload_length)
{
    uint8_t frame[E25_DIAG_MAX_ENCODED_FRAME];
    const uint32_t now_ms =
        (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    const size_t frame_length =
        E25Diag_EncodeFrame(E25_DIAG_DEVICE_CAR,
                            message_type,
                            ++s_diag_sequence,
                            now_ms,
                            payload,
                            payload_length,
                            frame,
                            sizeof(frame));

    if (frame_length != 0u) {
        UartConsole_Write(frame, (uint32_t)frame_length);
    }
}

static void SendDiagHello(void)
{
    uint8_t payload[8] = {
        E25_DIAG_VERSION,
        E25_DIAG_DEVICE_CAR,
        E25_DIAG_MESSAGE_CAR_TELEMETRY,
        DIAG_MAX_STREAM_HZ,
        (uint8_t)(CAR_DIAG_TELEMETRY_PAYLOAD_SIZE & 0xFFu),
        (uint8_t)(CAR_DIAG_TELEMETRY_PAYLOAD_SIZE >> 8u),
        0x03u,
        0u,
    };

    SendDiagFrame(E25_DIAG_MESSAGE_HELLO, payload, sizeof(payload));
}

static void SendCarTelemetry(void)
{
    app_state_snapshot_t state;
    uint8_t payload[CAR_DIAG_TELEMETRY_PAYLOAD_SIZE];
    size_t payload_length;

    AppState_GetSnapshot(&state);
    payload_length = CarDiagTelemetry_Encode(&state,
                                             payload,
                                             sizeof(payload));

    if (payload_length != 0u) {
        SendDiagFrame(E25_DIAG_MESSAGE_CAR_TELEMETRY,
                      payload,
                      (uint16_t)payload_length);
    }
}

static void SendCarTrajectoryTuning(void)
{
    car_tuning_t tuning;
    uint8_t payload[CAR_DIAG_TRAJECTORY_TUNING_PAYLOAD_SIZE];
    size_t payload_length;

    AppState_GetTuning(&tuning, NULL);
    payload_length = CarDiagTrajectoryTuning_Encode(
        &tuning, payload, sizeof(payload));
    if (payload_length != 0u) {
        SendDiagFrame(E25_DIAG_MESSAGE_CAR_TRAJECTORY_TUNING,
                      payload,
                      (uint16_t)payload_length);
        s_diag_tuning_revision = tuning.revision;
    }
}

static int ParsePair(const char *text, float *first, float *second)
{
    char copy[64];
    char *comma;

    if ((text == NULL) || (strlen(text) >= sizeof(copy))) {
        return 0;
    }
    strcpy(copy, text);
    comma = strchr(copy, ',');
    if (comma == NULL) {
        return 0;
    }
    *comma = '\0';
    return ParseFloat(copy, first) && ParseFloat(comma + 1, second);
}

static void PrintHelp(void)
{
    UartConsole_Printf(
        "commands: help status stop estop clear "
        "mode,idle|manual|line|yaw|e25 twist,v,w motor,left,right "
        "line,start,mps "
        "yaw,deg e25 e25,laps,N e25,arm e25,start[,N] e25,reset "
        "tune tune,set,FIELD,VALUE tune,defaults "
        "diag,hello diag,once diag,stream,Hz diag,off "
        "imu bmi088 encoder line buttons taskstat uartstat config\r\n");
}

static void PrintE25(void)
{
    app_state_snapshot_t state;

    AppState_GetSnapshot(&state);
    UartConsole_Printf(
        "e25 state=%s fault=%s target=%u laps=%u vertex=%u total=%lu "
        "phase=%.4f elapsed=%lu drive=%u speed=%.3f "
        "nav=%s nav_fault=%s turn=%.2f\r\n",
        E25Mission_StateName(state.e25.state),
        E25Mission_FaultName(state.e25.fault),
        (unsigned)state.e25.target_laps,
        (unsigned)state.e25.completed_laps,
        (unsigned)state.e25.vertex_in_lap,
        (unsigned long)state.e25.total_vertices,
        (double)state.e25.phase,
        (unsigned long)state.e25.elapsed_ms,
        (unsigned)state.e25.drive_enabled,
        (double)state.e25.requested_speed_mps,
        E25CornerNav_StateName(state.e25_navigation.state),
        E25CornerNav_FaultName(state.e25_navigation.fault),
        (double)state.e25_navigation.turn_progress_deg);
}

static void PrintTuning(void)
{
    car_tuning_t active;
    car_tuning_t requested;

    AppState_GetTuning(&active, &requested);
    UartConsole_Printf(
        "tune revision=%lu requested=%lu line_kp=%.6f line_ki=%.6f "
        "line_kd=%.6f line_max_w=%.6f line_gyro_damping=%.6f "
        "line_heading_kp=%.6f line_sensor_pitch_mm=%.6f "
        "line_lookahead=%.6f line_max_heading_deg=%.6f "
        "right_fwd_scale=%.6f "
        "e25_cruise=%.6f e25_turn_speed=%.6f "
        "e25_turn_radius=%.6f e25_exit_speed=%.6f "
        "e25_entry_speed=%.6f e25_comfort_decel=%.6f "
        "e25_max_jerk=%.6f e25_marker_distance=%.6f "
        "e25_braking_margin=%.6f volatile=1\r\n",
        (unsigned long)active.revision,
        (unsigned long)requested.revision,
        (double)active.line_kp,
        (double)active.line_ki,
        (double)active.line_kd,
        (double)active.line_max_w_radps,
        (double)active.line_gyro_damping,
        (double)active.line_heading_kp,
        (double)active.line_sensor_pitch_mm,
        (double)active.line_lookahead_m,
        (double)active.line_max_heading_deg,
        (double)active.right_forward_scale,
        (double)active.e25_cruise_speed_mps,
        (double)active.e25_turn_speed_mps,
        (double)active.e25_turn_radius_m,
        (double)active.e25_exit_speed_mps,
        (double)active.e25_entry_speed_mps,
        (double)active.e25_comfort_decel_mps2,
        (double)active.e25_max_jerk_mps3,
        (double)active.e25_marker_distance_m,
        (double)active.e25_braking_margin_m);
}

static void HandleTuningSet(const char *text)
{
    char copy[64];
    char *comma;
    car_tuning_field_t field;
    car_tuning_t tuning;
    float value;
    float minimum;
    float maximum;
    uint32_t revision;

    if ((text == NULL) || (strlen(text) >= sizeof(copy))) {
        UartConsole_Printf("error usage tune,set,FIELD,VALUE\r\n");
        return;
    }
    strcpy(copy, text);
    comma = strchr(copy, ',');
    if ((comma == NULL) || (ParseFloat(comma + 1, &value) == 0)) {
        UartConsole_Printf("error usage tune,set,FIELD,VALUE\r\n");
        return;
    }
    *comma = '\0';
    if (CarTuning_FieldFromName(copy, &field) == 0u) {
        UartConsole_Printf(
            "error tune field line_kp|line_ki|line_kd|line_max_w|"
            "line_gyro_damping|line_heading_kp|line_sensor_pitch_mm|"
            "line_lookahead|line_max_heading_deg|right_fwd_scale|"
            "e25_cruise|e25_turn_speed|e25_turn_radius|"
            "e25_exit_speed|e25_entry_speed|e25_comfort_decel|"
            "e25_max_jerk|e25_marker_distance|"
            "e25_braking_margin\r\n");
        return;
    }
    if (AppState_IsTuningAllowed() == 0u) {
        UartConsole_Printf("error tune requires IDLE and stopped wheels\r\n");
        return;
    }
    AppState_GetTuning(NULL, &tuning);
    if (CarTuning_SetValue(&tuning, field, value) == 0u) {
        (void)CarTuning_GetBounds(field, &minimum, &maximum);
        UartConsole_Printf("error tune %s range=%.6f..%.6f\r\n",
                           CarTuning_FieldName(field),
                           (double)minimum,
                           (double)maximum);
        return;
    }
    revision = AppState_RequestTuning(&tuning);
    UartConsole_Printf("ok tune queued revision=%lu %s=%.6f\r\n",
                       (unsigned long)revision,
                       CarTuning_FieldName(field),
                       (double)value);
}

static void HandleTuningDefaults(void)
{
    car_tuning_t tuning;
    uint32_t revision;

    if (AppState_IsTuningAllowed() == 0u) {
        UartConsole_Printf("error tune requires IDLE and stopped wheels\r\n");
        return;
    }
    CarConfig_GetDefaultTuning(&tuning);
    revision = AppState_RequestTuning(&tuning);
    UartConsole_Printf("ok tune defaults queued revision=%lu\r\n",
                       (unsigned long)revision);
}

static void PrintStatus(void)
{
    app_state_snapshot_t state;

    AppState_GetSnapshot(&state);
    UartConsole_Printf(
        "status mode=%s estop=%u cmd=%u type=%u v=%.3f w=%.3f "
        "left=%.3f/%.3f right=%.3f/%.3f duty=%.3f,%.3f "
        "imu=%u yaw=%.3f gz=%.3f fault=0x%08lX line=%02X pos=%d\r\n",
        AppState_ModeName(state.active_mode),
        (unsigned)state.estop_latched,
        (unsigned)state.command.enabled,
        (unsigned)state.command.type,
        (double)state.command.v_mps,
        (double)state.command.w_radps,
        (double)state.control.left_target_mps,
        (double)state.control.left_measured_mps,
        (double)state.control.right_target_mps,
        (double)state.control.right_measured_mps,
        (double)state.control.left_motor_duty,
        (double)state.control.right_motor_duty,
        (unsigned)state.imu.ready,
        (double)state.imu.yaw_deg,
        (double)state.imu.gyro_z_dps,
        (unsigned long)state.imu.fault_flags,
        (unsigned)state.sensors.line_bits,
        (int)state.sensors.line_position);
}

static void HandleCommand(char *line)
{
    if ((line == NULL) || (*line == '\0')) {
        return;
    }
    if (strcmp(line, "help") == 0) {
        PrintHelp();
    } else if (strcmp(line, "status") == 0) {
        PrintStatus();
    } else if (strcmp(line, "tune") == 0) {
        PrintTuning();
    } else if (strncmp(line, "tune,set,", 9u) == 0) {
        HandleTuningSet(line + 9u);
    } else if (strcmp(line, "tune,defaults") == 0) {
        HandleTuningDefaults();
    } else if (strcmp(line, "stop") == 0) {
        AppState_SetManualTwist(0.0f, 0.0f);
        AppState_SetModeRequest(APP_MODE_IDLE);
        UartConsole_Printf("ok stopped\r\n");
    } else if (strcmp(line, "estop") == 0) {
        AppState_SetEstop(1u);
        UartConsole_Printf("ok estop latched\r\n");
    } else if (strcmp(line, "clear") == 0) {
        AppState_SetManualTwist(0.0f, 0.0f);
        AppState_SetEstop(0u);
        UartConsole_Printf("ok estop cleared; mode=IDLE\r\n");
    } else if (strncmp(line, "line,start,", 11u) == 0) {
        float speed_mps;

        if ((ParseFloat(line + 11u, &speed_mps) == 0) ||
            !isfinite(speed_mps) ||
            (speed_mps < CAR_LINE_MIN_SPEED_MPS) ||
            (speed_mps > CAR_LINE_MAX_SPEED_MPS)) {
            UartConsole_Printf("error usage line,start,%.2f..%.2f\r\n",
                               (double)CAR_LINE_MIN_SPEED_MPS,
                               (double)CAR_LINE_MAX_SPEED_MPS);
            return;
        }
        AppState_SetLineSpeed(speed_mps);
        AppState_SetModeRequest(APP_MODE_LINE_FOLLOW);
        UartConsole_Printf("ok line start speed=%.3f\r\n",
                           (double)speed_mps);
    } else if (strncmp(line, "mode,", 5u) == 0) {
        const char *mode = line + 5u;

        if (strcmp(mode, "idle") == 0) {
            AppState_SetModeRequest(APP_MODE_IDLE);
        } else if (strcmp(mode, "manual") == 0) {
            AppState_SetModeRequest(APP_MODE_MANUAL);
        } else if (strcmp(mode, "line") == 0) {
            AppState_SetModeRequest(APP_MODE_LINE_FOLLOW);
        } else if (strcmp(mode, "yaw") == 0) {
            AppState_SetModeRequest(APP_MODE_YAW_HOLD);
        } else if (strcmp(mode, "e25") == 0) {
            AppState_RequestE25Reset();
            AppState_SetModeRequest(APP_MODE_E25);
        } else {
            UartConsole_Printf("error invalid mode\r\n");
            return;
        }
        UartConsole_Printf("ok mode request=%s\r\n", mode);
    } else if (strncmp(line, "twist,", 6u) == 0) {
        float v;
        float w;

        if (ParsePair(line + 6u, &v, &w) == 0) {
            UartConsole_Printf("error usage twist,v_mps,w_radps\r\n");
            return;
        }
        AppState_SetManualTwist(v, w);
        AppState_SetModeRequest(APP_MODE_MANUAL);
        UartConsole_Printf("ok twist %.3f %.3f\r\n",
                           (double)v, (double)w);
    } else if (strncmp(line, "motor,", 6u) == 0) {
        float left;
        float right;

        if (ParsePair(line + 6u, &left, &right) == 0) {
            UartConsole_Printf(
                "error usage motor,left_mps,right_mps\r\n");
            return;
        }
        AppState_SetManualWheels(left, right);
        AppState_SetModeRequest(APP_MODE_MANUAL);
        UartConsole_Printf("ok wheels %.3f %.3f\r\n",
                           (double)left, (double)right);
    } else if (strncmp(line, "yaw,", 4u) == 0) {
        float target;

        if (ParseFloat(line + 4u, &target) == 0) {
            UartConsole_Printf("error usage yaw,target_deg\r\n");
            return;
        }
        AppState_SetTargetYaw(target);
        AppState_SetModeRequest(APP_MODE_YAW_HOLD);
        UartConsole_Printf("ok yaw target %.2f\r\n", (double)target);
    } else if (strcmp(line, "e25") == 0) {
        PrintE25();
    } else if (strncmp(line, "e25,laps,", 9u) == 0) {
        uint8_t laps;

        if (ParseLaps(line + 9u, &laps) == 0) {
            UartConsole_Printf("error usage e25,laps,1..5\r\n");
            return;
        }
        AppState_SetE25TargetLaps(laps);
        AppState_RequestE25Reset();
        UartConsole_Printf("ok e25 target laps=%u\r\n", (unsigned)laps);
    } else if (strcmp(line, "e25,arm") == 0) {
        AppState_RequestE25Reset();
        AppState_SetModeRequest(APP_MODE_E25);
        UartConsole_Printf("ok e25 armed; waiting for start\r\n");
    } else if (strcmp(line, "e25,start") == 0) {
        AppState_RequestE25Reset();
        AppState_SetModeRequest(APP_MODE_E25);
        AppState_RequestE25Start();
        UartConsole_Printf("ok e25 start requested\r\n");
    } else if (strncmp(line, "e25,start,", 10u) == 0) {
        uint8_t laps;

        if (ParseLaps(line + 10u, &laps) == 0) {
            UartConsole_Printf("error usage e25,start,1..5\r\n");
            return;
        }
        AppState_SetE25TargetLaps(laps);
        AppState_RequestE25Reset();
        AppState_SetModeRequest(APP_MODE_E25);
        AppState_RequestE25Start();
        UartConsole_Printf("ok e25 start requested laps=%u\r\n",
                           (unsigned)laps);
    } else if (strcmp(line, "e25,reset") == 0) {
        AppState_RequestE25Reset();
        AppState_SetModeRequest(APP_MODE_E25);
        UartConsole_Printf("ok e25 reset to READY\r\n");
    } else if (strcmp(line, "diag,hello") == 0) {
        SendDiagHello();
    } else if (strcmp(line, "diag,once") == 0) {
        SendCarTrajectoryTuning();
        SendCarTelemetry();
    } else if (strncmp(line, "diag,stream,", 12u) == 0) {
        uint8_t rate_hz;

        if (ParseDiagRate(line + 12u, &rate_hz) == 0) {
            UartConsole_Printf("error usage diag,stream,1..50\r\n");
            return;
        }
        s_diag_stream_hz = rate_hz;
        s_diag_last_ms = 0u;
        SendDiagHello();
        SendCarTrajectoryTuning();
        UartConsole_Printf("ok diag stream=%u Hz\r\n",
                           (unsigned)rate_hz);
    } else if (strcmp(line, "diag,off") == 0) {
        s_diag_stream_hz = 0u;
        UartConsole_Printf("ok diag stream=off\r\n");
    } else if (strcmp(line, "imu") == 0) {
        app_state_snapshot_t state;

        AppState_GetSnapshot(&state);
        UartConsole_Printf(
            "imu ready=%u stable=%u bias=%u drdy=%lu dt=%lu age=%lu "
            "yaw=%.4f raw=%.4f "
            "direct=%.4f gz=%.4f scale=%.7f temp=%.2f "
            "lost=%lu timeout=%lu read=%lu overrun=%lu fault=0x%08lX\r\n",
            (unsigned)state.imu.ready,
            (unsigned)state.imu.stable,
            (unsigned)state.imu.bias_committed,
            (unsigned long)state.imu.drdy_count,
            (unsigned long)state.imu.sample_dt_us,
            (unsigned long)state.imu.sample_age_us,
            (double)state.imu.yaw_unwrapped_deg,
            (double)state.imu.fusion_raw_yaw_unwrapped_deg,
            (double)state.imu.direct_yaw_unwrapped_deg,
            (double)state.imu.gyro_z_dps,
            (double)state.imu.gyro_scale_z,
            (double)state.imu.temperature_c,
            (unsigned long)state.imu.lost_sample_count,
            (unsigned long)state.imu.drdy_timeout_count,
            (unsigned long)state.imu.read_error_count,
            (unsigned long)state.imu.acquisition_overrun_count,
            (unsigned long)state.imu.fault_flags);
    } else if (strcmp(line, "bmi088") == 0) {
        bmi088_diag_t diag;

        Bmi088_GetDiag(&diag);
        UartConsole_Printf(
            "bmi088 ready=%u id=%02X,%02X raw_a=%d,%d,%d "
            "raw_g=%d,%d,%d dps_g=%.4f,%.4f,%.4f "
            "stage=%s error=%s result=%d\r\n",
            (unsigned)diag.ready,
            (unsigned)diag.accel_chip_id,
            (unsigned)diag.gyro_chip_id,
            (int)diag.last_sample.accel_raw[0],
            (int)diag.last_sample.accel_raw[1],
            (int)diag.last_sample.accel_raw[2],
            (int)diag.last_sample.gyro_raw[0],
            (int)diag.last_sample.gyro_raw[1],
            (int)diag.last_sample.gyro_raw[2],
            (double)diag.last_sample.gyro_dps[0],
            (double)diag.last_sample.gyro_dps[1],
            (double)diag.last_sample.gyro_dps[2],
            Bmi088_DiagStageName(diag.stage),
            Bmi088_DiagErrorName(diag.error),
            diag.result);
    } else if (strcmp(line, "encoder") == 0) {
        app_state_snapshot_t state;
        char left_count[24];
        char right_count[24];

        AppState_GetSnapshot(&state);
        FormatSignedInt64(state.sensors.left_count,
                          left_count,
                          sizeof(left_count));
        FormatSignedInt64(state.sensors.right_count,
                          right_count,
                          sizeof(right_count));
        UartConsole_Printf(
            "encoder count=%s,%s speed=%.4f,%.4f mps\r\n",
            left_count,
            right_count,
            (double)state.sensors.left_speed_mps,
            (double)state.sensors.right_speed_mps);
    } else if (strcmp(line, "line") == 0) {
        app_state_snapshot_t state;

        AppState_GetSnapshot(&state);
        UartConsole_Printf(
            "line bits=0x%02X detected=%u position=%d active=%u span=%u "
            "contiguous=%u lateral_valid=%u confidence=%.3f "
            "front_mm=%.2f compensated_mm=%.2f segment=%.2f "
            "heading_offset=%.2f target=%.2f yaw_error=%.2f "
            "rate_target=%.2f rate_error=%.2f w=%.3f\r\n",
            (unsigned)state.sensors.line_bits,
            (unsigned)state.sensors.line_detected,
            (int)state.sensors.line_position,
            (unsigned)state.sensors.line_active_count,
            (unsigned)state.sensors.line_span_pitches,
            (unsigned)state.sensors.line_pattern_contiguous,
            (unsigned)state.lateral.valid,
            (double)state.lateral.line_confidence,
            (double)(state.lateral.front_offset_m * 1000.0f),
            (double)(state.lateral.compensated_offset_m * 1000.0f),
            (double)state.lateral.segment_yaw_deg,
            (double)state.lateral.heading_offset_deg,
            (double)state.lateral.target_yaw_deg,
            (double)state.lateral.yaw_error_deg,
            (double)state.lateral.yaw_rate_target_dps,
            (double)state.lateral.yaw_rate_error_dps,
            (double)state.lateral.command_w_radps);
    } else if (strcmp(line, "buttons") == 0) {
        app_state_snapshot_t state;

        AppState_GetSnapshot(&state);
        UartConsole_Printf(
            "buttons mask=0x%02X last=0x%08lX\r\n",
            (unsigned)state.sensors.button_mask,
            (unsigned long)state.last_event);
    } else if (strcmp(line, "taskstat") == 0) {
        UartConsole_Printf(
            "taskstat tasks=%lu heap_free=%lu heap_min=%lu\r\n",
            (unsigned long)uxTaskGetNumberOfTasks(),
            (unsigned long)xPortGetFreeHeapSize(),
            (unsigned long)xPortGetMinimumEverFreeHeapSize());
        PrintTaskStackHighWater("imu");
        PrintTaskStackHighWater("control");
        PrintTaskStackHighWater("sensor");
        PrintTaskStackHighWater("app");
        PrintTaskStackHighWater("console");
        PrintTaskStackHighWater("signal");
        PrintTaskStackHighWater("display");
    } else if (strcmp(line, "uartstat") == 0) {
        uart_console_stats_t console;
        wireless_uart_stats_t wireless;

        UartConsole_GetStats(&console);
        WirelessUart_GetStats(&wireless);
        UartConsole_Printf(
            "uartstat uart0_rx_drop=%lu overrun=%lu tx_drop=%lu "
            "pending=%lu uart1_rx_drop=%lu overrun=%lu\r\n",
            (unsigned long)console.rx_overflow,
            (unsigned long)console.hw_overrun,
            (unsigned long)console.tx_drop,
            (unsigned long)console.tx_pending,
            (unsigned long)wireless.rx_overflow,
            (unsigned long)wireless.hw_overrun);
    } else if (strcmp(line, "config") == 0) {
        UartConsole_Printf(
            "config wheel_base=%.3f max_v=%.3f max_w=%.3f "
            "line_default=%.3f line_range=%.3f..%.3f bmi_scale=%.7f\r\n",
            (double)CAR_WHEEL_BASE_M,
            (double)CAR_MAX_LINEAR_SPEED_MPS,
            (double)CAR_MAX_ANGULAR_SPEED_RADPS,
            (double)CAR_LINE_DEFAULT_SPEED_MPS,
            (double)CAR_LINE_MIN_SPEED_MPS,
            (double)CAR_LINE_MAX_SPEED_MPS,
            (double)CAR_BMI088_CONFIG.gyro_scale[2]);
    } else {
        UartConsole_Printf("error unknown command: %s\r\n", line);
        PrintHelp();
    }
}

static void FeedChar(command_buffer_t *buffer, char ch)
{
    if ((ch == '\r') || (ch == '\n')) {
        if (buffer->length != 0u) {
            buffer->data[buffer->length] = '\0';
            HandleCommand(buffer->data);
            buffer->length = 0u;
        }
    } else if (buffer->length + 1u < COMMAND_LENGTH) {
        buffer->data[buffer->length++] = ch;
    } else {
        buffer->length = 0u;
    }
}

void ConsoleTask(void *argument)
{
    TickType_t next = xTaskGetTickCount();
    command_buffer_t console = {{0}, 0u};
    command_buffer_t wireless = {{0}, 0u};

    (void)argument;
    s_diag_stream_hz = 0u;
    s_diag_sequence = 0u;
    s_diag_last_ms = 0u;
    s_diag_tuning_revision = UINT32_MAX;
    UartConsole_Printf(
        "\r\nmspm0-car-25e boot; motors disabled\r\n");
    PrintHelp();

    for (;;) {
        char ch;

        while (UartConsole_GetChar(&ch) != 0) {
            FeedChar(&console, ch);
        }
        while (WirelessUart_GetChar(&ch) != 0) {
            FeedChar(&wireless, ch);
        }
        if (s_diag_stream_hz != 0u) {
            const uint32_t now_ms =
                (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
            const uint32_t period_ms = 1000u / s_diag_stream_hz;

            if ((now_ms - s_diag_last_ms) >= period_ms) {
                car_tuning_t tuning;

                AppState_GetTuning(&tuning, NULL);
                if (tuning.revision != s_diag_tuning_revision) {
                    SendCarTrajectoryTuning();
                }
                SendCarTelemetry();
                s_diag_last_ms = now_ms;
            }
        }
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_CONSOLE_PERIOD_MS));
    }
}
