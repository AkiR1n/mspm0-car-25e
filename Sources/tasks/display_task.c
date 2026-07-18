#include "display_task.h"

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "app_state.h"
#include "feature_config.h"
#include "oled_hardware_i2c.h"
#include "task.h"
#include "task_config.h"

#define OLED_TEXT_COLUMNS 16u

static void PadLine(char *line)
{
    size_t length = strlen(line);

    while (length < OLED_TEXT_COLUMNS) {
        line[length++] = ' ';
    }
    line[OLED_TEXT_COLUMNS] = '\0';
}

static const char *ImuStatus(const bmi088_yaw_output_t *imu)
{
    if (imu->ready != 0u) {
        return "OK";
    }
    if (imu->bias_committed == 0u) {
        return "CAL";
    }
    return "WAIT";
}

void DisplayTask(void *argument)
{
#if CAR_ENABLE_OLED
    TickType_t next = xTaskGetTickCount();
    char current[4][OLED_TEXT_COLUMNS + 1u];
    char previous[4][OLED_TEXT_COLUMNS + 1u] = {{0}};

    (void)argument;
    OLED_Init();
    OLED_Clear();

    for (;;) {
        app_state_snapshot_t state;

        AppState_GetSnapshot(&state);
        snprintf(current[0], sizeof(current[0]), "MODE:%s",
                 AppState_ModeName(state.active_mode));
        if (state.active_mode == APP_MODE_E25) {
            snprintf(current[1], sizeof(current[1]), "E25:%s",
                     E25Mission_StateName(state.e25.state));
        } else {
            snprintf(current[1], sizeof(current[1]), "STATE:%s",
                     (state.estop_latched != 0u) ? "ESTOP" :
                     ((state.command.enabled != 0u) ? "RUN" : "STOP"));
        }
        snprintf(current[2], sizeof(current[2]), "IMU:%s F:%04lX",
                 ImuStatus(&state.imu),
                 (unsigned long)(state.imu.fault_flags & 0xFFFFu));
        if (state.active_mode == APP_MODE_E25) {
            const unsigned elapsed_s =
                (unsigned)((state.e25.elapsed_ms / 1000u) % 10000u);
            snprintf(current[3], sizeof(current[3]), "L%u/%u V%u %04u",
                     (unsigned)(state.e25.completed_laps % 10u),
                     (unsigned)(state.e25.target_laps % 10u),
                     (unsigned)(state.e25.vertex_in_lap % 10u),
                     elapsed_s);
        } else {
            snprintf(current[3], sizeof(current[3]), "YAW:%+7.1f",
                     (double)state.imu.yaw_deg);
        }

        for (uint8_t line = 0u; line < 4u; ++line) {
            PadLine(current[line]);
            if (strcmp(current[line], previous[line]) != 0) {
                if (OLED_ShowString16Line(
                        (uint8_t)(line * 2u),
                        current[line],
                        OLED_TEXT_COLUMNS) == 0) {
                    memcpy(previous[line],
                           current[line],
                           sizeof(previous[line]));
                }
            }
        }
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_DISPLAY_PERIOD_MS));
    }
#else
    (void)argument;
    vTaskDelete(NULL);
#endif
}
