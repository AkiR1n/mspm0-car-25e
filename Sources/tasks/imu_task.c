#include "imu_task.h"

#include "FreeRTOS.h"
#include "app_state.h"
#include "bmi088_clock_mspm0.h"
#include "bmi088_drdy_mspm0.h"
#include "bmi088_drv.h"
#include "bmi088_yaw_pipeline.h"
#include "car_config.h"
#include "signal_driver.h"
#include "task.h"
#include "uart_console.h"

#define IMU_WAIT_MS 10u

static float AbsFloat(float value) { return (value < 0.0f) ? -value : value; }

static uint8_t StationaryAllowed(const chassis_command_t *command) {
    if ((command == NULL) || (command->enabled == 0u)) {
        return 1u;
    }
    if (command->type == CHASSIS_COMMAND_WHEELS) {
        return ((AbsFloat(command->left_mps) < 0.005f) && (AbsFloat(command->right_mps) < 0.005f))
                   ? 1u
                   : 0u;
    }
    return ((AbsFloat(command->v_mps) < 0.005f) && (AbsFloat(command->w_radps) < 0.02f)) ? 1u : 0u;
}

void ImuTask(void *argument) {
    bmi088_yaw_pipeline_t pipeline;
    bmi088_yaw_output_t output;
    bmi088_diag_t diag;
    uint32_t last_published_sequence = 0u;
    int result;

    (void)argument;
    Bmi088Drdy_BindCurrentTask();
    Bmi088Drdy_Init();

    for (;;) {
        result = Bmi088YawPipeline_Init(&pipeline, &CAR_BMI088_CONFIG);
        Bmi088_GetDiag(&diag);
        Bmi088YawPipeline_GetOutput(&pipeline, &output);
        AppState_PublishImu(&output);
        if (result == 0) {
            Bmi088Drdy_BindCurrentTask();
            UartConsole_Printf("imu init ok acc=0x%02X gyro=0x%02X drdy=400Hz\r\n",
                               (unsigned)diag.accel_chip_id, (unsigned)diag.gyro_chip_id);
            SignalDriver_Emit(SIGNAL_EVENT_READY);
            break;
        }
        UartConsole_Printf("imu init failed result=%d stage=%s error=%s; retry\r\n", result,
                           Bmi088_DiagStageName(diag.stage), Bmi088_DiagErrorName(diag.error));
        vTaskDelay(pdMS_TO_TICKS(1000u));
    }

    for (;;) {
        bmi088_drdy_event_t event;
        chassis_command_t command;
        uint32_t notification_count;

        AppState_GetCommand(&command);
        Bmi088YawPipeline_SetStationaryAllowed(&pipeline, StationaryAllowed(&command));
        notification_count = Bmi088Drdy_Wait(&event, pdMS_TO_TICKS(IMU_WAIT_MS));

        if (notification_count == 0u) {
            Bmi088YawPipeline_NoteTimeout(&pipeline, Bmi088Clock_NowUs());
        } else {
            (void)Bmi088YawPipeline_ProcessDrdy(&pipeline, event.timestamp_us, event.sequence,
                                                notification_count);
        }

        Bmi088YawPipeline_GetOutput(&pipeline, &output);
        if (output.sample_sequence != last_published_sequence) {
            last_published_sequence = output.sample_sequence;
            AppState_PublishImu(&output);
        }
    }
}
