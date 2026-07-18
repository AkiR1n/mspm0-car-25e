#include "sensor_task.h"

#include "FreeRTOS.h"
#include "app_state.h"
#include "chassis_system.h"
#include "task.h"
#include "task_config.h"

void SensorTask(void *argument)
{
    TickType_t next = xTaskGetTickCount();

    (void)argument;
    for (;;) {
        car_sensor_snapshot_t sensors;

        ChassisSystem_RefreshSensors(&sensors);
        AppState_PublishSensors(&sensors);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_SENSOR_PERIOD_MS));
    }
}
