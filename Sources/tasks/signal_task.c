#include "signal_task.h"

#include "FreeRTOS.h"
#include "signal_driver.h"
#include "task.h"
#include "task_config.h"

void SignalTask(void *argument)
{
    TickType_t next = xTaskGetTickCount();

    (void)argument;
    for (;;) {
        SignalDriver_Update(CAR_SIGNAL_PERIOD_MS);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(CAR_SIGNAL_PERIOD_MS));
    }
}
