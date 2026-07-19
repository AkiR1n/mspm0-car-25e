#include "ti_msp_dl_config.h"

#include "FreeRTOS.h"
#include "task.h"

#include "app_state.h"
#include "app_task.h"
#include "chassis_system.h"
#include "clock.h"
#include "console_task.h"
#include "control_task.h"
#include "display_task.h"
#include "feature_config.h"
#include "imu_task.h"
#include "sensor_task.h"
#include "signal_driver.h"
#include "signal_task.h"
#include "task_config.h"
#include "uart_console.h"
#include "wireless_uart.h"

static void HaltWithFault(const char *reason) {
    ChassisSystem_Stop(NULL);
    SignalDriver_Emit(SIGNAL_EVENT_FAULT);
    UartConsole_Printf("fatal: %s\r\n", reason);
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

static volatile const char *s_stack_overflow_task_name;

static void CreateTaskOrHalt(TaskFunction_t function, const char *name,
                             configSTACK_DEPTH_TYPE stack_words, UBaseType_t priority) {
    if (xTaskCreate(function, name, stack_words, NULL, priority, NULL) != pdPASS) {
        HaltWithFault(name);
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task;
    s_stack_overflow_task_name = name;
    ChassisSystem_Stop(NULL);
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

int main(void) {
    SYSCFG_DL_init();
    mspm0_clock_start_usec_timer();

    AppState_Init();
    UartConsole_Init();
#if CAR_ENABLE_WIRELESS_UART
    WirelessUart_Init();
#endif
    ChassisSystem_Init();
    SignalDriver_Init();
    SignalDriver_Emit(SIGNAL_EVENT_BOOT);

#if CAR_ENABLE_BMI088
    CreateTaskOrHalt(ImuTask, "imu", CAR_IMU_TASK_STACK_WORDS, CAR_IMU_TASK_PRIORITY);
#endif
    CreateTaskOrHalt(ControlTask, "control", CAR_CONTROL_TASK_STACK_WORDS,
                     CAR_CONTROL_TASK_PRIORITY);
    CreateTaskOrHalt(SensorTask, "sensor", CAR_SENSOR_TASK_STACK_WORDS, CAR_SENSOR_TASK_PRIORITY);
    CreateTaskOrHalt(AppTask, "app", CAR_APP_TASK_STACK_WORDS, CAR_APP_TASK_PRIORITY);
    CreateTaskOrHalt(ConsoleTask, "console", CAR_CONSOLE_TASK_STACK_WORDS,
                     CAR_CONSOLE_TASK_PRIORITY);
#if CAR_ENABLE_SIGNAL
    CreateTaskOrHalt(SignalTask, "signal", CAR_SIGNAL_TASK_STACK_WORDS, CAR_SIGNAL_TASK_PRIORITY);
#endif
#if CAR_ENABLE_OLED
    CreateTaskOrHalt(DisplayTask, "display", CAR_DISPLAY_TASK_STACK_WORDS,
                     CAR_DISPLAY_TASK_PRIORITY);
#endif

    UartConsole_WriteString("\r\nMSPM0 car 25E boot\r\n");
    vTaskStartScheduler();
    HaltWithFault("scheduler returned");
    return 0;
}
