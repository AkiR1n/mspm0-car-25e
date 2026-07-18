#ifndef TEST_TASK_H_
#define TEST_TASK_H_

#include "FreeRTOS.h"

extern TickType_t g_test_tick_count;

static inline TickType_t xTaskGetTickCount(void) {
    return g_test_tick_count;
}

#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL()  ((void)0)

#endif /* TEST_TASK_H_ */
