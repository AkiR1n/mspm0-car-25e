#include "signal_driver.h"

#include <stddef.h>

#include "FreeRTOS.h"
#include "feature_config.h"
#include "task.h"
#include "ti_msp_dl_config.h"

typedef struct {
    uint16_t duration_ms;
    uint8_t led_on;
    uint8_t buzzer_on;
} signal_step_t;

typedef struct {
    const signal_step_t *steps;
    uint8_t count;
} signal_pattern_t;

static const signal_step_t k_boot[] = {
    {80u, 1u, 1u},
    {80u, 0u, 0u},
    {80u, 1u, 1u},
};
static const signal_step_t k_ready[] = {
    {60u, 1u, 1u},
    {60u, 0u, 0u},
    {60u, 1u, 1u},
    {60u, 0u, 0u},
};
static const signal_step_t k_click[] = {
    {40u, 1u, 1u},
    {40u, 0u, 0u},
};
static const signal_step_t k_start[] = {
    {100u, 1u, 1u},
    {80u, 0u, 0u},
};
static const signal_step_t k_stop[] = {
    {240u, 1u, 1u},
    {100u, 0u, 0u},
};
static const signal_step_t k_fault[] = {
    {350u, 1u, 1u},
    {150u, 0u, 0u},
    {350u, 1u, 1u},
    {150u, 0u, 0u},
};

static const signal_pattern_t k_patterns[] = {
    [SIGNAL_EVENT_NONE] = {NULL, 0u},
    [SIGNAL_EVENT_BOOT] = {k_boot, sizeof(k_boot) / sizeof(k_boot[0])},
    [SIGNAL_EVENT_READY] = {k_ready, sizeof(k_ready) / sizeof(k_ready[0])},
    [SIGNAL_EVENT_CLICK] = {k_click, sizeof(k_click) / sizeof(k_click[0])},
    [SIGNAL_EVENT_START] = {k_start, sizeof(k_start) / sizeof(k_start[0])},
    [SIGNAL_EVENT_STOP] = {k_stop, sizeof(k_stop) / sizeof(k_stop[0])},
    [SIGNAL_EVENT_FAULT] = {k_fault, sizeof(k_fault) / sizeof(k_fault[0])},
};

static signal_event_t s_event;
static uint8_t s_step;
static uint32_t s_remaining_ms;

static uint8_t Priority(signal_event_t event) {
    switch (event) {
    case SIGNAL_EVENT_FAULT:
        return 4u;
    case SIGNAL_EVENT_STOP:
        return 3u;
    case SIGNAL_EVENT_START:
    case SIGNAL_EVENT_READY:
        return 2u;
    case SIGNAL_EVENT_BOOT:
    case SIGNAL_EVENT_CLICK:
        return 1u;
    case SIGNAL_EVENT_NONE:
    default:
        return 0u;
    }
}

static void SetOutputs(uint8_t led_on, uint8_t buzzer_on) {
#if CAR_ENABLE_SIGNAL
    if (led_on != 0u) {
        DL_GPIO_setPins(GPIO_LED_PIN_2_PORT, GPIO_LED_PIN_2_PIN);
    } else {
        DL_GPIO_clearPins(GPIO_LED_PIN_2_PORT, GPIO_LED_PIN_2_PIN);
    }
    if (buzzer_on != 0u) {
        DL_GPIO_clearPins(GPIO_LED_PIN_BEEP_PORT, GPIO_LED_PIN_BEEP_PIN);
    } else {
        DL_GPIO_setPins(GPIO_LED_PIN_BEEP_PORT, GPIO_LED_PIN_BEEP_PIN);
    }
#else
    (void)led_on;
    (void)buzzer_on;
#endif
}

static void LoadStep(void) {
    const signal_pattern_t *pattern = &k_patterns[s_event];

    if ((pattern->steps == NULL) || (s_step >= pattern->count)) {
        s_event = SIGNAL_EVENT_NONE;
        s_step = 0u;
        s_remaining_ms = 0u;
        SetOutputs(0u, 0u);
        return;
    }
    s_remaining_ms = pattern->steps[s_step].duration_ms;
    SetOutputs(pattern->steps[s_step].led_on, pattern->steps[s_step].buzzer_on);
}

void SignalDriver_Init(void) {
    s_event = SIGNAL_EVENT_NONE;
    s_step = 0u;
    s_remaining_ms = 0u;
    SetOutputs(0u, 0u);
}

void SignalDriver_Emit(signal_event_t event) {
#if CAR_ENABLE_SIGNAL
    if ((event <= SIGNAL_EVENT_NONE) || (event > SIGNAL_EVENT_FAULT)) {
        return;
    }
    taskENTER_CRITICAL();
    if ((s_event == SIGNAL_EVENT_NONE) || (Priority(event) >= Priority(s_event))) {
        s_event = event;
        s_step = 0u;
        LoadStep();
    }
    taskEXIT_CRITICAL();
#else
    (void)event;
#endif
}

void SignalDriver_Update(uint32_t elapsed_ms) {
#if CAR_ENABLE_SIGNAL
    taskENTER_CRITICAL();
    if (s_event == SIGNAL_EVENT_NONE) {
        taskEXIT_CRITICAL();
        return;
    }
    if (elapsed_ms >= s_remaining_ms) {
        ++s_step;
        LoadStep();
    } else {
        s_remaining_ms -= elapsed_ms;
    }
    taskEXIT_CRITICAL();
#else
    (void)elapsed_ms;
#endif
}
