#include "button_drv.h"

#include <stddef.h>
#include <string.h>

#include "ti_msp_dl_config.h"

#define BUTTON_DEBOUNCE_MS 30u
#define BUTTON_LONG_MS    800u
#define BUTTON_EVENT_QUEUE_SIZE 8u

typedef struct {
    uint8_t raw_pressed;
    uint8_t stable_pressed;
    uint8_t long_sent;
    uint32_t debounce_ms;
    uint32_t press_ms;
} button_state_t;

static button_state_t s_buttons[BUTTON_ID_COUNT];
static button_event_t s_events[BUTTON_EVENT_QUEUE_SIZE];
static uint8_t s_event_head;
static uint8_t s_event_tail;

static uint8_t ReadPressed(button_id_t id)
{
    GPIO_Regs *port;
    uint32_t pin;

    switch (id) {
    case BUTTON_ID_1:
        port = GPIO_Switch_Key_1_PORT;
        pin = GPIO_Switch_Key_1_PIN;
        break;
    case BUTTON_ID_2:
        port = GPIO_Switch_Key_2_PORT;
        pin = GPIO_Switch_Key_2_PIN;
        break;
    case BUTTON_ID_3:
        port = GPIO_Switch_Key_3_PORT;
        pin = GPIO_Switch_Key_3_PIN;
        break;
    case BUTTON_ID_4:
    default:
        port = GPIO_Switch_Key_4_PORT;
        pin = GPIO_Switch_Key_4_PIN;
        break;
    }
    return (DL_GPIO_readPins(port, pin) == 0u) ? 1u : 0u;
}

static void PushEvent(button_id_t id, button_event_type_t type)
{
    uint8_t next = (uint8_t)((s_event_head + 1u) % BUTTON_EVENT_QUEUE_SIZE);

    if (next == s_event_tail) {
        return;
    }
    s_events[s_event_head].id = id;
    s_events[s_event_head].type = type;
    s_event_head = next;
}

void Buttons_Init(void)
{
    button_id_t id;

    memset(s_buttons, 0, sizeof(s_buttons));
    s_event_head = 0u;
    s_event_tail = 0u;
    for (id = BUTTON_ID_1; id < BUTTON_ID_COUNT; ++id) {
        s_buttons[id].raw_pressed = ReadPressed(id);
        s_buttons[id].stable_pressed = s_buttons[id].raw_pressed;
    }
}

void Buttons_Update(uint32_t elapsed_ms)
{
    button_id_t id;

    for (id = BUTTON_ID_1; id < BUTTON_ID_COUNT; ++id) {
        button_state_t *state = &s_buttons[id];
        uint8_t raw = ReadPressed(id);

        if (raw != state->raw_pressed) {
            state->raw_pressed = raw;
            state->debounce_ms = 0u;
        } else if (state->debounce_ms < BUTTON_DEBOUNCE_MS) {
            state->debounce_ms += elapsed_ms;
        }

        if ((state->debounce_ms >= BUTTON_DEBOUNCE_MS) &&
            (state->stable_pressed != state->raw_pressed)) {
            state->stable_pressed = state->raw_pressed;
            if (state->stable_pressed != 0u) {
                state->press_ms = 0u;
                state->long_sent = 0u;
            } else {
                if (state->long_sent == 0u) {
                    PushEvent(id, BUTTON_EVENT_SHORT);
                }
                state->press_ms = 0u;
            }
        }

        if (state->stable_pressed != 0u) {
            state->press_ms += elapsed_ms;
            if ((state->long_sent == 0u) &&
                (state->press_ms >= BUTTON_LONG_MS)) {
                state->long_sent = 1u;
                PushEvent(id, BUTTON_EVENT_LONG);
            }
        }
    }
}

uint8_t Buttons_GetPressedMask(void)
{
    button_id_t id;
    uint8_t mask = 0u;

    for (id = BUTTON_ID_1; id < BUTTON_ID_COUNT; ++id) {
        if (s_buttons[id].stable_pressed != 0u) {
            mask |= (uint8_t)(1u << (uint8_t)id);
        }
    }
    return mask;
}

int Buttons_GetEvent(button_event_t *event)
{
    if ((event == NULL) || (s_event_head == s_event_tail)) {
        return 0;
    }
    *event = s_events[s_event_tail];
    s_event_tail = (uint8_t)((s_event_tail + 1u) %
                             BUTTON_EVENT_QUEUE_SIZE);
    return 1;
}
