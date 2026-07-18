#ifndef BUTTON_DRV_H_
#define BUTTON_DRV_H_

#include <stdint.h>

typedef enum {
    BUTTON_ID_1 = 0,
    BUTTON_ID_2,
    BUTTON_ID_3,
    BUTTON_ID_4,
    BUTTON_ID_COUNT,
} button_id_t;

typedef enum {
    BUTTON_EVENT_NONE = 0,
    BUTTON_EVENT_SHORT,
    BUTTON_EVENT_LONG,
} button_event_type_t;

typedef struct {
    button_id_t id;
    button_event_type_t type;
} button_event_t;

void Buttons_Init(void);
void Buttons_Update(uint32_t elapsed_ms);
uint8_t Buttons_GetPressedMask(void);
int Buttons_GetEvent(button_event_t *event);

#endif /* BUTTON_DRV_H_ */
