#ifndef SIGNAL_DRIVER_H_
#define SIGNAL_DRIVER_H_

#include <stdint.h>

typedef enum {
    SIGNAL_EVENT_NONE = 0,
    SIGNAL_EVENT_BOOT,
    SIGNAL_EVENT_READY,
    SIGNAL_EVENT_CLICK,
    SIGNAL_EVENT_START,
    SIGNAL_EVENT_STOP,
    SIGNAL_EVENT_FAULT,
} signal_event_t;

void SignalDriver_Init(void);
void SignalDriver_Emit(signal_event_t event);
void SignalDriver_Update(uint32_t elapsed_ms);

#endif /* SIGNAL_DRIVER_H_ */
