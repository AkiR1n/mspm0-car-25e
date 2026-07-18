#ifndef WIRELESS_UART_H_
#define WIRELESS_UART_H_

#include <stdint.h>

typedef struct {
    uint32_t rx_overflow;
    uint32_t hw_overrun;
} wireless_uart_stats_t;

void WirelessUart_Init(void);
void WirelessUart_IrqHandler(void);
int WirelessUart_GetChar(char *ch);
void WirelessUart_Send(const uint8_t *data, uint32_t length);
void WirelessUart_GetStats(wireless_uart_stats_t *stats);

#endif /* WIRELESS_UART_H_ */
