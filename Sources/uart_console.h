#ifndef UART_CONSOLE_H_
#define UART_CONSOLE_H_

#include <stdint.h>

typedef struct {
    uint32_t rx_overflow;
    uint32_t hw_overrun;
    uint32_t tx_drop;
    uint32_t tx_enqueued;
    uint32_t tx_sent;
    uint32_t tx_pending;
} uart_console_stats_t;

void UartConsole_Init(void);
void UartConsole_IrqHandler(void);
int UartConsole_GetChar(char *ch);
void UartConsole_Write(const uint8_t *data, uint32_t length);
void UartConsole_WriteString(const char *text);
int UartConsole_Printf(const char *format, ...);
void UartConsole_GetStats(uart_console_stats_t *stats);

#endif /* UART_CONSOLE_H_ */
