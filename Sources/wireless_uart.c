#include "wireless_uart.h"

#include <stddef.h>

#include "ti_msp_dl_config.h"

#define WIRELESS_RX_SIZE 128u

static volatile uint8_t s_rx[WIRELESS_RX_SIZE];
static volatile uint32_t s_head;
static volatile uint32_t s_tail;
static volatile uint32_t s_overflow;
static volatile uint32_t s_hw_overrun;

void WirelessUart_Init(void)
{
    s_head = 0u;
    s_tail = 0u;
    s_overflow = 0u;
    s_hw_overrun = 0u;
    DL_UART_Main_setRXFIFOThreshold(UART_DBG_INST,
                                    DL_UART_RX_FIFO_LEVEL_1_4_FULL);
    DL_UART_enableInterrupt(UART_DBG_INST,
                            DL_UART_INTERRUPT_RX |
                            DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
                            DL_UART_INTERRUPT_OVERRUN_ERROR);
    NVIC_EnableIRQ(UART_DBG_INST_INT_IRQN);
}

void WirelessUart_IrqHandler(void)
{
    DL_UART_IIDX pending;

    do {
        pending = DL_UART_getPendingInterrupt(UART_DBG_INST);
        switch (pending) {
        case DL_UART_IIDX_RX:
        case DL_UART_IIDX_RX_TIMEOUT_ERROR:
            while (!DL_UART_isRXFIFOEmpty(UART_DBG_INST)) {
                uint32_t next = (s_head + 1u) % WIRELESS_RX_SIZE;
                uint8_t value = DL_UART_receiveData(UART_DBG_INST);

                if (next != s_tail) {
                    s_rx[s_head] = value;
                    s_head = next;
                } else {
                    ++s_overflow;
                }
            }
            break;
        case DL_UART_IIDX_OVERRUN_ERROR:
            ++s_hw_overrun;
            DL_UART_clearInterruptStatus(
                UART_DBG_INST, DL_UART_INTERRUPT_OVERRUN_ERROR);
            while (!DL_UART_isRXFIFOEmpty(UART_DBG_INST)) {
                (void)DL_UART_receiveData(UART_DBG_INST);
            }
            break;
        default:
            break;
        }
    } while (pending != DL_UART_IIDX_NO_INTERRUPT);
}

int WirelessUart_GetChar(char *ch)
{
    if ((ch == NULL) || (s_head == s_tail)) {
        return 0;
    }
    *ch = (char)s_rx[s_tail];
    s_tail = (s_tail + 1u) % WIRELESS_RX_SIZE;
    return 1;
}

void WirelessUart_Send(const uint8_t *data, uint32_t length)
{
    uint32_t index;

    if (data == NULL) {
        return;
    }
    for (index = 0u; index < length; ++index) {
        DL_UART_transmitDataBlocking(UART_DBG_INST, data[index]);
    }
}

void WirelessUart_GetStats(wireless_uart_stats_t *stats)
{
    if (stats != NULL) {
        stats->rx_overflow = s_overflow;
        stats->hw_overrun = s_hw_overrun;
    }
}
