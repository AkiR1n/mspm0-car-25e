#include "uart_console.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <cmsis_gcc.h>

#include "FreeRTOS.h"
#include "feature_config.h"
#include "semphr.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "wireless_uart.h"

#define UART_CONSOLE_RX_SIZE 128u
#define UART_CONSOLE_TX_SIZE 1024u

static volatile uint8_t s_rx[UART_CONSOLE_RX_SIZE];
static volatile uint32_t s_rx_head;
static volatile uint32_t s_rx_tail;
static volatile uint8_t s_tx[UART_CONSOLE_TX_SIZE];
static volatile uint32_t s_tx_head;
static volatile uint32_t s_tx_tail;
static volatile uint32_t s_rx_overflow;
static volatile uint32_t s_hw_overrun;
static volatile uint32_t s_tx_drop;
static volatile uint32_t s_tx_enqueued;
static volatile uint32_t s_tx_sent;
static SemaphoreHandle_t s_format_mutex;
static char s_format_buffer[512];

static void KickTx(void)
{
    while ((s_tx_tail != s_tx_head) &&
           !DL_UART_isTXFIFOFull(UART0_INST)) {
        DL_UART_transmitData(UART0_INST, s_tx[s_tx_tail]);
        s_tx_tail = (s_tx_tail + 1u) % UART_CONSOLE_TX_SIZE;
        ++s_tx_sent;
    }
    if (s_tx_tail == s_tx_head) {
        DL_UART_disableInterrupt(UART0_INST, DL_UART_INTERRUPT_TX);
    } else {
        DL_UART_enableInterrupt(UART0_INST, DL_UART_INTERRUPT_TX);
    }
}

void UartConsole_Init(void)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_rx_overflow = 0u;
    s_hw_overrun = 0u;
    s_tx_drop = 0u;
    s_tx_enqueued = 0u;
    s_tx_sent = 0u;
    s_format_mutex = xSemaphoreCreateMutex();

    DL_UART_Main_setRXFIFOThreshold(UART0_INST,
                                    DL_UART_RX_FIFO_LEVEL_1_4_FULL);
    DL_UART_enableInterrupt(UART0_INST,
                            DL_UART_INTERRUPT_RX |
                            DL_UART_INTERRUPT_RX_TIMEOUT_ERROR |
                            DL_UART_INTERRUPT_OVERRUN_ERROR);
    NVIC_EnableIRQ(UART0_INST_INT_IRQN);
}

void UartConsole_IrqHandler(void)
{
    DL_UART_IIDX pending;

    do {
        pending = DL_UART_getPendingInterrupt(UART0_INST);
        switch (pending) {
        case DL_UART_IIDX_RX:
        case DL_UART_IIDX_RX_TIMEOUT_ERROR:
            while (!DL_UART_isRXFIFOEmpty(UART0_INST)) {
                uint32_t next =
                    (s_rx_head + 1u) % UART_CONSOLE_RX_SIZE;
                uint8_t value = DL_UART_receiveData(UART0_INST);

                if (next != s_rx_tail) {
                    s_rx[s_rx_head] = value;
                    s_rx_head = next;
                } else {
                    ++s_rx_overflow;
                }
            }
            break;
        case DL_UART_IIDX_TX:
            KickTx();
            break;
        case DL_UART_IIDX_OVERRUN_ERROR:
            ++s_hw_overrun;
            DL_UART_clearInterruptStatus(
                UART0_INST, DL_UART_INTERRUPT_OVERRUN_ERROR);
            while (!DL_UART_isRXFIFOEmpty(UART0_INST)) {
                (void)DL_UART_receiveData(UART0_INST);
            }
            break;
        default:
            break;
        }
    } while (pending != DL_UART_IIDX_NO_INTERRUPT);
}

int UartConsole_GetChar(char *ch)
{
    if ((ch == NULL) || (s_rx_head == s_rx_tail)) {
        return 0;
    }
    *ch = (char)s_rx[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) % UART_CONSOLE_RX_SIZE;
    return 1;
}

void UartConsole_Write(const uint8_t *data, uint32_t length)
{
    uint32_t index;
    uint32_t primask;

    if (data == NULL) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    for (index = 0u; index < length; ++index) {
        uint32_t next = (s_tx_head + 1u) % UART_CONSOLE_TX_SIZE;

        if (next == s_tx_tail) {
            ++s_tx_drop;
            break;
        }
        s_tx[s_tx_head] = data[index];
        s_tx_head = next;
        ++s_tx_enqueued;
    }
    KickTx();
    if (primask == 0u) {
        __enable_irq();
    }
}

void UartConsole_WriteString(const char *text)
{
    if (text != NULL) {
        UartConsole_Write((const uint8_t *)text, (uint32_t)strlen(text));
    }
}

int UartConsole_Printf(const char *format, ...)
{
    va_list args;
    int length;
    BaseType_t locked = pdFALSE;

    if (format == NULL) {
        return -1;
    }
    if ((xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) ||
        (s_format_mutex == NULL)) {
        locked = pdTRUE;
    } else {
        locked = xSemaphoreTake(s_format_mutex, pdMS_TO_TICKS(50u));
    }
    if (locked != pdTRUE) {
        return 0;
    }

    va_start(args, format);
    length = vsnprintf(s_format_buffer,
                       sizeof(s_format_buffer),
                       format,
                       args);
    va_end(args);
    if (length < 0) {
        if ((xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) &&
            (s_format_mutex != NULL)) {
            xSemaphoreGive(s_format_mutex);
        }
        return length;
    }
    if ((uint32_t)length >= sizeof(s_format_buffer)) {
        length = (int)(sizeof(s_format_buffer) - 1u);
    }
    UartConsole_Write((const uint8_t *)s_format_buffer, (uint32_t)length);
#if CAR_ENABLE_WIRELESS_UART && CAR_CONSOLE_MIRROR_WIRELESS
    WirelessUart_Send((const uint8_t *)s_format_buffer, (uint32_t)length);
#endif

    if ((xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) &&
        (s_format_mutex != NULL)) {
        xSemaphoreGive(s_format_mutex);
    }
    return length;
}

void UartConsole_GetStats(uart_console_stats_t *stats)
{
    if (stats == NULL) {
        return;
    }
    stats->rx_overflow = s_rx_overflow;
    stats->hw_overrun = s_hw_overrun;
    stats->tx_drop = s_tx_drop;
    stats->tx_enqueued = s_tx_enqueued;
    stats->tx_sent = s_tx_sent;
    stats->tx_pending =
        (s_tx_head + UART_CONSOLE_TX_SIZE - s_tx_tail) %
        UART_CONSOLE_TX_SIZE;
}
