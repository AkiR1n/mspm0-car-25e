#include "ti_msp_dl_config.h"

#include "bmi088_drdy_mspm0.h"
#include "encoder_drv.h"
#include "feature_config.h"
#include "uart_console.h"
#include "wireless_uart.h"

void GROUP1_IRQHandler(void) {
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {
    case GPIO_MULTIPLE_GPIOB_INT_IIDX: {
        const uint32_t encoder_pins = GPIO_ENCODER_PIN_A1_PIN | GPIO_ENCODER_PIN_A2_PIN |
                                      GPIO_ENCODER_PIN_B1_PIN | GPIO_ENCODER_PIN_B2_PIN;

        if (DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_PORT, encoder_pins) != 0u) {
            Encoder_OnEdgeIRQ();
        }
#if CAR_ENABLE_BMI088
        if (DL_GPIO_getEnabledInterruptStatus(GPIO_BMI088_PORT, GPIO_BMI088_BMI088_GYRO_DRDY_PIN) !=
            0u) {
            DL_GPIO_clearInterruptStatus(GPIO_BMI088_PORT, GPIO_BMI088_BMI088_GYRO_DRDY_PIN);
            Bmi088Drdy_OnEdgeIRQ();
        }
#endif
        break;
    }
    default:
        break;
    }
}

void TIMA1_IRQHandler(void) {
    DL_TimerA_clearInterruptStatus(TIMER_CALC_INST, DL_TIMERA_INTERRUPT_ZERO_EVENT);
    Encoder_OnSampleTick();
}

void UART0_IRQHandler(void) { UartConsole_IrqHandler(); }

#if CAR_ENABLE_WIRELESS_UART
void UART1_IRQHandler(void) { WirelessUart_IrqHandler(); }
#endif
