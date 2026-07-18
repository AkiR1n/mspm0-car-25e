# GPIO Map

This map matches `SysConfig/mspm0-car-25e.syscfg` for the Tianmengxing
MSPM0G3507 LQFP-64 board.

## Motors And Encoders

| Function | Pin | Peripheral |
| --- | --- | --- |
| Left motor IN1 / IN2 | PB0 / PB1 | GPIO |
| Right motor IN1 / IN2 | PB23 / PB24 | GPIO |
| Left / right motor PWM | PB14 / PA7 | TIMA0 CCP0 / CCP1 |
| Left encoder A / B | PB11 / PB4 | GPIO edge IRQ |
| Right encoder A / B | PB12 / PB5 | GPIO edge IRQ |

## Seven-Channel Line Sensor

| Module signal | Pin | Logical bit |
| --- | --- | ---: |
| OUT1 | PB19 | 0 |
| OUT2 | PB17 | 1 |
| OUT3 | PA16 | 2 |
| OUT4 | PA14 | 3 |
| OUT5 | PB20 | 4 |
| OUT6 | PB25 | 5 |
| OUT7 | PA25 | 6 |

`CAR_LINE_SENSOR_CONFIG.active_high` selects the active level.
`position_sign` selects the physical left/right direction without changing
SysConfig pins.

## BMI088

| BMI088 pin | Board connection | Notes |
| --- | --- | --- |
| VCC | 3.3 V | Use local decoupling |
| GND | GND | Keep the return short |
| MISO | PB7 | SPI1 MISO |
| MOSI | PB8 | SPI1 MOSI |
| SCLK | PB9 | SPI1 clock, 4 MHz |
| CSB1 | PB10 | Accelerometer chip select |
| CSB2 | PB13 | Gyroscope chip select |
| INT1 | PA27 | Physically available, not used by this firmware |
| INT3 | PB26 | Gyroscope data-ready IRQ |

The onboard W25Q128 shares SPI1 on PB7/PB8/PB9. Its `PB6/FLASH_CS` pin is
configured as a high output even though this template does not use the Flash.
Do not release or leave PB6 floating while BMI088 uses SPI1, otherwise the
Flash can contend for MISO and corrupt sensor reads.

Route SCLK, MOSI and MISO as a compact SPI group. The clock trace is the most
sensitive; keep its length close to the data traces and avoid routing beside
motor/PWM wiring. Each CS line should be short and must be high during reset.
VCC/GND integrity and decoupling are more important than exact length matching
at the configured 4 MHz SPI rate.

## User Interface And Communication

| Function | Pin(s) |
| --- | --- |
| OLED I2C0 SDA / SCL | PA0 / PA1 |
| KEY1 / KEY2 / KEY3 / KEY4 | PA17 / PB18 / PA21 / PA23 |
| LED1 / LED2 | PA15 / PA22 (current board only populates LED2) |
| Active-high buzzer | PA2 |
| UART0 TX / RX | PA10 / PA11 |
| UART1 TX / RX | PA8 / PA9 |
| SWDIO / SWCLK | PA19 / PA20 |

## Timers

| Resource | Use |
| --- | --- |
| TIMA0 | Dual motor PWM |
| TIMA1 | 10 ms encoder speed sampling |
| TIMG0 | 1 MHz IMU timestamp |
| SysTick | FreeRTOS only |

PB2, PB3, PB15 and PB16 are not allocated by the template. PB6 is reserved
only to keep the onboard SPI Flash deselected.
UART2 is also free for a future module. Re-check package pinmux constraints in
SysConfig before assigning any released pin.
