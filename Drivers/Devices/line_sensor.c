#include "line_sensor.h"

#include <string.h>

#include "line_observation.h"
#include "ti_msp_dl_config.h"

#define LINE_SENSOR_COUNT 7u

typedef struct {
    GPIO_Regs *port;
    uint32_t pin;
    IOMUX_PINCM iomux;
} line_pin_t;

static const line_pin_t k_pins[LINE_SENSOR_COUNT] = {
    {GPIO_TRM_PIN_OUT1_PORT, GPIO_TRM_PIN_OUT1_PIN, GPIO_TRM_PIN_OUT1_IOMUX},
    {GPIO_TRM_PIN_OUT2_PORT, GPIO_TRM_PIN_OUT2_PIN, GPIO_TRM_PIN_OUT2_IOMUX},
    {GPIO_TRM_PIN_OUT3_PORT, GPIO_TRM_PIN_OUT3_PIN, GPIO_TRM_PIN_OUT3_IOMUX},
    {GPIO_TRM_PIN_OUT4_PORT, GPIO_TRM_PIN_OUT4_PIN, GPIO_TRM_PIN_OUT4_IOMUX},
    {GPIO_TRM_PIN_OUT5_PORT, GPIO_TRM_PIN_OUT5_PIN, GPIO_TRM_PIN_OUT5_IOMUX},
    {GPIO_TRM_PIN_OUT6_PORT, GPIO_TRM_PIN_OUT6_PIN, GPIO_TRM_PIN_OUT6_IOMUX},
    {GPIO_TRM_PIN_OUT7_PORT, GPIO_TRM_PIN_OUT7_PIN, GPIO_TRM_PIN_OUT7_IOMUX},
};

void LineSensor_Init(line_sensor_t *sensor, const line_sensor_config_t *config) {
    uint32_t index;

    if ((sensor == NULL) || (config == NULL)) {
        return;
    }

    memset(sensor, 0, sizeof(*sensor));
    sensor->config = *config;
    sensor->config.active_high = (sensor->config.active_high != 0u) ? 1u : 0u;
    sensor->config.position_sign = (sensor->config.position_sign < 0) ? -1 : 1;

    for (index = 0u; index < LINE_SENSOR_COUNT; ++index) {
        DL_GPIO_initDigitalInputFeatures(k_pins[index].iomux, DL_GPIO_INVERSION_DISABLE,
                                         DL_GPIO_RESISTOR_PULL_UP, DL_GPIO_HYSTERESIS_ENABLE,
                                         DL_GPIO_WAKEUP_DISABLE);
    }
}

void LineSensor_Refresh(line_sensor_t *sensor) {
    line_observation_t observation;
    uint32_t index;

    if (sensor == NULL) {
        return;
    }

    sensor->raw_bits = 0u;
    sensor->bits = 0u;
    sensor->active_count = 0u;

    for (index = 0u; index < LINE_SENSOR_COUNT; ++index) {
        const uint8_t raw =
            (DL_GPIO_readPins(k_pins[index].port, k_pins[index].pin) != 0u) ? 1u : 0u;
        const uint8_t active = sensor->config.active_high ? raw : (uint8_t)!raw;

        sensor->raw_bits |= (uint8_t)(raw << index);
        if (active != 0u) {
            sensor->bits |= (uint8_t)(1u << index);
        }
    }

    observation = LineObservation_FromBits(sensor->bits,
                                           sensor->config.position_sign);
    sensor->active_count = observation.active_count;
    sensor->span_pitches = observation.span_pitches;
    sensor->contiguous = observation.contiguous;
    sensor->position_normalized = observation.position_normalized;
    sensor->detected = (observation.active_count != 0u) ? 1u : 0u;
    sensor->position = (int16_t)(observation.position_normalized * 30.0f);
}
