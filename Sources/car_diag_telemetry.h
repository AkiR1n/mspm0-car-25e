#ifndef SOURCES_CAR_DIAG_TELEMETRY_H_
#define SOURCES_CAR_DIAG_TELEMETRY_H_

#include <stddef.h>
#include <stdint.h>

#include "app_state.h"

#define CAR_DIAG_TELEMETRY_PAYLOAD_SIZE 205u

size_t CarDiagTelemetry_Encode(const app_state_snapshot_t *state,
                               uint8_t *payload,
                               size_t payload_capacity);

#endif /* SOURCES_CAR_DIAG_TELEMETRY_H_ */
