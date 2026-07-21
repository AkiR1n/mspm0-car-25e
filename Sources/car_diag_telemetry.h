#ifndef SOURCES_CAR_DIAG_TELEMETRY_H_
#define SOURCES_CAR_DIAG_TELEMETRY_H_

#include <stddef.h>
#include <stdint.h>

#include "app_state.h"

#define CAR_DIAG_TELEMETRY_PAYLOAD_SIZE 181u
#define CAR_DIAG_TRAJECTORY_TUNING_PAYLOAD_SIZE 80u

size_t CarDiagTelemetry_Encode(const app_state_snapshot_t *state,
                               uint8_t *payload,
                               size_t payload_capacity);
size_t CarDiagTrajectoryTuning_Encode(const car_tuning_t *tuning,
                                      uint8_t *payload,
                                      size_t payload_capacity);

#endif /* SOURCES_CAR_DIAG_TELEMETRY_H_ */
