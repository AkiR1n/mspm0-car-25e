#ifndef SOURCES_E25_DIAG_PROTOCOL_H_
#define SOURCES_E25_DIAG_PROTOCOL_H_

#include <stddef.h>
#include <stdint.h>

#define E25_DIAG_VERSION 1u
#define E25_DIAG_MAGIC 0xE2u
#define E25_DIAG_MAX_PAYLOAD 272u
#define E25_DIAG_MAX_RAW_FRAME (12u + E25_DIAG_MAX_PAYLOAD + 2u)
#define E25_DIAG_MAX_ENCODED_FRAME (E25_DIAG_MAX_RAW_FRAME + 4u)

typedef enum {
    E25_DIAG_DEVICE_CAR = 1,
    E25_DIAG_DEVICE_GIMBAL = 2,
    E25_DIAG_DEVICE_VISION = 3,
} e25_diag_device_t;

typedef enum {
    E25_DIAG_MESSAGE_HELLO = 1,
    E25_DIAG_MESSAGE_CAR_TELEMETRY = 16,
    E25_DIAG_MESSAGE_CAR_TRAJECTORY_TUNING = 17,
    E25_DIAG_MESSAGE_GIMBAL_TELEMETRY = 32,
    E25_DIAG_MESSAGE_ACK = 240,
    E25_DIAG_MESSAGE_NACK = 241,
} e25_diag_message_type_t;

typedef struct {
    uint8_t device;
    uint8_t message_type;
    uint16_t sequence;
    uint32_t timestamp_ms;
    uint16_t payload_length;
    uint8_t payload[E25_DIAG_MAX_PAYLOAD];
} e25_diag_message_t;

uint16_t E25Diag_Crc16(const uint8_t *data, size_t length);
size_t E25Diag_EncodeFrame(uint8_t device,
                           uint8_t message_type,
                           uint16_t sequence,
                           uint32_t timestamp_ms,
                           const uint8_t *payload,
                           uint16_t payload_length,
                           uint8_t *frame,
                           size_t frame_capacity);
uint8_t E25Diag_DecodeFrame(const uint8_t *frame,
                            size_t frame_length,
                            e25_diag_message_t *message);

#endif /* SOURCES_E25_DIAG_PROTOCOL_H_ */
