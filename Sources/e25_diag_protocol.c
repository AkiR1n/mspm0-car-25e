#include "e25_diag_protocol.h"

#include <string.h>

static void WriteU16(uint8_t *target, uint16_t value)
{
    target[0] = (uint8_t)(value & 0xFFu);
    target[1] = (uint8_t)(value >> 8u);
}

static void WriteU32(uint8_t *target, uint32_t value)
{
    target[0] = (uint8_t)(value & 0xFFu);
    target[1] = (uint8_t)((value >> 8u) & 0xFFu);
    target[2] = (uint8_t)((value >> 16u) & 0xFFu);
    target[3] = (uint8_t)(value >> 24u);
}

static uint16_t ReadU16(const uint8_t *source)
{
    return (uint16_t)((uint16_t)source[0] |
                      ((uint16_t)source[1] << 8u));
}

static uint32_t ReadU32(const uint8_t *source)
{
    return (uint32_t)source[0] |
           ((uint32_t)source[1] << 8u) |
           ((uint32_t)source[2] << 16u) |
           ((uint32_t)source[3] << 24u);
}

uint16_t E25Diag_Crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;

    if (data == NULL) {
        return crc;
    }
    for (size_t index = 0u; index < length; ++index) {
        crc ^= (uint16_t)data[index] << 8u;
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            crc = ((crc & 0x8000u) != 0u)
                      ? (uint16_t)((crc << 1u) ^ 0x1021u)
                      : (uint16_t)(crc << 1u);
        }
    }
    return crc;
}

static size_t CobsEncode(const uint8_t *input,
                         size_t input_length,
                         uint8_t *output,
                         size_t output_capacity)
{
    size_t read_index = 0u;
    size_t write_index = 1u;
    size_t code_index = 0u;
    uint8_t code = 1u;

    if ((input == NULL) || (output == NULL) || (output_capacity == 0u)) {
        return 0u;
    }
    while (read_index < input_length) {
        if (input[read_index] == 0u) {
            if (code_index >= output_capacity) {
                return 0u;
            }
            output[code_index] = code;
            code = 1u;
            code_index = write_index++;
            if (write_index > output_capacity) {
                return 0u;
            }
            ++read_index;
        } else {
            if (write_index >= output_capacity) {
                return 0u;
            }
            output[write_index++] = input[read_index++];
            ++code;
            if (code == 0xFFu) {
                if (code_index >= output_capacity) {
                    return 0u;
                }
                output[code_index] = code;
                code = 1u;
                code_index = write_index++;
                if (write_index > output_capacity) {
                    return 0u;
                }
            }
        }
    }
    if (code_index >= output_capacity) {
        return 0u;
    }
    output[code_index] = code;
    return write_index;
}

static size_t CobsDecode(const uint8_t *input,
                         size_t input_length,
                         uint8_t *output,
                         size_t output_capacity)
{
    size_t read_index = 0u;
    size_t write_index = 0u;

    while (read_index < input_length) {
        const uint8_t code = input[read_index++];

        if (code == 0u) {
            return 0u;
        }
        for (uint8_t offset = 1u; offset < code; ++offset) {
            if ((read_index >= input_length) ||
                (write_index >= output_capacity)) {
                return 0u;
            }
            output[write_index++] = input[read_index++];
        }
        if ((code != 0xFFu) && (read_index < input_length)) {
            if (write_index >= output_capacity) {
                return 0u;
            }
            output[write_index++] = 0u;
        }
    }
    return write_index;
}

size_t E25Diag_EncodeFrame(uint8_t device,
                           uint8_t message_type,
                           uint16_t sequence,
                           uint32_t timestamp_ms,
                           const uint8_t *payload,
                           uint16_t payload_length,
                           uint8_t *frame,
                           size_t frame_capacity)
{
    uint8_t raw[E25_DIAG_MAX_RAW_FRAME];
    size_t raw_length;
    size_t encoded_length;
    uint16_t crc;

    if ((frame == NULL) ||
        (payload_length > E25_DIAG_MAX_PAYLOAD) ||
        ((payload_length != 0u) && (payload == NULL)) ||
        (frame_capacity < 3u)) {
        return 0u;
    }

    raw[0] = E25_DIAG_MAGIC;
    raw[1] = E25_DIAG_VERSION;
    raw[2] = device;
    raw[3] = message_type;
    WriteU16(&raw[4], sequence);
    WriteU32(&raw[6], timestamp_ms);
    WriteU16(&raw[10], payload_length);
    if (payload_length != 0u) {
        memcpy(&raw[12], payload, payload_length);
    }
    raw_length = 12u + payload_length;
    crc = E25Diag_Crc16(raw, raw_length);
    WriteU16(&raw[raw_length], crc);
    raw_length += 2u;

    frame[0] = 0u;
    encoded_length = CobsEncode(raw, raw_length,
                               &frame[1], frame_capacity - 2u);
    if (encoded_length == 0u) {
        return 0u;
    }
    frame[encoded_length + 1u] = 0u;
    return encoded_length + 2u;
}

uint8_t E25Diag_DecodeFrame(const uint8_t *frame,
                            size_t frame_length,
                            e25_diag_message_t *message)
{
    uint8_t raw[E25_DIAG_MAX_RAW_FRAME];
    size_t raw_length;
    uint16_t payload_length;
    uint16_t expected_crc;

    if ((frame == NULL) || (message == NULL) ||
        (frame_length < 4u) ||
        (frame[0] != 0u) || (frame[frame_length - 1u] != 0u)) {
        return 0u;
    }
    raw_length = CobsDecode(&frame[1], frame_length - 2u,
                           raw, sizeof(raw));
    if ((raw_length < 14u) ||
        (raw[0] != E25_DIAG_MAGIC) ||
        (raw[1] != E25_DIAG_VERSION)) {
        return 0u;
    }
    payload_length = ReadU16(&raw[10]);
    if ((payload_length > E25_DIAG_MAX_PAYLOAD) ||
        (raw_length != (size_t)(14u + payload_length))) {
        return 0u;
    }
    expected_crc = ReadU16(&raw[12u + payload_length]);
    if (E25Diag_Crc16(raw, 12u + payload_length) != expected_crc) {
        return 0u;
    }

    message->device = raw[2];
    message->message_type = raw[3];
    message->sequence = ReadU16(&raw[4]);
    message->timestamp_ms = ReadU32(&raw[6]);
    message->payload_length = payload_length;
    if (payload_length != 0u) {
        memcpy(message->payload, &raw[12], payload_length);
    }
    return 1u;
}
