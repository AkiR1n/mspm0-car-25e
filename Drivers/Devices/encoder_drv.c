#include "encoder_drv.h"

#include <stddef.h>

#include "wrap_math.h"

static encoder_t *s_encoders[2];

void Encoder_Init(encoder_t *encoder, const encoder_cfg_t *cfg)
{
    if ((encoder == NULL) || (cfg == NULL)) {
        return;
    }

    EncoderHal_Init();

    encoder->cfg = *cfg;
    if ((encoder->cfg.direction_sign > -1e-6f) &&
        (encoder->cfg.direction_sign < 1e-6f)) {
        encoder->cfg.direction_sign = 1.0f;
    }
    encoder->last_raw_count = 0u;
    encoder->count = 0;
    encoder->speed_rps = 0.0f;
    encoder->speed_mps = 0.0f;
    s_encoders[cfg->hal_id] = encoder;
}

void Encoder_OnEdgeIRQ(void)
{
    EncoderHal_HandleGpioIRQ();
}

void Encoder_OnSampleTick(void)
{
    EncoderHal_OnSampleTick();

    for (uint32_t i = 0; i < 2u; ++i) {
        int32_t raw_delta;
        int64_t logical_delta;
        uint32_t raw_count;
        float circumference_m;
        encoder_t *encoder = s_encoders[i];

        if (encoder == NULL) {
            continue;
        }

        raw_count = EncoderHal_GetCount(encoder->cfg.hal_id);
        raw_delta = WrapMath_CounterDeltaU32(raw_count,
                                             encoder->last_raw_count);
        encoder->last_raw_count = raw_count;
        logical_delta = (encoder->cfg.direction_sign < 0.0f)
                            ? -(int64_t)raw_delta
                            : (int64_t)raw_delta;
        encoder->count += logical_delta;

        if ((encoder->cfg.pulses_per_revolution == 0u) ||
            (encoder->cfg.sample_period_s <= 0.0f)) {
            encoder->speed_rps = 0.0f;
            encoder->speed_mps = 0.0f;
            continue;
        }

        encoder->speed_rps =
            (float)logical_delta /
            ((float)encoder->cfg.pulses_per_revolution * encoder->cfg.sample_period_s);
        circumference_m = 2.0f * 3.14159265f * encoder->cfg.wheel_radius_m;
        encoder->speed_mps = encoder->speed_rps * circumference_m;
    }
}

float Encoder_GetSpeedMps(const encoder_t *encoder)
{
    if (encoder == NULL) {
        return 0.0f;
    }
    return encoder->speed_mps;
}

float Encoder_GetSpeedRps(const encoder_t *encoder)
{
    if (encoder == NULL) {
        return 0.0f;
    }
    return encoder->speed_rps;
}

int64_t Encoder_GetCount(const encoder_t *encoder)
{
    if (encoder == NULL) {
        return 0;
    }
    return encoder->count;
}
