#include "bmi088_imu.h"

#include <string.h>

#include "bmi088_drv.h"

const bmi088_imu_config_t BMI088_IMU_CONFIG_DEFAULT = {
    .warmup_ms = 1000u,
    .bias_sample_ms = 5000u,
    .bias_std_limit_dps = 0.15f,
    .bias_abs_limit_dps = 2.0f,
    .accel_sign = {1, 1, 1},
    .gyro_sign = {1, 1, -1},
    .gyro_scale = {1.0f, 1.0f, 0.9882550f},
};

static float AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static void ResetBiasWindow(bmi088_imu_t *imu)
{
    uint8_t axis;

    imu->bias_sample_count = 0u;
    imu->bias_elapsed_ms = 0u;
    imu->nominal_z_bias_sum = 0.0f;
    imu->bias_max_abs_dps = 0.0f;
    for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
        imu->bias_sum[axis] = 0.0f;
        imu->bias_sum_sq[axis] = 0.0f;
    }
}

static void NormalizeConfig(bmi088_imu_config_t *config)
{
    uint8_t axis;

    if (config->warmup_ms == 0u) {
        config->warmup_ms = BMI088_IMU_CONFIG_DEFAULT.warmup_ms;
    }
    if (config->bias_sample_ms == 0u) {
        config->bias_sample_ms = BMI088_IMU_CONFIG_DEFAULT.bias_sample_ms;
    }
    if (config->bias_std_limit_dps <= 0.0f) {
        config->bias_std_limit_dps =
            BMI088_IMU_CONFIG_DEFAULT.bias_std_limit_dps;
    }
    if (config->bias_abs_limit_dps <= 0.0f) {
        config->bias_abs_limit_dps =
            BMI088_IMU_CONFIG_DEFAULT.bias_abs_limit_dps;
    }
    for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
        config->accel_sign[axis] =
            (config->accel_sign[axis] < 0) ? -1 : 1;
        config->gyro_sign[axis] =
            (config->gyro_sign[axis] < 0) ? -1 : 1;
        if (config->gyro_scale[axis] <= 0.0f) {
            config->gyro_scale[axis] = 1.0f;
        }
    }
}

static uint8_t BiasWindowQualityOk(bmi088_imu_t *imu,
                                   const float mean[BMI088_IMU_AXIS_COUNT])
{
    const float limit_sq = imu->config.bias_std_limit_dps *
                           imu->config.bias_std_limit_dps;
    uint8_t axis;

    for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
        float variance =
            (imu->bias_sum_sq[axis] / (float)imu->bias_sample_count) -
            (mean[axis] * mean[axis]);

        if (variance < 0.0f) {
            variance = 0.0f;
        }
        imu->gyro_bias_stddev_dps[axis] = __builtin_sqrtf(variance);
        if (variance > limit_sq) {
            return 0u;
        }
    }
    return (imu->bias_max_abs_dps <= imu->config.bias_abs_limit_dps) ?
        1u : 0u;
}

int Bmi088Imu_Init(bmi088_imu_t *imu, const bmi088_imu_config_t *config)
{
    int result;

    if (imu == NULL) {
        return -1;
    }
    memset(imu, 0, sizeof(*imu));
    imu->config = (config != NULL) ? *config : BMI088_IMU_CONFIG_DEFAULT;
    NormalizeConfig(&imu->config);
    memcpy(imu->gyro_scale,
           imu->config.gyro_scale,
           sizeof(imu->gyro_scale));

    result = Bmi088_Init();
    if (result != 0) {
        return result;
    }
    imu->initialized = 1u;
    imu->sensor_ready = 1u;
    ResetBiasWindow(imu);
    return 0;
}

int Bmi088Imu_Update(bmi088_imu_t *imu,
                     uint32_t dt_us,
                     uint32_t timestamp_us,
                     uint32_t sequence)
{
    bmi088_sample_t sample;
    float nominal[BMI088_IMU_AXIS_COUNT];
    float scaled[BMI088_IMU_AXIS_COUNT];
    uint32_t accumulated_us;
    uint32_t dt_ms;
    uint8_t axis;
    int result;

    if ((imu == NULL) || (imu->initialized == 0u)) {
        return -1;
    }

    accumulated_us = dt_us + imu->uptime_us_remainder;
    dt_ms = accumulated_us / 1000u;
    imu->uptime_us_remainder = accumulated_us % 1000u;
    imu->uptime_ms += dt_ms;

    result = Bmi088_ReadRaw(&sample);
    imu->sample_last_status = result;
    if (result != 0) {
        imu->sample_valid = 0u;
        imu->ready = 0u;
        ++imu->sample_read_error_count;
        return result;
    }

    imu->sample_valid = 1u;
    imu->sample_timestamp_us = timestamp_us;
    imu->sample_sequence = sequence;
    imu->sample_dt_us = dt_us;
    ++imu->sample_read_count;
    imu->sensor_ready = sample.ready;
    if (sample.temperature_valid != 0u) {
        imu->temperature_c = sample.temperature_c;
        imu->temperature_valid = 1u;
    }

    for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
        imu->accel_raw[axis] = sample.accel_raw[axis];
        imu->gyro_raw[axis] = sample.gyro_raw[axis];
        imu->accel_mps2[axis] = sample.accel_mps2[axis] *
                                (float)imu->config.accel_sign[axis];
        nominal[axis] = sample.gyro_dps[axis] *
                        (float)imu->config.gyro_sign[axis];
        scaled[axis] = nominal[axis] * imu->config.gyro_scale[axis];
        imu->gyro_raw_dps[axis] = nominal[axis];
        imu->gyro_scale[axis] = imu->config.gyro_scale[axis];
    }

    if (imu->bias_committed == 0u) {
        float max_abs = 0.0f;

        imu->ready = 0u;
        imu->stable = 0u;
        if (imu->uptime_ms < imu->config.warmup_ms) {
            return 0;
        }

        for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
            float value_abs = AbsFloat(scaled[axis]);

            imu->bias_sum[axis] += scaled[axis];
            imu->bias_sum_sq[axis] += scaled[axis] * scaled[axis];
            if (value_abs > max_abs) {
                max_abs = value_abs;
            }
        }
        if (max_abs > imu->bias_max_abs_dps) {
            imu->bias_max_abs_dps = max_abs;
        }
        imu->nominal_z_bias_sum += nominal[2];
        ++imu->bias_sample_count;
        imu->bias_elapsed_ms += dt_ms;

        if ((imu->bias_elapsed_ms >= imu->config.bias_sample_ms) &&
            (imu->bias_sample_count != 0u)) {
            float mean[BMI088_IMU_AXIS_COUNT];
            const float inv_count = 1.0f / (float)imu->bias_sample_count;

            for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
                mean[axis] = imu->bias_sum[axis] * inv_count;
            }
            if (BiasWindowQualityOk(imu, mean) != 0u) {
                memcpy(imu->gyro_bias_dps, mean, sizeof(mean));
                imu->gyro_z_nominal_bias_dps =
                    imu->nominal_z_bias_sum * inv_count;
                imu->bias_committed = 1u;
                imu->stable = 1u;
                imu->ready = sample.ready;
                imu->bias_source = BMI088_IMU_BIAS_STARTUP;
            } else {
                ++imu->bias_retry_count;
                ResetBiasWindow(imu);
            }
        }
        return 0;
    }

    for (axis = 0u; axis < BMI088_IMU_AXIS_COUNT; ++axis) {
        imu->gyro_dps[axis] = scaled[axis] - imu->gyro_bias_dps[axis];
    }
    imu->gyro_z_nominal_dps = nominal[2] - imu->gyro_z_nominal_bias_dps;
    imu->ready = sample.ready;
    if (imu->ready != 0u) {
        const float dt_s = (float)dt_us / 1000000.0f;

        imu->yaw_unwrapped_deg += imu->gyro_dps[2] * dt_s;
        imu->yaw_nominal_unwrapped_deg +=
            imu->gyro_z_nominal_dps * dt_s;
    }
    return 0;
}

int Bmi088Imu_UpdateTemperature(bmi088_imu_t *imu)
{
    float temperature_c;
    int result;

    if ((imu == NULL) || (imu->initialized == 0u)) {
        return -1;
    }
    result = Bmi088_ReadTemperature(&temperature_c);
    imu->temperature_last_status = result;
    if (result != 0) {
        ++imu->temperature_read_error_count;
        return result;
    }
    imu->temperature_c = temperature_c;
    imu->temperature_valid = 1u;
    return 0;
}

void Bmi088Imu_ApplyZBiasStep(bmi088_imu_t *imu,
                              float scaled_step_dps,
                              float nominal_step_dps,
                              bmi088_imu_bias_source_t source)
{
    if ((imu == NULL) || (imu->bias_committed == 0u)) {
        return;
    }
    imu->gyro_bias_dps[2] += scaled_step_dps;
    imu->gyro_z_nominal_bias_dps += nominal_step_dps;
    imu->gyro_dps[2] -= scaled_step_dps;
    imu->gyro_z_nominal_dps -= nominal_step_dps;
    imu->bias_source = source;
}

float Bmi088Imu_EffectiveSensitivity(const bmi088_imu_t *imu)
{
    if ((imu == NULL) || (imu->gyro_scale[2] <= 0.0f)) {
        return BMI088_IMU_NOMINAL_GYRO_SENS_LSB_PER_DPS;
    }
    return BMI088_IMU_NOMINAL_GYRO_SENS_LSB_PER_DPS /
           imu->gyro_scale[2];
}

const char *Bmi088Imu_BiasSourceName(bmi088_imu_bias_source_t source)
{
    switch (source) {
    case BMI088_IMU_BIAS_STARTUP:
        return "startup";
    case BMI088_IMU_BIAS_AUTO:
        return "auto";
    case BMI088_IMU_BIAS_MANUAL:
        return "manual";
    case BMI088_IMU_BIAS_NONE:
    default:
        return "none";
    }
}
