#include "bmi088_yaw_pipeline.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#define BMI088_DEFAULT_DT_US             2500u
#define BMI088_MAX_DT_US                 50000u
#define BMI088_STALE_US                  7500u
#define BMI088_TEMPERATURE_PERIOD_US     1000000u
#define BMI088_PUBLISH_PERIOD_US         10000u
#define BMI088_GYRO_Z_ABS_MAX_DPS        450.0f
#define BMI088_STILL_GYRO_Z_MAX_DPS      0.35f
#define BMI088_STILL_GYRO_NORM_MAX_DPS   0.50f
#define BMI088_STILL_GYRO_STD_MAX_DPS    0.12f
#define BMI088_STILL_HOLD_US              1500000u
#define BMI088_STILL_GYRO_RELEASE_DPS     1.50f
#define BMI088_STILL_NORM_RELEASE_DPS     2.00f
#define BMI088_STILL_REJECT_GRACE_US      25000u
#define BMI088_AUTO_BIAS_TAU_US           20000000.0f
#define BMI088_AUTO_BIAS_STEP_MAX_DPS     0.00005f
#define BMI088_ACCEL_NORM_MIN_SQ          (8.30f * 8.30f)
#define BMI088_ACCEL_NORM_MAX_SQ          (11.30f * 11.30f)

static float AbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float ClampFloat(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

static float WrapYaw(float yaw_deg)
{
    while (yaw_deg > 180.0f) {
        yaw_deg -= 360.0f;
    }
    while (yaw_deg < -180.0f) {
        yaw_deg += 360.0f;
    }
    return yaw_deg;
}

static float StddevFromSums(float sum, float sum_sq, uint32_t count)
{
    float mean;
    float variance;

    if (count == 0u) {
        return 0.0f;
    }
    mean = sum / (float)count;
    variance = (sum_sq / (float)count) - (mean * mean);
    if (variance < 0.0f) {
        variance = 0.0f;
    }
    return __builtin_sqrtf(variance);
}

static uint8_t AccelNormIsStatic(const bmi088_imu_t *imu)
{
    float norm_sq = (imu->accel_mps2[0] * imu->accel_mps2[0]) +
                    (imu->accel_mps2[1] * imu->accel_mps2[1]) +
                    (imu->accel_mps2[2] * imu->accel_mps2[2]);

    return ((norm_sq >= BMI088_ACCEL_NORM_MIN_SQ) &&
            (norm_sq <= BMI088_ACCEL_NORM_MAX_SQ)) ? 1u : 0u;
}

static uint8_t UpdateStationary(bmi088_yaw_pipeline_t *pipeline,
                                uint32_t dt_us)
{
    const bmi088_imu_t *imu = &pipeline->imu;
    const float gyro_z = imu->gyro_dps[2];
    const float gyro_norm_sq =
        (imu->gyro_dps[0] * imu->gyro_dps[0]) +
        (imu->gyro_dps[1] * imu->gyro_dps[1]) +
        (imu->gyro_dps[2] * imu->gyro_dps[2]);
    uint8_t reject_flags = 0u;

    if (pipeline->stationary_allowed == 0u) {
        reject_flags |= BMI088_STILL_REJECT_EXTERNAL;
    }
    if (AbsFloat(gyro_z) > BMI088_STILL_GYRO_Z_MAX_DPS) {
        reject_flags |= BMI088_STILL_REJECT_GYRO_Z;
    }
    if (gyro_norm_sq > (BMI088_STILL_GYRO_NORM_MAX_DPS *
                        BMI088_STILL_GYRO_NORM_MAX_DPS)) {
        reject_flags |= BMI088_STILL_REJECT_GYRO_NORM;
    }
    if (AccelNormIsStatic(imu) == 0u) {
        reject_flags |= BMI088_STILL_REJECT_ACCEL_NORM;
    }

    if (reject_flags != 0u) {
        const uint8_t gyro_only =
            ((reject_flags &
              (uint8_t)~(BMI088_STILL_REJECT_GYRO_Z |
                         BMI088_STILL_REJECT_GYRO_NORM)) == 0u) ? 1u : 0u;
        const uint8_t hard_motion =
            ((AbsFloat(gyro_z) > BMI088_STILL_GYRO_RELEASE_DPS) ||
             (gyro_norm_sq > (BMI088_STILL_NORM_RELEASE_DPS *
                              BMI088_STILL_NORM_RELEASE_DPS))) ? 1u : 0u;

        if ((pipeline->stationary != 0u) && (gyro_only != 0u) &&
            (hard_motion == 0u)) {
            uint32_t remaining = BMI088_STILL_REJECT_GRACE_US -
                                 pipeline->still_motion_reject_us;

            pipeline->still_motion_reject_us +=
                (dt_us < remaining) ? dt_us : remaining;
            pipeline->stationary_reject_flags = reject_flags;
            if (pipeline->still_motion_reject_us <
                BMI088_STILL_REJECT_GRACE_US) {
                return 1u;
            }
        }

        pipeline->still_hold_us = 0u;
        pipeline->still_motion_reject_us = 0u;
        pipeline->still_sample_count = 0u;
        pipeline->still_gyro_sum = 0.0f;
        pipeline->still_gyro_sum_sq = 0.0f;
        pipeline->stationary_reject_flags = reject_flags;
        return 0u;
    }

    pipeline->still_motion_reject_us = 0u;
    if (pipeline->still_hold_us < BMI088_STILL_HOLD_US) {
        uint32_t remaining = BMI088_STILL_HOLD_US -
                             pipeline->still_hold_us;
        pipeline->still_hold_us += (dt_us < remaining) ? dt_us : remaining;
    }
    pipeline->still_gyro_sum += gyro_z;
    pipeline->still_gyro_sum_sq += gyro_z * gyro_z;
    ++pipeline->still_sample_count;

    if ((pipeline->still_hold_us >= BMI088_STILL_HOLD_US) &&
        (StddevFromSums(pipeline->still_gyro_sum,
                        pipeline->still_gyro_sum_sq,
                        pipeline->still_sample_count) <=
         BMI088_STILL_GYRO_STD_MAX_DPS)) {
        pipeline->stationary_reject_flags = 0u;
        return 1u;
    }
    if (pipeline->still_hold_us >= BMI088_STILL_HOLD_US) {
        pipeline->stationary_reject_flags |=
            BMI088_STILL_REJECT_VARIANCE;
    }
    return 0u;
}

static uint32_t BuildFaultFlags(const bmi088_yaw_pipeline_t *pipeline,
                                uint8_t published_ready,
                                uint32_t sample_age_us,
                                float yaw_deg)
{
    uint32_t flags = 0u;

    if (published_ready == 0u) {
        flags |= BMI088_YAW_FAULT_NOT_READY;
    }
    if (pipeline->imu.stable == 0u) {
        flags |= BMI088_YAW_FAULT_NOT_STABLE;
    }
    if (pipeline->imu.bias_committed == 0u) {
        flags |= BMI088_YAW_FAULT_BIAS_PENDING;
    }
    if (!((yaw_deg >= -181.0f) && (yaw_deg <= 181.0f))) {
        flags |= BMI088_YAW_FAULT_YAW_INVALID;
    }
    if (pipeline->imu.gyro_dps[2] != pipeline->imu.gyro_dps[2]) {
        flags |= BMI088_YAW_FAULT_GYRO_INVALID;
    } else if (AbsFloat(pipeline->imu.gyro_dps[2]) >
               BMI088_GYRO_Z_ABS_MAX_DPS) {
        flags |= BMI088_YAW_FAULT_GYRO_SATURATED;
    }
    if ((pipeline->imu.sample_valid == 0u) ||
        (sample_age_us > BMI088_STALE_US)) {
        flags |= BMI088_YAW_FAULT_SAMPLE_STALE;
    }
    if (pipeline->window_dt_invalid != 0u) {
        flags |= BMI088_YAW_FAULT_DT_INVALID;
    }
    if (pipeline->window_sequence_gap != 0u) {
        flags |= BMI088_YAW_FAULT_SEQUENCE_GAP;
    }
    if (pipeline->window_drdy_timeout != 0u) {
        flags |= BMI088_YAW_FAULT_DRDY_TIMEOUT;
    }
    if (pipeline->window_read_error != 0u) {
        flags |= BMI088_YAW_FAULT_READ_ERROR;
    }
    if (pipeline->window_acquisition_overrun != 0u) {
        flags |= BMI088_YAW_FAULT_ACQ_OVERRUN;
    }
    if (pipeline->fusion.angular_rate_recovery != 0u) {
        flags |= BMI088_YAW_FAULT_ATTITUDE_RECOVERY;
    }
    return flags;
}

static void ClearWindowFaults(bmi088_yaw_pipeline_t *pipeline)
{
    pipeline->window_sequence_gap = 0u;
    pipeline->window_drdy_timeout = 0u;
    pipeline->window_read_error = 0u;
    pipeline->window_acquisition_overrun = 0u;
    pipeline->window_dt_invalid = 0u;
}

static void Publish(bmi088_yaw_pipeline_t *pipeline, uint32_t now_us)
{
    bmi088_yaw_output_t output;
    uint32_t sample_age_us = UINT32_MAX;
    uint8_t published_ready;
    float final_unwrapped = 0.0f;
    float final_wrapped = 0.0f;

    if ((pipeline->imu.sample_valid != 0u) &&
        (pipeline->imu.sample_timestamp_us != 0u)) {
        sample_age_us = now_us - pipeline->imu.sample_timestamp_us;
    }

    if (pipeline->fusion_active != 0u) {
        XioFusionYaw_Publish(&pipeline->fusion);
        pipeline->fusion_raw_yaw_unwrapped_deg =
            pipeline->fusion.yaw_unwrapped_deg;
        if (pipeline->stationary != 0u) {
            if (pipeline->heading_hold_active == 0u) {
                pipeline->heading_hold_deg =
                    pipeline->fusion_raw_yaw_unwrapped_deg +
                    pipeline->heading_offset_deg;
                pipeline->heading_hold_active = 1u;
            }
            pipeline->heading_offset_deg =
                pipeline->heading_hold_deg -
                pipeline->fusion_raw_yaw_unwrapped_deg;
        } else {
            pipeline->heading_hold_active = 0u;
        }
        final_unwrapped = pipeline->fusion_raw_yaw_unwrapped_deg +
                          pipeline->heading_offset_deg;
        final_wrapped = WrapYaw(final_unwrapped);
    }

    published_ready = ((pipeline->fusion_active != 0u) &&
                       (pipeline->fusion.ready != 0u)) ? 1u : 0u;
    if ((sample_age_us > BMI088_STALE_US) ||
        (pipeline->window_dt_invalid != 0u) ||
        (pipeline->window_sequence_gap != 0u) ||
        (pipeline->window_drdy_timeout != 0u) ||
        (pipeline->window_read_error != 0u) ||
        (pipeline->window_acquisition_overrun != 0u)) {
        published_ready = 0u;
    }

    memset(&output, 0, sizeof(output));
    output.sample_timestamp_us = pipeline->imu.sample_timestamp_us;
    output.sample_sequence = pipeline->imu.sample_sequence;
    output.sample_dt_us = pipeline->imu.sample_dt_us;
    output.sample_age_us = sample_age_us;
    output.drdy_count = pipeline->drdy_count;
    output.lost_sample_count = pipeline->lost_sample_count;
    output.drdy_timeout_count = pipeline->drdy_timeout_count;
    output.read_error_count = pipeline->imu.sample_read_error_count;
    output.acquisition_overrun_count = pipeline->acquisition_overrun_count;
    output.ready = published_ready;
    output.stable = pipeline->imu.stable;
    output.bias_committed = pipeline->imu.bias_committed;
    output.stationary = pipeline->stationary;
    output.stationary_reject_flags = pipeline->stationary_reject_flags;
    output.fusion_startup = pipeline->fusion.startup;
    output.fusion_angular_rate_recovery =
        pipeline->fusion.angular_rate_recovery;
    output.fusion_acceleration_recovery =
        pipeline->fusion.acceleration_recovery;
    output.fusion_accelerometer_ignored =
        pipeline->fusion.accelerometer_ignored;
    output.yaw_deg = final_wrapped;
    output.yaw_unwrapped_deg = final_unwrapped;
    output.fusion_raw_yaw_unwrapped_deg =
        pipeline->fusion_raw_yaw_unwrapped_deg;
    output.direct_yaw_unwrapped_deg = pipeline->imu.yaw_unwrapped_deg;
    output.nominal_yaw_unwrapped_deg =
        pipeline->imu.yaw_nominal_unwrapped_deg;
    output.heading_offset_deg = pipeline->heading_offset_deg;
    output.roll_deg = pipeline->fusion.roll_deg;
    output.pitch_deg = pipeline->fusion.pitch_deg;
    output.accel_x_mps2 = pipeline->imu.accel_mps2[0];
    output.gyro_y_dps = pipeline->imu.gyro_dps[1];
    output.gyro_z_dps = pipeline->imu.gyro_dps[2];
    output.gyro_z_nominal_dps = pipeline->imu.gyro_z_nominal_dps;
    output.gyro_z_bias_dps = pipeline->imu.gyro_bias_dps[2];
    output.gyro_z_nominal_bias_dps =
        pipeline->imu.gyro_z_nominal_bias_dps;
    output.gyro_scale_z = pipeline->imu.gyro_scale[2];
    output.effective_sensitivity_lsb_per_dps =
        Bmi088Imu_EffectiveSensitivity(&pipeline->imu);
    memcpy(output.bias_stddev_dps,
           pipeline->imu.gyro_bias_stddev_dps,
           sizeof(output.bias_stddev_dps));
    output.bias_retry_count = pipeline->imu.bias_retry_count;
    output.temperature_c = pipeline->imu.temperature_c;
    output.fusion_acceleration_error_deg =
        pipeline->fusion.acceleration_error_deg;
    output.bias_source = pipeline->imu.bias_source;
    output.fault_flags = BuildFaultFlags(pipeline,
                                         published_ready,
                                         sample_age_us,
                                         final_wrapped);

    taskENTER_CRITICAL();
    pipeline->output = output;
    taskEXIT_CRITICAL();
    ClearWindowFaults(pipeline);
    pipeline->last_publish_us = now_us;
}

int Bmi088YawPipeline_Init(bmi088_yaw_pipeline_t *pipeline,
                           const bmi088_imu_config_t *config)
{
    int result;

    if (pipeline == NULL) {
        return -1;
    }
    memset(pipeline, 0, sizeof(*pipeline));
    pipeline->stationary_allowed = 1u;
    XioFusionYaw_Init(&pipeline->fusion);
    result = Bmi088Imu_Init(&pipeline->imu, config);
    Publish(pipeline, 0u);
    return result;
}

int Bmi088YawPipeline_ProcessDrdy(bmi088_yaw_pipeline_t *pipeline,
                                  uint32_t timestamp_us,
                                  uint32_t sequence,
                                  uint32_t notification_count)
{
    uint32_t sequence_delta;
    uint32_t dt_us = BMI088_DEFAULT_DT_US;
    uint8_t first_event;
    int result;

    if (pipeline == NULL) {
        return -1;
    }
    first_event = (pipeline->last_sequence == 0u) ? 1u : 0u;
    sequence_delta = (first_event != 0u) ? 1u :
                     (sequence - pipeline->last_sequence);
    if (sequence_delta == 0u) {
        pipeline->window_sequence_gap = 1u;
        pipeline->window_dt_invalid = 1u;
    } else {
        pipeline->drdy_count += sequence_delta;
        if (sequence_delta > 1u) {
            pipeline->lost_sample_count += sequence_delta - 1u;
            pipeline->window_sequence_gap = 1u;
        }
    }
    if ((first_event == 0u) && (notification_count > 1u)) {
        pipeline->acquisition_overrun_count += notification_count - 1u;
        pipeline->window_acquisition_overrun = 1u;
    }

    if (pipeline->last_timestamp_us != 0u) {
        dt_us = timestamp_us - pipeline->last_timestamp_us;
        if ((dt_us == 0u) || (dt_us > BMI088_MAX_DT_US)) {
            dt_us = BMI088_DEFAULT_DT_US;
            pipeline->window_dt_invalid = 1u;
        }
    }
    pipeline->last_sequence = sequence;
    pipeline->last_timestamp_us = timestamp_us;

    result = Bmi088Imu_Update(&pipeline->imu,
                              dt_us,
                              timestamp_us,
                              sequence);
    if (result != 0) {
        pipeline->window_read_error = 1u;
    } else if ((pipeline->last_temperature_us == 0u) ||
               ((timestamp_us - pipeline->last_temperature_us) >=
                BMI088_TEMPERATURE_PERIOD_US)) {
        pipeline->last_temperature_us = timestamp_us;
        (void)Bmi088Imu_UpdateTemperature(&pipeline->imu);
    }

    if ((result == 0) && (pipeline->imu.ready != 0u) &&
        (pipeline->imu.bias_committed != 0u)) {
        const float dt_s = (float)dt_us / 1000000.0f;

        if (pipeline->fusion_active == 0u) {
            XioFusionYaw_Reset(&pipeline->fusion);
            pipeline->fusion_active = 1u;
        }
        XioFusionYaw_Update(&pipeline->fusion,
                            pipeline->imu.gyro_dps[0],
                            pipeline->imu.gyro_dps[1],
                            pipeline->imu.gyro_dps[2],
                            pipeline->imu.accel_mps2[0],
                            pipeline->imu.accel_mps2[1],
                            pipeline->imu.accel_mps2[2],
                            dt_s);
        pipeline->stationary = UpdateStationary(pipeline, dt_us);
        if ((pipeline->stationary != 0u) &&
            (pipeline->stationary_reject_flags == 0u)) {
            const float alpha = (float)dt_us /
                (BMI088_AUTO_BIAS_TAU_US + (float)dt_us);
            const float scaled_step = ClampFloat(
                pipeline->imu.gyro_dps[2] * alpha,
                -BMI088_AUTO_BIAS_STEP_MAX_DPS,
                BMI088_AUTO_BIAS_STEP_MAX_DPS);
            const float nominal_step = ClampFloat(
                pipeline->imu.gyro_z_nominal_dps * alpha,
                -BMI088_AUTO_BIAS_STEP_MAX_DPS,
                BMI088_AUTO_BIAS_STEP_MAX_DPS);

            Bmi088Imu_ApplyZBiasStep(&pipeline->imu,
                                     scaled_step,
                                     nominal_step,
                                     BMI088_IMU_BIAS_AUTO);
        }
    } else {
        pipeline->stationary = 0u;
        pipeline->stationary_reject_flags = 0u;
        pipeline->still_hold_us = 0u;
        pipeline->still_motion_reject_us = 0u;
        pipeline->still_sample_count = 0u;
        pipeline->still_gyro_sum = 0.0f;
        pipeline->still_gyro_sum_sq = 0.0f;
        pipeline->heading_hold_active = 0u;
        if (pipeline->fusion_active != 0u) {
            XioFusionYaw_Reset(&pipeline->fusion);
            pipeline->fusion_active = 0u;
            pipeline->fusion_raw_yaw_unwrapped_deg = 0.0f;
            pipeline->heading_offset_deg = 0.0f;
        }
    }

    if ((pipeline->last_publish_us == 0u) ||
        ((timestamp_us - pipeline->last_publish_us) >=
         BMI088_PUBLISH_PERIOD_US) ||
        (result != 0)) {
        Publish(pipeline, timestamp_us);
    }
    return result;
}

void Bmi088YawPipeline_NoteTimeout(bmi088_yaw_pipeline_t *pipeline,
                                   uint32_t now_us)
{
    if (pipeline == NULL) {
        return;
    }
    ++pipeline->drdy_timeout_count;
    pipeline->window_drdy_timeout = 1u;
    Publish(pipeline, now_us);
}

void Bmi088YawPipeline_SetStationaryAllowed(bmi088_yaw_pipeline_t *pipeline,
                                            uint8_t allowed)
{
    if (pipeline != NULL) {
        pipeline->stationary_allowed = (allowed != 0u) ? 1u : 0u;
    }
}

void Bmi088YawPipeline_GetOutput(bmi088_yaw_pipeline_t *pipeline,
                                 bmi088_yaw_output_t *output)
{
    if ((pipeline == NULL) || (output == NULL)) {
        return;
    }
    taskENTER_CRITICAL();
    *output = pipeline->output;
    taskEXIT_CRITICAL();
}
