#ifndef BMI088_YAW_PIPELINE_H_
#define BMI088_YAW_PIPELINE_H_

#include <stdint.h>

#include "bmi088_imu.h"
#include "xio_fusion_yaw.h"

#define BMI088_YAW_FAULT_NOT_READY        (1u << 0)
#define BMI088_YAW_FAULT_NOT_STABLE       (1u << 1)
#define BMI088_YAW_FAULT_BIAS_PENDING     (1u << 2)
#define BMI088_YAW_FAULT_YAW_INVALID      (1u << 3)
#define BMI088_YAW_FAULT_GYRO_INVALID     (1u << 4)
#define BMI088_YAW_FAULT_GYRO_SATURATED   (1u << 5)
#define BMI088_YAW_FAULT_SAMPLE_STALE     (1u << 6)
#define BMI088_YAW_FAULT_DT_INVALID       (1u << 7)
#define BMI088_YAW_FAULT_SEQUENCE_GAP     (1u << 8)
#define BMI088_YAW_FAULT_DRDY_TIMEOUT     (1u << 9)
#define BMI088_YAW_FAULT_READ_ERROR       (1u << 10)
#define BMI088_YAW_FAULT_ACQ_OVERRUN      (1u << 11)
#define BMI088_YAW_FAULT_ATTITUDE_RECOVERY (1u << 12)

#define BMI088_STILL_REJECT_EXTERNAL   (1u << 0)
#define BMI088_STILL_REJECT_GYRO_Z     (1u << 1)
#define BMI088_STILL_REJECT_GYRO_NORM  (1u << 2)
#define BMI088_STILL_REJECT_ACCEL_NORM (1u << 3)
#define BMI088_STILL_REJECT_VARIANCE   (1u << 4)

typedef struct {
    uint32_t sample_timestamp_us;
    uint32_t sample_sequence;
    uint32_t sample_dt_us;
    uint32_t sample_age_us;
    uint32_t drdy_count;
    uint32_t lost_sample_count;
    uint32_t drdy_timeout_count;
    uint32_t read_error_count;
    uint32_t acquisition_overrun_count;
    uint32_t fault_flags;
    uint32_t bias_retry_count;
    uint8_t ready;
    uint8_t stable;
    uint8_t bias_committed;
    uint8_t stationary;
    uint8_t stationary_reject_flags;
    uint8_t fusion_startup;
    uint8_t fusion_angular_rate_recovery;
    uint8_t fusion_acceleration_recovery;
    uint8_t fusion_accelerometer_ignored;
    float yaw_deg;
    float yaw_unwrapped_deg;
    float fusion_raw_yaw_unwrapped_deg;
    float direct_yaw_unwrapped_deg;
    float nominal_yaw_unwrapped_deg;
    float heading_offset_deg;
    float roll_deg;
    float pitch_deg;
    float accel_x_mps2;
    float gyro_y_dps;
    float gyro_z_dps;
    float gyro_z_nominal_dps;
    float gyro_z_bias_dps;
    float gyro_z_nominal_bias_dps;
    float gyro_scale_z;
    float effective_sensitivity_lsb_per_dps;
    float bias_stddev_dps[3];
    float temperature_c;
    float fusion_acceleration_error_deg;
    bmi088_imu_bias_source_t bias_source;
} bmi088_yaw_output_t;

typedef struct {
    bmi088_imu_t imu;
    xio_fusion_yaw_t fusion;
    bmi088_yaw_output_t output;
    uint32_t drdy_count;
    uint32_t lost_sample_count;
    uint32_t drdy_timeout_count;
    uint32_t acquisition_overrun_count;
    uint32_t last_sequence;
    uint32_t last_timestamp_us;
    uint32_t last_temperature_us;
    uint32_t last_publish_us;
    uint32_t still_hold_us;
    uint32_t still_motion_reject_us;
    uint32_t still_sample_count;
    float still_gyro_sum;
    float still_gyro_sum_sq;
    float fusion_raw_yaw_unwrapped_deg;
    float heading_offset_deg;
    float heading_hold_deg;
    uint8_t fusion_active;
    uint8_t heading_hold_active;
    uint8_t stationary;
    uint8_t stationary_allowed;
    uint8_t stationary_reject_flags;
    uint8_t window_sequence_gap;
    uint8_t window_drdy_timeout;
    uint8_t window_read_error;
    uint8_t window_acquisition_overrun;
    uint8_t window_dt_invalid;
} bmi088_yaw_pipeline_t;

int Bmi088YawPipeline_Init(bmi088_yaw_pipeline_t *pipeline,
                           const bmi088_imu_config_t *config);
int Bmi088YawPipeline_ProcessDrdy(bmi088_yaw_pipeline_t *pipeline,
                                  uint32_t timestamp_us,
                                  uint32_t sequence,
                                  uint32_t notification_count);
void Bmi088YawPipeline_NoteTimeout(bmi088_yaw_pipeline_t *pipeline,
                                   uint32_t now_us);
void Bmi088YawPipeline_SetStationaryAllowed(bmi088_yaw_pipeline_t *pipeline,
                                            uint8_t allowed);
void Bmi088YawPipeline_GetOutput(bmi088_yaw_pipeline_t *pipeline,
                                 bmi088_yaw_output_t *output);

#endif /* BMI088_YAW_PIPELINE_H_ */
