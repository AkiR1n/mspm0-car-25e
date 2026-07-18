#ifndef BMI088_IMU_H_
#define BMI088_IMU_H_

#include <stdint.h>

#define BMI088_IMU_AXIS_COUNT 3u
#define BMI088_IMU_NOMINAL_GYRO_SENS_LSB_PER_DPS 65.536f

typedef enum {
    BMI088_IMU_BIAS_NONE = 0,
    BMI088_IMU_BIAS_STARTUP,
    BMI088_IMU_BIAS_AUTO,
    BMI088_IMU_BIAS_MANUAL,
} bmi088_imu_bias_source_t;

typedef struct {
    uint32_t warmup_ms;
    uint32_t bias_sample_ms;
    float bias_std_limit_dps;
    float bias_abs_limit_dps;
    int8_t accel_sign[BMI088_IMU_AXIS_COUNT];
    int8_t gyro_sign[BMI088_IMU_AXIS_COUNT];
    float gyro_scale[BMI088_IMU_AXIS_COUNT];
} bmi088_imu_config_t;

typedef struct {
    bmi088_imu_config_t config;
    uint8_t initialized;
    uint8_t sensor_ready;
    uint8_t ready;
    uint8_t stable;
    uint8_t bias_committed;
    uint8_t sample_valid;
    uint8_t temperature_valid;
    bmi088_imu_bias_source_t bias_source;
    uint32_t uptime_ms;
    uint32_t uptime_us_remainder;
    uint32_t sample_timestamp_us;
    uint32_t sample_sequence;
    uint32_t sample_dt_us;
    uint32_t sample_read_count;
    uint32_t sample_read_error_count;
    uint32_t bias_sample_count;
    uint32_t bias_elapsed_ms;
    uint32_t bias_retry_count;
    int sample_last_status;
    int temperature_last_status;
    uint32_t temperature_read_error_count;
    int16_t accel_raw[BMI088_IMU_AXIS_COUNT];
    int16_t gyro_raw[BMI088_IMU_AXIS_COUNT];
    float accel_mps2[BMI088_IMU_AXIS_COUNT];
    float gyro_raw_dps[BMI088_IMU_AXIS_COUNT];
    float gyro_dps[BMI088_IMU_AXIS_COUNT];
    float gyro_bias_dps[BMI088_IMU_AXIS_COUNT];
    float gyro_bias_stddev_dps[BMI088_IMU_AXIS_COUNT];
    float gyro_scale[BMI088_IMU_AXIS_COUNT];
    float gyro_z_nominal_dps;
    float gyro_z_nominal_bias_dps;
    float yaw_unwrapped_deg;
    float yaw_nominal_unwrapped_deg;
    float temperature_c;
    float bias_sum[BMI088_IMU_AXIS_COUNT];
    float bias_sum_sq[BMI088_IMU_AXIS_COUNT];
    float nominal_z_bias_sum;
    float bias_max_abs_dps;
} bmi088_imu_t;

extern const bmi088_imu_config_t BMI088_IMU_CONFIG_DEFAULT;

int Bmi088Imu_Init(bmi088_imu_t *imu, const bmi088_imu_config_t *config);
int Bmi088Imu_Update(bmi088_imu_t *imu,
                     uint32_t dt_us,
                     uint32_t timestamp_us,
                     uint32_t sequence);
int Bmi088Imu_UpdateTemperature(bmi088_imu_t *imu);
void Bmi088Imu_ApplyZBiasStep(bmi088_imu_t *imu,
                              float scaled_step_dps,
                              float nominal_step_dps,
                              bmi088_imu_bias_source_t source);
float Bmi088Imu_EffectiveSensitivity(const bmi088_imu_t *imu);
const char *Bmi088Imu_BiasSourceName(bmi088_imu_bias_source_t source);

#endif /* BMI088_IMU_H_ */
