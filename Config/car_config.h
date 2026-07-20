#ifndef CAR_CONFIG_H_
#define CAR_CONFIG_H_

#include "bmi088_imu.h"
#include "car_tuning.h"
#include "encoder_drv.h"
#include "e25_corner_detector.h"
#include "e25_corner_nav.h"
#include "e25_mission.h"
#include "e25_speed_planner.h"
#include "line_controller.h"
#include "lateral_controller.h"
#include "line_sensor.h"
#include "motor_drv.h"
#include "wheel.h"
#include "yaw_controller.h"

/* Mechanical envelope only; do not use this value for differential drive. */
#define CAR_WHEEL_OUTER_WIDTH_M 0.140f
/* Distance between the left/right wheel center planes used by kinematics. */
#define CAR_WHEEL_BASE_M 0.120f
#define CAR_MAX_LINEAR_SPEED_MPS 1.00f
/* Hard per-wheel safety ceiling. Differential steering scales both targets
 * proportionally whenever either wheel would exceed it. */
#define CAR_MAX_WHEEL_SPEED_MPS 1.00f
#define CAR_MAX_ANGULAR_SPEED_RADPS 3.50f
#define CAR_LINE_DEFAULT_SPEED_MPS 0.05f
#define CAR_LINE_MIN_SPEED_MPS 0.05f
#define CAR_LINE_MAX_SPEED_MPS 1.00f
#define CAR_LINE_SEARCH_SPEED_MPS 0.08f
#define CAR_LINE_MAX_W_RADPS_DEFAULT 1.20f
#define CAR_LINE_GYRO_DAMPING_DEFAULT 1.50f
#define CAR_LINE_HEADING_KP_DEFAULT 3.0f
#define CAR_LINE_SENSOR_PITCH_MM_DEFAULT 13.333333f
#define CAR_LINE_LOOKAHEAD_M_DEFAULT 0.220f
#define CAR_LINE_MAX_HEADING_DEG_DEFAULT 15.0f
#define CAR_E25_TRACK_ACCEL_MPS2 1.20f
#define CAR_E25_TRACK_DECEL_MPS2 2.50f
#define CAR_YAW_HOLD_SPEED_MPS 0.15f
#define CAR_LEFT_FORWARD_TARGET_SCALE 1.00f
#define CAR_RIGHT_FORWARD_TARGET_SCALE 0.975f
#define CAR_LEFT_REVERSE_TARGET_SCALE 1.00f
#define CAR_RIGHT_REVERSE_TARGET_SCALE 1.00f

extern const motor_cfg_t CAR_LEFT_MOTOR_CONFIG;
extern const motor_cfg_t CAR_RIGHT_MOTOR_CONFIG;
extern const encoder_cfg_t CAR_LEFT_ENCODER_CONFIG;
extern const encoder_cfg_t CAR_RIGHT_ENCODER_CONFIG;
extern const wheel_cfg_t CAR_LEFT_WHEEL_CONFIG;
extern const wheel_cfg_t CAR_RIGHT_WHEEL_CONFIG;
extern const pid_config_t CAR_LINE_PID_CONFIG;
extern const lateral_controller_config_t CAR_LATERAL_CONTROLLER_CONFIG;
extern const line_sensor_config_t CAR_LINE_SENSOR_CONFIG;
extern const pid_config_t CAR_YAW_PID_CONFIG;
extern const bmi088_imu_config_t CAR_BMI088_CONFIG;
extern const e25_mission_config_t CAR_E25_MISSION_CONFIG;
extern const e25_corner_detector_config_t CAR_E25_CORNER_CONFIG;
extern const e25_corner_nav_config_t CAR_E25_CORNER_NAV_CONFIG;
extern const e25_speed_planner_config_t CAR_E25_SPEED_PLANNER_CONFIG;

void CarConfig_GetDefaultTuning(car_tuning_t *tuning);

#endif /* CAR_CONFIG_H_ */
