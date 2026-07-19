#include "chassis_system.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "button_drv.h"
#include "car_config.h"
#include "chassis.h"
#include "chassis_kinematics.h"
#include "encoder_drv.h"
#include "feature_config.h"
#include "line_sensor.h"
#include "motor_drv.h"
#include "ti_msp_dl_config.h"
#include "wheel.h"

static uint8_t s_initialized;
static motor_t s_left_motor;
static motor_t s_right_motor;
static encoder_t s_left_encoder;
static encoder_t s_right_encoder;
static wheel_t s_left_wheel;
static wheel_t s_right_wheel;
static chassis_t s_chassis;
static line_sensor_t s_line_sensor;
static line_controller_t s_line_controller;
static lateral_controller_t s_lateral_controller;
static yaw_controller_t s_yaw_controller;
static float s_right_forward_scale = CAR_RIGHT_FORWARD_TARGET_SCALE;

static void SetTrimmedWheelSpeeds(float left_mps, float right_mps)
{
    float right_forward_scale;
    chassis_wheel_targets_t targets = {
        .left_mps = left_mps,
        .right_mps = right_mps,
        .scale = 1.0f,
    };

    taskENTER_CRITICAL();
    right_forward_scale = s_right_forward_scale;
    taskEXIT_CRITICAL();
    targets = ChassisKinematics_ApplyDirectionalTrim(
        targets,
        CAR_LEFT_FORWARD_TARGET_SCALE,
        right_forward_scale,
        CAR_LEFT_REVERSE_TARGET_SCALE,
        CAR_RIGHT_REVERSE_TARGET_SCALE);
    Chassis_SetWheelSpeed(&s_chassis, targets.left_mps, targets.right_mps);
}

void ChassisSystem_Init(void) {
    if (s_initialized != 0u) {
        return;
    }

    Motor_Init(&s_left_motor, &CAR_LEFT_MOTOR_CONFIG);
    Motor_Init(&s_right_motor, &CAR_RIGHT_MOTOR_CONFIG);
    Encoder_Init(&s_left_encoder, &CAR_LEFT_ENCODER_CONFIG);
    Encoder_Init(&s_right_encoder, &CAR_RIGHT_ENCODER_CONFIG);
#if CAR_ENABLE_LINE_SENSOR
    LineSensor_Init(&s_line_sensor, &CAR_LINE_SENSOR_CONFIG);
#endif
#if CAR_ENABLE_BUTTONS
    Buttons_Init();
#endif

    Wheel_Init(&s_left_wheel, &s_left_motor, &s_left_encoder, &CAR_LEFT_WHEEL_CONFIG);
    Wheel_Init(&s_right_wheel, &s_right_motor, &s_right_encoder, &CAR_RIGHT_WHEEL_CONFIG);
    Chassis_Init(&s_chassis, &s_left_wheel, &s_right_wheel, CAR_WHEEL_BASE_M);
    LineController_Init(&s_line_controller, &CAR_LINE_PID_CONFIG);
    LateralController_Init(&s_lateral_controller,
                           &CAR_LATERAL_CONTROLLER_CONFIG);
    YawController_Init(&s_yaw_controller, &CAR_YAW_PID_CONFIG, 0.0005f);

    Chassis_Stop(&s_chassis);
    NVIC_EnableIRQ(TIMER_CALC_INST_INT_IRQN);
    DL_TimerA_startCounter(TIMER_CALC_INST);
    s_initialized = 1u;
}

void ChassisSystem_RefreshSensors(car_sensor_snapshot_t *snapshot) {
    if (snapshot == NULL) {
        return;
    }

#if CAR_ENABLE_LINE_SENSOR
    LineSensor_Refresh(&s_line_sensor);
#endif
    taskENTER_CRITICAL();
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->left_speed_mps = Encoder_GetSpeedMps(&s_left_encoder);
    snapshot->right_speed_mps = Encoder_GetSpeedMps(&s_right_encoder);
    snapshot->left_count = Encoder_GetCount(&s_left_encoder);
    snapshot->right_count = Encoder_GetCount(&s_right_encoder);
    taskEXIT_CRITICAL();
#if CAR_ENABLE_LINE_SENSOR
    snapshot->line_bits = s_line_sensor.bits;
    snapshot->line_detected = s_line_sensor.detected;
    snapshot->line_position = s_line_sensor.position;
    snapshot->line_position_normalized =
        s_line_sensor.position_normalized;
    snapshot->line_active_count = s_line_sensor.active_count;
    snapshot->line_span_pitches = s_line_sensor.span_pitches;
    snapshot->line_pattern_contiguous = s_line_sensor.contiguous;
#endif
#if CAR_ENABLE_BUTTONS
    snapshot->button_mask = Buttons_GetPressedMask();
#endif
}

void ChassisSystem_SetTwist(float v_mps, float w_radps) {
    Chassis_SetTwistLimited(&s_chassis,
                            v_mps,
                            w_radps,
                            CAR_MAX_WHEEL_SPEED_MPS);
    SetTrimmedWheelSpeeds(Wheel_GetTargetSpeed(&s_left_wheel),
                          Wheel_GetTargetSpeed(&s_right_wheel));
}

void ChassisSystem_SetWheelSpeeds(float left_mps, float right_mps) {
    SetTrimmedWheelSpeeds(left_mps, right_mps);
}

void ChassisSystem_SetRightForwardScale(float scale) {
    taskENTER_CRITICAL();
    s_right_forward_scale = scale;
    taskEXIT_CRITICAL();
}

void ChassisSystem_ControlStep(float dt_s, chassis_debug_t *debug) {
    Chassis_ControlStep(&s_chassis, dt_s, debug);
}

void ChassisSystem_Stop(chassis_debug_t *debug) {
    Chassis_Stop(&s_chassis);
    if (debug != NULL) {
        memset(debug, 0, sizeof(*debug));
        Wheel_UpdateFeedback(&s_left_wheel);
        Wheel_UpdateFeedback(&s_right_wheel);
        debug->left_measured_mps = Wheel_GetMeasuredSpeed(&s_left_wheel);
        debug->right_measured_mps = Wheel_GetMeasuredSpeed(&s_right_wheel);
    }
}

line_controller_t *ChassisSystem_GetLineController(void) { return &s_line_controller; }

lateral_controller_t *ChassisSystem_GetLateralController(void)
{
    return &s_lateral_controller;
}

yaw_controller_t *ChassisSystem_GetYawController(void) { return &s_yaw_controller; }
