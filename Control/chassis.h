#ifndef CONTROL_CHASSIS_H_
#define CONTROL_CHASSIS_H_

#include <stddef.h>

#include "wheel.h"

typedef struct {
    float left_target_mps;
    float right_target_mps;
    float left_measured_mps;
    float right_measured_mps;
    float left_motor_duty;
    float right_motor_duty;
} chassis_debug_t;

typedef struct {
    wheel_t *left_wheel;
    wheel_t *right_wheel;
    float    wheel_base_m;
    float    target_v_mps;
    float    target_w_radps;
} chassis_t;

void Chassis_Init(chassis_t *chassis, wheel_t *left_wheel, wheel_t *right_wheel, float wheel_base_m);
void Chassis_SetTwist(chassis_t *chassis, float v_mps, float w_radps);
void Chassis_SetTwistLimited(chassis_t *chassis,
                             float v_mps,
                             float w_radps,
                             float max_wheel_speed_mps);
void Chassis_SetWheelSpeed(chassis_t *chassis, float left_mps, float right_mps);
void Chassis_ControlStep(chassis_t *chassis, float dt_s, chassis_debug_t *debug);
void Chassis_Stop(chassis_t *chassis);

#endif
