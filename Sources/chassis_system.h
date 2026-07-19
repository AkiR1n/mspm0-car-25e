#ifndef CHASSIS_SYSTEM_H_
#define CHASSIS_SYSTEM_H_

#include "app_state.h"
#include "line_controller.h"
#include "lateral_controller.h"
#include "yaw_controller.h"

void ChassisSystem_Init(void);
void ChassisSystem_RefreshSensors(car_sensor_snapshot_t *snapshot);
void ChassisSystem_SetTwist(float v_mps, float w_radps);
void ChassisSystem_SetWheelSpeeds(float left_mps, float right_mps);
void ChassisSystem_SetRightForwardScale(float scale);
void ChassisSystem_ControlStep(float dt_s, chassis_debug_t *debug);
void ChassisSystem_Stop(chassis_debug_t *debug);
line_controller_t *ChassisSystem_GetLineController(void);
lateral_controller_t *ChassisSystem_GetLateralController(void);
yaw_controller_t *ChassisSystem_GetYawController(void);

#endif /* CHASSIS_SYSTEM_H_ */
