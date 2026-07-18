#ifndef CONTROL_CHASSIS_KINEMATICS_H_
#define CONTROL_CHASSIS_KINEMATICS_H_

typedef struct {
    float left_mps;
    float right_mps;
    float scale;
} chassis_wheel_targets_t;

chassis_wheel_targets_t ChassisKinematics_FromTwist(float v_mps,
                                                    float w_radps,
                                                    float wheel_base_m,
                                                    float max_wheel_speed_mps);

#endif /* CONTROL_CHASSIS_KINEMATICS_H_ */
