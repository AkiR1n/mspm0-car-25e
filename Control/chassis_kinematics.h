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
chassis_wheel_targets_t ChassisKinematics_ApplyDirectionalTrim(
    chassis_wheel_targets_t targets,
    float left_forward_scale,
    float right_forward_scale,
    float left_reverse_scale,
    float right_reverse_scale);

#endif /* CONTROL_CHASSIS_KINEMATICS_H_ */
