#include "chassis_kinematics.h"

#include <math.h>

chassis_wheel_targets_t ChassisKinematics_FromTwist(float v_mps,
                                                    float w_radps,
                                                    float wheel_base_m,
                                                    float max_wheel_speed_mps)
{
    const float half_base = 0.5f * wheel_base_m;
    chassis_wheel_targets_t targets = {
        .left_mps = v_mps - w_radps * half_base,
        .right_mps = v_mps + w_radps * half_base,
        .scale = 1.0f,
    };
    const float peak = fmaxf(fabsf(targets.left_mps),
                             fabsf(targets.right_mps));

    if ((max_wheel_speed_mps > 0.0f) && (peak > max_wheel_speed_mps)) {
        targets.scale = max_wheel_speed_mps / peak;
        targets.left_mps *= targets.scale;
        targets.right_mps *= targets.scale;
    }
    return targets;
}

chassis_wheel_targets_t ChassisKinematics_ApplyDirectionalTrim(
    chassis_wheel_targets_t targets,
    float left_forward_scale,
    float right_forward_scale,
    float left_reverse_scale,
    float right_reverse_scale)
{
    if ((targets.left_mps > 0.0f) && (targets.right_mps > 0.0f)) {
        targets.left_mps *= left_forward_scale;
        targets.right_mps *= right_forward_scale;
    } else if ((targets.left_mps < 0.0f) && (targets.right_mps < 0.0f)) {
        targets.left_mps *= left_reverse_scale;
        targets.right_mps *= right_reverse_scale;
    }
    return targets;
}
