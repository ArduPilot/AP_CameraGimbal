#include "kinematics.h"

#include <math.h>

#include "units.h"

namespace Gimbal {

float wrap_turns(float angle_rad)
{
    constexpr float TURN = 2.0f * PI_F;
    return wrap_pi(angle_rad - TURN * roundf(angle_rad / TURN));
}

Joint_Trig joint_trig(const float angle_rad[AXIS_COUNT])
{
    return {sinf(angle_rad[ROLL]), cosf(angle_rad[ROLL]), sinf(angle_rad[PITCH]),
            cosf(angle_rad[PITCH]), sinf(angle_rad[YAW]), cosf(angle_rad[YAW])};
}

Matrix3 joint_rotation(const Joint_Trig &t)
{
    // Rz(yaw) Ry(roll) Rx(pitch)
    return {{{t.cos_yaw * t.cos_roll, t.cos_yaw * t.sin_roll * t.sin_pitch - t.sin_yaw * t.cos_pitch,
              t.cos_yaw * t.sin_roll * t.cos_pitch + t.sin_yaw * t.sin_pitch},
             {t.sin_yaw * t.cos_roll, t.sin_yaw * t.sin_roll * t.sin_pitch + t.cos_yaw * t.cos_pitch,
              t.sin_yaw * t.sin_roll * t.cos_pitch - t.cos_yaw * t.sin_pitch},
             {-t.sin_roll, t.cos_roll * t.sin_pitch, t.cos_roll * t.cos_pitch}}};
}

}  // namespace Gimbal
