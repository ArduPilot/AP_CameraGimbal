// Camera and joint geometry for a yaw (outer), roll, pitch (inner) gimbal.
//
// Camera body frame: X right, Y forward, Z up. Pitch is rotation about X (up positive),
// roll is about Y and yaw is about Z (left positive). A level camera measures +1 g on Z.
// Joint arrays use the Axis order in types.h.
#pragma once

#include <math.h>

#include "types.h"

namespace Gimbal {

struct Vector3 {
    float x, y, z;
};

struct Euler {
    float roll_rad, pitch_rad, yaw_rad;
};

struct Matrix3 {
    float m[3][3];
};

// Sine and cosine of each joint, refreshed when the joint angles are.
struct Joint_Trig {
    float sin_roll, cos_roll, sin_pitch, cos_pitch, sin_yaw, cos_yaw;
};

// Below this |cos(roll joint)| the axis mix stops growing (60 degrees of roll). Stock
// divides by cos(roll) without a guard, so its demands become unbounded at 90 degrees.
constexpr float MIN_COS_ROLL = 0.5f;

// The small functions are here because the 4 kHz tick calls them dozens of times, and each call
// from another file costs more than the function.

// To +-limit, NaN becomes 0.
inline float clamp(float value, float limit)
{
    if (fabsf(value) <= limit) {
        return value;  // most calls
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value == value ? value : 0.0f;
}
// As fminf and fmaxf, which cost a library call each: of a number and NaN, the number.
inline float lesser(float a, float b) { return a < b || b != b ? a : b; }
inline float greater(float a, float b) { return a > b || b != b ? a : b; }
inline float within(float value, float low, float high)
{
    return lesser(greater(value, low), high);
}

// One turn at most.
inline float wrap_pi(float angle_rad)
{
    constexpr float PI_RAD = 3.1415927f;
    if (angle_rad > PI_RAD) {
        return angle_rad - 2.0f * PI_RAD;
    }
    if (angle_rad < -PI_RAD) {
        return angle_rad + 2.0f * PI_RAD;
    }
    return angle_rad;
}

float wrap_turns(float angle_rad);  // any number of turns

inline float norm(const Vector3 &v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

inline bool finite(const Vector3 &v)
{
    const float sum = fabsf(v.x) + fabsf(v.y) + fabsf(v.z);
    return sum < 1.0e30f;  // false for NaN as well
}

Joint_Trig joint_trig(const float angle_rad[AXIS_COUNT]);

// Camera body rates to equivalent joint rates, assuming a fixed base.
// Returns false when the roll joint is inside the guarded region.
inline bool joint_rates(const Joint_Trig &trig, const Vector3 &camera_rads, float joint_rads[AXIS_COUNT])
{
    const bool usable = fabsf(trig.cos_roll) >= MIN_COS_ROLL;
    const float cos_roll = usable ? trig.cos_roll : copysignf(MIN_COS_ROLL, trig.cos_roll);
    // Rate about the axis that the roll joint tilts away from the yaw joint.
    const float about_yaw = trig.sin_pitch * camera_rads.y + trig.cos_pitch * camera_rads.z;
    const float yaw_rads = about_yaw / cos_roll;
    joint_rads[PITCH] = camera_rads.x + trig.sin_roll * yaw_rads;
    joint_rads[ROLL] = trig.cos_pitch * camera_rads.y - trig.sin_pitch * camera_rads.z;
    joint_rads[YAW] = yaw_rads;
    return usable;
}

// Level-frame roll, pitch and yaw rates to camera body rates at the given camera attitude.
struct Camera_Trig {
    float sin_pitch, cos_pitch, sin_roll, cos_roll;
};
inline Vector3 camera_rates(const Camera_Trig &t, float roll_rads, float pitch_rads, float yaw_rads)
{
    const float turn = t.cos_roll * yaw_rads;
    return {pitch_rads - t.sin_roll * yaw_rads, t.cos_pitch * roll_rads + t.sin_pitch * turn,
            t.cos_pitch * turn - t.sin_pitch * roll_rads};
}

// Joint rotation: camera coordinates to gimbal base coordinates.
Matrix3 joint_rotation(const Joint_Trig &trig);

}  // namespace Gimbal
