// The reference PID. Each gain converts radians, radian-seconds or radians/second to torque (N m).
#pragma once

namespace Gimbal {

struct Axis_Pid {
    float kp;
    float ki;
    float kd;
    float torque_limit;
    float integral_torque;

    // Zero-initialize integral_torque before the first sample. The caller resolves
    // joint limits and coordinate frames before supplying the signed position error.
    // Invalid samples clear accumulated torque and return false with zero output.
    bool step(float error_rad, float rate_rad_s, float dt_s, float &torque_nm)
    {
        torque_nm = 0.0f;
        const float limit = torque_limit;
        if (!__builtin_isfinite(dt_s) || dt_s <= 0.0f || !__builtin_isfinite(limit) || limit <= 0.0f ||
            kp < 0.0f || ki < 0.0f || kd < 0.0f) {
            integral_torque = 0.0f;
            return false;
        }

        // Derivative on measured speed avoids a torque kick on a target change.
        const float feedback = kp * error_rad - kd * rate_rad_s;
        const float increment = ki * error_rad * dt_s;
        const float candidate = integral_torque + increment;
        if (!__builtin_isfinite(feedback) || !__builtin_isfinite(candidate)) {
            integral_torque = 0.0f;
            return false;
        }

        // Keep the integrator free to unwind while the output is saturated.
        const float demand = feedback + candidate;
        float integral = candidate;
        if (demand > limit && increment > 0.0f) {
            const float headroom = limit - feedback;
            integral = headroom > integral_torque ? headroom : integral_torque;
        } else if (demand < -limit && increment < 0.0f) {
            const float headroom = -limit - feedback;
            integral = headroom < integral_torque ? headroom : integral_torque;
        }
        integral_torque = limit_torque(integral, limit);
        torque_nm = limit_torque(feedback + integral_torque, limit);
        return true;
    }

private:
    static float limit_torque(float value, float limit)
    {
        return value > limit ? limit : (value < -limit ? -limit : value);
    }
};

}  // namespace Gimbal
