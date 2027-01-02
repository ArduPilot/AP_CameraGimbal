// The one rule for a voltage motor that works hard for long. A board gives the numbers in
// Profile::motor_load and must not add a rule of its own: a voltage profile with sustained_demand or
// sustained_us is refused.
//
// Each axis has a clock of hot time. Above hot_v it runs forward, otherwise backward at the same speed. At
// recentre_us the camera is sent to its neutral pose, and at off_us the motors go off.
// A second clock does the same above strong_v, if strong_us is set. At strong_us that axis gets reduced_v
// at most until it has cooled. That step switches nothing off.
//
// The clocks belong to the motors, not to a session: they run on through disarm, faults and a new init, and only
// time at low drive turns them back. A board should keep state() over a warm reset and give it to restore().
// Without it a motor counts as half way to recentre_us, since how long it was off is unknown.
#pragma once

#include "profile.h"

namespace Gimbal {

class Motor_Load {
public:
    void configure(const Motor_Load_Rules *rules, Timing_Rule timing)
    {
        const bool first = !rules_;
        rules_ = rules;
        limits_ = !rules ? nullptr : timing == Timing_Rule::FLIGHT ? &rules->flight : &rules->bench;
        recentre_ = false;
        for (uint8_t i = 0; i < AXIS_COUNT && first && rules; i++) {
            state_.hot_us[i] = limits_->recentre_us / 2U;
        }
    }
    void step(const float (&voltage_v)[AXIS_COUNT], uint32_t elapsed_us)
    {
        recentre_ = false;
        for (uint8_t i = 0; i < AXIS_COUNT && rules_; i++) {
            const float size = __builtin_fabsf(voltage_v[i]);
            uint32_t &hot_us = state_.hot_us[i], &strong_us = state_.strong_us[i];
            const uint32_t before_us = hot_us;
            hot_us = run(hot_us, size > rules_->hot_v, elapsed_us, limits_->off_us);
            recentre_ = recentre_ || (before_us < limits_->recentre_us && hot_us >= limits_->recentre_us);
            if (limits_->strong_us) {
                strong_us = run(strong_us, size > rules_->strong_v, elapsed_us, limits_->strong_us);
                state_.reduced[i] = state_.reduced[i] ? hot_us > 0 : strong_us >= limits_->strong_us;
            }
        }
    }
    bool recentre() const { return recentre_; }  // true once
    bool off() const
    {
        bool off = false;
        for (uint8_t i = 0; i < AXIS_COUNT && rules_; i++) {
            off = off || state_.hot_us[i] >= limits_->off_us;
        }
        return off;
    }
    float limit_v(uint8_t axis, float full_v) const
    {
        return state_.reduced[axis] && rules_->reduced_v < full_v ? rules_->reduced_v : full_v;
    }
    const Motor_Load_State &state() const { return state_; }
    // From a record that the board has checked. Time beyond the limits is cut to them.
    void restore(const Motor_Load_State &state)
    {
        state_ = state;
        for (uint8_t i = 0; i < AXIS_COUNT && rules_; i++) {
            state_.hot_us[i] = state.hot_us[i] < limits_->off_us ? state.hot_us[i] : limits_->off_us;
            state_.strong_us[i] = state.strong_us[i] < limits_->strong_us ? state.strong_us[i] : limits_->strong_us;
        }
    }

private:
    static uint32_t run(uint32_t total_us, bool forward, uint32_t elapsed_us, uint32_t most_us)
    {
        if (!forward) {
            return total_us > elapsed_us ? total_us - elapsed_us : 0U;
        }
        return most_us - total_us > elapsed_us ? total_us + elapsed_us : most_us;
    }

    const Motor_Load_Rules *rules_{};
    const Motor_Load_Limits *limits_{};
    Motor_Load_State state_{};
    bool recentre_{};
};

}  // namespace Gimbal
