#include "board_profile.h"

#include "core/units.h"
#include "hardware/motor_load.h"
#include "limits.h"
#include "rules.h"

namespace Siyi_A8 {

using namespace Gimbal;

// Where each value comes from is listed in README.md, "Where the limits and gains come from". Voltages,
// times under load and the highest speed are stock's, limits.h. Travel: pitch and yaw
// [angle.limits_normal], roll just inside the stop that stock assumes. 75 deg/s and 75 deg/s2
// [angle_command].
//
// The rest of the protection is ours. Stock has no check for a motor that is wired the wrong way or for
// sensors that contradict each other, so there is no stock value to take.
using namespace Stock;

constexpr Axis_Protection protection()
{
    Axis_Protection p{};
    // Ours: a joint moves 1 degree against a quarter of full demand without slowing down.
    p.opposed_demand = 0.25f;
    p.opposed_travel_rad = radians_from_deg(1.0f);
    p.opposed_slowing = 0.5f;
    // Ours: when a joint counts as held or far from its target. Then it gets stock's 2 V.
    p.stall_error_rad = radians_from_deg(1.5f);
    p.stall_travel_rad = radians_from_deg(0.5f);
    p.stall_us = 300000;
    p.tracking_error_rad = radians_from_deg(15.0f);
    p.tracking_us = 200000;
    // Ours: encoder and gyro disagree by 6 degrees within 0.1 s.
    p.mismatch_rad = radians_from_deg(6.0f);
    p.mismatch_us = 100000;
    // Stock's 2 V, until the joint has followed for 1 degree or held still for 0.3 s. Those two are ours.
    p.startup_demand = START_V / OUTPUT_MAX_V;
    p.startup_travel_rad = radians_from_deg(1.0f);
    p.startup_hold_rad = radians_from_deg(0.5f);
    p.startup_hold_us = 300000;
    // Ours: the trial that tells a reversed motor from an outside push.
    p.probe_speed_rads = 0.35f;
    p.probe_settle_us = 5000;
    p.probe_us = 150000;
    // Stock's 2 V. How a held joint comes back is ours.
    p.degraded_demand = REDUCED_V / OUTPUT_MAX_V;
    p.yield_error_rad = radians_from_deg(3.0f);
    p.recover_us = 200000;
    p.held_max_us = STALL_US;  // stock's
    return p;
}

#define A8_AXIS(min_deg, max_deg)                                                              \
    {                                                                                          \
        true, false, Drive_Kind::VOLTAGE, INPUT_ANGLE | INPUT_RATE, radians_from_deg(min_deg), \
            radians_from_deg(max_deg), 0.0f, radians_from_deg(3.0f), radians_from_deg(75.0f),  \
            radians_from_deg(75.0f), RATE_DEMAND_MAX_RADS, 0.0f, OUTPUT_MAX_V, protection()     \
    }

const Profile board_profile = {
    "siyi_a8", 2, true, 1000, 500, 1500, 5000, 5000000, 5000000,
    {A8_AXIS(-23.7f, 23.7f), A8_AXIS(-90.0f, 25.0f), A8_AXIS(-135.0f, 135.0f)},
    TIMING,
    &MOTOR_LOAD,
};

// Stock's own joint angle loop, core/stabiliser.cpp CENTRE: V per rad, and V per rad/s after its
// 500 Hz step. Its integral is left out, because its 1 V clamp has no place here. Only the
// controller's trial of a suspicious motor uses these. The stabiliser has all of stock's gains.
const Gain_Set board_gains = {
    Algorithm_Id::PID_VOLTAGE, 1, 2, Numeric_Format::FLOAT32, 1000,
    {{13.0f, 0.0f, 0.7f}, {11.0f, 0.0f, 0.5f}, {15.0f, 0.0f, 0.9f}},
};

}  // namespace Siyi_A8
