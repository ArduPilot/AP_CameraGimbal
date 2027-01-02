#include "monitor.h"

#include "trajectory.h"
#include "units.h"

namespace Gimbal {

namespace {

// Low, because joining a probe is harmless to a healthy axis and ends by itself.
constexpr float JOIN_DEMAND = 0.05f;
constexpr float JOIN_SPEED_RADS = 0.1f;

constexpr uint8_t PUSHES_MAX = 3;
constexpr float STARTUP_OPPOSED_SLOWING = 0.05f;
// A reversed motor makes its loop unstable: it cannot move this much for this long under control.
constexpr uint64_t KNOWN_US = 10000000;
constexpr float KNOWN_TRAVEL_RAD = radians_from_deg(30.0f), KNOWN_STEP_RAD = radians_from_deg(0.5f);
constexpr float STARTUP_OPPOSED_DEMAND = 0.03f;  // of the start-up limit

float magnitude(float value)
{
    return __builtin_fabsf(value);
}

}  // namespace

void Axis_Monitor::configure(const Axis_Profile &axis, bool flight)
{
    static constexpr Axis_Monitor BLANK{};  // in flash, not on the stack
    *this = BLANK;
    flight_ = flight;
    limits_ = axis.protection;
    full_limit_ = Gimbal::demand_limit(axis);
    low_rad_ = axis.min_rad + axis.travel_margin_rad;
    high_rad_ = axis.max_rad - axis.travel_margin_rad;
    rate_max_rads_ = axis.rate_max_rads;
    has_rate_ = (axis.inputs & INPUT_RATE) != 0;
    continuous_ = axis.continuous;
}

void Axis_Monitor::start(uint64_t now_us, uint64_t sample_us, float angle_rad)
{
    // Member by member: clearing the record through memset costs 8 us per axis in the arming tick.
    static_assert(sizeof(Axis_Monitor_State) == 176, "clear the added member here");
    demand_ = probe_demand_ = opposed_entry_rads_ = opposed_from_rad_ = opposed_speed_rads_ = farthest_rad_ = probe_speed_rads_ = 0.0f;
    limit_test_rad_ = mismatch_rad_ = prove_from_rad_ = 0.0f;
    probe_since_us_ = limit_test_us_ = wrong_us_ = gap_us_ = 0;
    const uint64_t rest_us = now_us > checked_us_ ? now_us - checked_us_ : 0;  // the motor cooled since it last ran
    held_us_ = held_us_ > rest_us ? held_us_ - rest_us : 0;
    sustained_us_ = sustained_us_ > rest_us ? sustained_us_ - rest_us : 0;
    opposed_direction_ = prove_direction_ = 0;
    moved_rad_ = 0.0f;
    moved_from_rad_ = angle_rad;
    started_us_ = now_us;
    pushes_ = wrong_ = 0;
    degraded_ = Degraded::NONE;
    probing_ = probe_settled_ = fast_ = gentle_ = limit_tested_ = pressed_ = full_probe_ = known_ = false;
    still_ = astray_ = on_target_ = pressed_long_ = held_still_ = Lasting{};
    checked_us_ = now_us;
    mismatch_since_us_ = previous_us_ = sample_us;
    stall_from_rad_ = previous_rad_ = angle_rad;
    proven_ = limits_.startup_demand == 0.0f;
}

float Axis_Monitor::joint_demand(const Axis_Output &demand) const
{
    return demand.kind == Drive_Kind::TORQUE ? demand.torque_nm
         : demand.kind == Drive_Kind::VOLTAGE ? demand.voltage_v : 0.0f;
}

void Axis_Monitor::shape(Axis_Output &demand, float cap)
{
    demand_ = joint_demand(demand);
    if (probing_) {
        demand_ = -static_cast<float>(opposed_direction_) * (full_probe_ ? undegraded_limit() : probe_demand_);
    } else if (limit_test_us_) {
        demand_ = -demand_;
    }
    demand_ = demand_ > cap ? cap : demand_ < -cap ? -cap : demand_;
    if (demand.kind == Drive_Kind::TORQUE) {
        demand.torque_nm = demand_;
    } else if (demand.kind == Drive_Kind::VOLTAGE) {
        demand.voltage_v = demand_;
    }
}

float Axis_Monitor::change(float to_rad, float from_rad) const
{
    return continuous_ ? wrap_angle(to_rad - from_rad) : to_rad - from_rad;
}

// A working drive slows any joint that moves against it. Travel uses the angle sensor and
// speed only its magnitude, so a wrong sign on either sensor cannot hide the motion.
bool Axis_Monitor::opposed(uint64_t now_us, float angle_rad, float rate_rads)
{
    const float speed = magnitude(rate_rads);
    if (probing_) {
        return probe(now_us, angle_rad, speed);
    }
    // A reversed motor with a high gain runs away on a small demand. Until the wiring is proven,
    // a small one counts too, but only while the joint gains speed. Braking takes speed away.
    const float load = magnitude(demand_) / undegraded_limit();
    const bool small = load < limits_.opposed_demand;
    if (load < STARTUP_OPPOSED_DEMAND || (small && proven_)) {
        opposed_direction_ = 0;
        return false;
    }
    const float slowing = small ? STARTUP_OPPOSED_SLOWING : limits_.opposed_slowing;
    const int8_t direction = demand_ > 0.0f ? 1 : -1;
    const float along = change(angle_rad, opposed_from_rad_) * static_cast<float>(direction);
    if (direction != opposed_direction_ || along > 0.0f ||
        speed < opposed_speed_rads_ * (1.0f - slowing)) {
        opposed_direction_ = direction;
        opposed_from_rad_ = angle_rad;
        opposed_speed_rads_ = opposed_entry_rads_ = speed;
        return false;
    }
    if (speed > opposed_speed_rads_) {
        opposed_speed_rads_ = speed;
    }
    // To turn the demand around on a joint that was already fast, or near its stop, would throw
    // it. A motor that drives the wrong way makes it faster still, and then it is tried.
    constexpr float FAST_RADS = 3.0f, GAINED = 1.5f;
    const bool gained = speed >= GAINED * opposed_entry_rads_;
    const bool at_limit = !continuous_ && (direction > 0 ? angle_rad <= low_rad_ : angle_rad >= high_rad_);
    if (known_ && (at_limit || (speed > FAST_RADS && !gained && !wrong_))) {
        return false;
    }
    // Once something is known to push this joint, interrupt the fight against it less often.
    if (-along > limits_.opposed_travel_rad * static_cast<float>(1U << pushes_)) {
        begin_probe(now_us, angle_rad);
    }
    return false;
}

void Axis_Monitor::begin_probe(uint64_t now_us, float angle_rad)
{
    constexpr float WEAKEST = 0.1f, STRONGEST = 0.25f;
    const float limit = undegraded_limit();
    probe_demand_ = magnitude(demand_);
    probe_demand_ = probe_demand_ < WEAKEST * limit ? WEAKEST * limit : probe_demand_ > STRONGEST * limit ? STRONGEST * limit : probe_demand_;
    full_probe_ = !known_;
    probing_ = true;
    probe_settled_ = false;
    probe_since_us_ = now_us;
    farthest_rad_ = angle_rad;
}

void Axis_Monitor::join_probe(uint64_t now_us, float angle_rad, float rate_rads)
{
    if (probing_ || known_ || !has_rate_ || !effort() || magnitude(demand_) < JOIN_DEMAND * undegraded_limit() ||
        magnitude(rate_rads) < JOIN_SPEED_RADS || (rate_rads > 0.0f) == (demand_ > 0.0f)) {
        return;
    }
    opposed_direction_ = demand_ > 0.0f ? 1 : -1;
    begin_probe(now_us, angle_rad);
}

// Runs while the demand is turned around. True if the joint follows it the wrong way.
bool Axis_Monitor::probe(uint64_t now_us, float angle_rad, float speed_rads)
{
    const bool pushed_out = !continuous_ && (opposed_direction_ > 0 ? angle_rad <= low_rad_ : angle_rad >= high_rad_);
    if (known_ && pushed_out) {
        end_probe();  // a trial is not worth a hit on the stop
        return false;
    }
    const uint64_t elapsed_us = now_us - probe_since_us_;
    const float back = change(angle_rad, farthest_rad_) * static_cast<float>(opposed_direction_);
    if (back < 0.0f) {
        farthest_rad_ = angle_rad;
    } else if (back > 0.5f * limits_.stall_travel_rad) {
        return true;
    }
    if (elapsed_us >= limits_.probe_settle_us) {
        if (!probe_settled_ || speed_rads < probe_speed_rads_) {
            probe_settled_ = true;
            probe_speed_rads_ = speed_rads;
        }
        // Speed has no sign here, so it only counts while the joint still moves away.
        if (back <= 0.0f && speed_rads - probe_speed_rads_ >= limits_.probe_speed_rads) {
            // Proof of an outside force. Fight it, another turned demand would only help it.
            end_probe();
            wrong_ = 0;
            pushes_ = PUSHES_MAX;
        } else if (elapsed_us >= limits_.probe_us) {
            end_probe();
            wrong_ = 0;
        }
    }
    return false;
}

void Axis_Monitor::end_probe()
{
    probing_ = false;
    opposed_direction_ = 0;
    if (pushes_ < PUSHES_MAX) {
        pushes_++;
    }
}

// Nobody watched for a while, so a trial that was running says nothing now. It may be tried again.
void Axis_Monitor::interrupt()
{
    limit_tested_ = limit_tested_ && !limit_test_us_;
    limit_test_us_ = 0;
    probing_ = false;
    opposed_direction_ = 0;
}

// A reversed drive holds the joint on a stop, which looks just like a hand. Turning the
// demand around pushes a healthy joint onto the stop but pulls a reversed one off it.
bool Axis_Monitor::wrong_way_at_limit(uint64_t now_us, float angle_rad)
{
    if (!limit_test_us_) {
        return false;
    }
    if (known_ && !pressed_) {
        limit_test_us_ = 0;  // no longer pushed at its limit, so what moves it now is no proof
        return false;
    }
    const float inward = limit_test_rad_ < 0.5f * (low_rad_ + high_rad_) ? 1.0f : -1.0f;
    if (change(angle_rad, limit_test_rad_) * inward > limits_.stall_travel_rad) {
        return true;
    }
    if (now_us - limit_test_us_ >= limits_.probe_us) {
        limit_test_us_ = 0;
    }
    return false;
}

void Axis_Monitor::watch_hold(uint64_t now_us, uint64_t elapsed_us, float angle_rad, float error_rad)
{
    const float error = magnitude(error_rad);
    if (on_target_.check(error <= limits_.stall_error_rad, elapsed_us, limits_.recover_us)) {
        degraded_ = Degraded::NONE;
        pushes_ = 0;
    }
    if (astray_.check(error > limits_.tracking_error_rad, elapsed_us, limits_.tracking_us) && degraded_ == Degraded::NONE) {
        degraded_ = Degraded::TRACKING;
    }
    const bool still = error > limits_.stall_error_rad &&
                       magnitude(change(angle_rad, stall_from_rad_)) <= limits_.stall_travel_rad;
    stall_from_rad_ = still ? stall_from_rad_ : angle_rad;
    if (still_.check(still, elapsed_us, limits_.stall_us) && degraded_ != Degraded::HELD) {
        degraded_ = Degraded::HELD;
        limit_tested_ = false;
    }
    // Only a joint that is pressed has a stop behind it. One that waits at its limit would be
    // thrown past it.
    const bool inward = error_rad > 0.0f ? angle_rad <= low_rad_ : angle_rad >= high_rad_;
    pressed_ = inward && magnitude(demand_) >= 0.9f * demand_limit() && (demand_ > 0.0f) == (error_rad > 0.0f);
    constexpr uint32_t PRESSED_US = 100000;
    if (pressed_long_.check(pressed_, elapsed_us, PRESSED_US) && degraded_ == Degraded::HELD && !limit_tested_ &&
        effort() && !continuous_) {
        limit_tested_ = true;
        limit_test_us_ = now_us;
        limit_test_rad_ = angle_rad;
    }
}

// Counts hot time up and cool time down, so short gaps do not restart the clock.
uint32_t Axis_Monitor::heat(uint64_t elapsed_us)
{
    const auto run = [elapsed_us](uint64_t &total_us, bool hot) {
        total_us = hot ? total_us + elapsed_us : total_us > elapsed_us ? total_us - elapsed_us : 0;
        return total_us;
    };
    const float load = magnitude(demand_);
    const bool pressing = degraded_ != Degraded::NONE &&
                          (!effort() || load >= 0.99f * full_limit_ * limits_.degraded_demand);
    uint32_t faults = 0;
    if (run(held_us_, pressing) >= limits_.held_max_us) {
        faults |= fault_bit(degraded_ == Degraded::TRACKING ? Fault::TRACKING : Fault::STALLED);
    }
    if (limits_.sustained_us && run(sustained_us_, load >= limits_.sustained_demand * full_limit_) >= limits_.sustained_us) {
        faults |= fault_bit(Fault::OVERLOAD);
    }
    return faults;
}

// Works in sample time, so a repeated or late sample is not a disagreement.
bool Axis_Monitor::mismatched(uint64_t sample_us, float angle_rad, float rate_rads)
{
    const float dt_s = seconds_from_us(static_cast<uint32_t>(sample_us - previous_us_));
    // One speed says little about what the joint did during a pause.
    constexpr float GAP_S = 0.005f;
    constexpr uint64_t SETTLE_US = 50000;  // the speed comes through a 10 ms filter
    if (dt_s > GAP_S) {
        gap_us_ = sample_us;
    } else if (sample_us - gap_us_ > SETTLE_US) {
        gap_us_ = 0;
    }
    mismatch_rad_ += gap_us_ ? 0.0f : rate_rads * dt_s - change(angle_rad, previous_rad_);
    previous_us_ = sample_us;
    previous_rad_ = angle_rad;
    if (magnitude(mismatch_rad_) > limits_.mismatch_rad) {
        return true;
    }
    if (sample_us - mismatch_since_us_ >= limits_.mismatch_us) {
        mismatch_since_us_ = sample_us;  // forget slow drift such as sensor bias
        mismatch_rad_ = 0.0f;
    }
    return false;
}

void Axis_Monitor::prove(uint64_t elapsed_us, float angle_rad, float error_rad)
{
    if (held_still_.check(magnitude(error_rad) <= limits_.startup_hold_rad, elapsed_us, limits_.startup_hold_us)) {
        proven_ = true;
    }
    const bool driven = magnitude(demand_) >= limits_.opposed_demand * demand_limit();
    const int8_t direction = !driven ? int8_t{0} : demand_ > 0.0f ? int8_t{1} : int8_t{-1};
    if (direction != prove_direction_) {
        prove_direction_ = direction;
        prove_from_rad_ = angle_rad;
    } else if (direction &&
               change(angle_rad, prove_from_rad_) * static_cast<float>(direction) >= limits_.startup_travel_rad) {
        proven_ = true;
    }
}

uint32_t Axis_Monitor::check(uint64_t now_us, uint64_t sample_us, float angle_rad, float rate_rads, float error_rad)
{
    uint32_t faults = 0;
    const uint64_t elapsed_us = now_us - checked_us_;
    checked_us_ = now_us;
    if (elapsed_us > FLIGHT_LATE_MAX_US) {
        interrupt();
    }
    // A force that wins must not throw the joint, so reduced demand may still brake fully.
    fast_ = has_rate_ && magnitude(rate_rads) > rate_max_rads_;
    if (has_rate_ && effort()) {
        bool wrong_way = opposed(now_us, angle_rad, rate_rads) || wrong_way_at_limit(now_us, angle_rad);
        // A vehicle that jerks can look like a reversed motor once. A motor known to be right
        // must do so several times in a row. Should it run away, its speed and travel stop it.
        constexpr uint8_t WRONG_MAX = 4;
        constexpr uint64_t CONFIRM_US = 2000000;
        if (wrong_ && now_us - wrong_us_ > CONFIRM_US) {
            wrong_ = 0;
        }
        if (wrong_way && known_ && ++wrong_ < WRONG_MAX) {
            wrong_us_ = now_us;
            end_probe();
            limit_test_us_ = 0;
            limit_tested_ = wrong_way = false;
        }
        faults |= wrong_way ? fault_bit(Fault::OPPOSED) : 0U;
        faults |= mismatched(sample_us, angle_rad, rate_rads) && !flight_ ? fault_bit(Fault::SENSOR_MISMATCH) : 0U;
    }
    if (limits_.stall_us) {
        watch_hold(now_us, elapsed_us, angle_rad, error_rad);
        faults |= heat(elapsed_us);
    }
    if (flight_ && !known_) {
        const float moved = magnitude(change(angle_rad, moved_from_rad_));
        if (moved >= KNOWN_STEP_RAD) {
            moved_rad_ += moved;
            moved_from_rad_ = angle_rad;
        }
        known_ = moved_rad_ >= KNOWN_TRAVEL_RAD && now_us - started_us_ >= KNOWN_US;
    }
    if (probing_ || limit_test_us_) {
        prove_direction_ = 0;  // a test demand says nothing about the wiring
    } else if (!proven_) {
        prove(elapsed_us, angle_rad, error_rad);
    }
    return faults;
}

}  // namespace Gimbal
