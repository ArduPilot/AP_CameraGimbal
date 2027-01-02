// Portable gimbal controller. This is the public core API.
//
// The caller owns each instance and calls every method from one context, or provides
// its own exclusion. Parsing, storage, logging and blocking work stay outside step().
#pragma once

#include "algorithm.h"
#include "lasting.h"
#include "monitor.h"
#include "profile.h"
#include "motor_load.h"
#include "trajectory.h"
#include "types.h"

namespace Gimbal {

class Controller {
public:
    // Erases all state and copies both records. Until this succeeds every step is
    // inhibited with Fault::CONFIG, which clear_fault() cannot remove.
    Config_Error init(const Profile &profile, const Gain_Set &gains);

    // Request arming in the next step, which must still be healthy. The request is
    // never kept for later. The source owns the lease from that tick. Refused between a
    // disarm and the next step, so that every drive sees an inhibited output first.
    bool arm(Source source);

    // Drop setpoints, integrators, lease and any arm request now. The previously
    // published output stays with the driver until the next step or a driver inhibit.
    void disarm();

    // Return from FAULT to CHECKS. Arming is then a separate request.
    bool clear_fault();

    // Refused while ACTIVE or without an accepted profile. Faults are still recorded, except
    // late ticks, because flash writes may pause them. Leaving then returns to FAULT.
    bool enter_update();
    bool leave_update();

    // Advance one tick. A null command means no new request. Output is always written
    // and begins inhibited. Any failure on a present axis inhibits all axes this tick.
    // With a pointing demand, its voltages replace the joint algorithm's and its verdict
    // decides on earth targets. Without one every earth target is refused.
    void step(uint64_t now_us, const Sample &sample, const Command *command, Output &output,
              const Pointing_Demand *pointing = nullptr);
    float demand_limit(uint8_t axis) const { return load_.limit_v(axis, axis_[axis].monitor.demand_limit()); }
    // The axis monitor is trying the motor. Its own demand must then reach the drive unchanged.
    // How warm the motors are. The board keeps it over a warm reset, and gives it back after init.
    // The most an axis may get now, whatever asks for it. demand_limit() can be lower, for a normal demand.
    float ceiling(uint8_t axis) const { return load_.limit_v(axis, axis_[axis].monitor.undegraded_limit()); }
    // Pointing sets voltages between the steps, and reports all of them here.
    void applied(uint64_t now_us, const float (&voltage_v)[AXIS_COUNT]);
    const Motor_Load_State &motor_load() const { return load_.state(); }
    void restore_motor_load(const Motor_Load_State &state) { load_.restore(state); }
    const Motor_Load &load() const { return load_; }
    void set_load(const Motor_Load &load) { load_ = load; }  // over a new object
    bool pausing() const { return pause_left_us_ != 0; }  // drives are reduced after a late tick in flight
    bool testing(uint8_t axis) const { return axis_[axis].monitor.testing(); }
    uint64_t motion_expiry_us() const { return motion_expiry_us_; }

    State state() const { return state_; }
    const Counters &counters() const { return counters_; }
    static const Algorithm_Descriptor &algorithm() { return Selected_Algorithm::descriptor; }

private:
    struct Axis_State {
        Trajectory trajectory;
        Selected_Algorithm algorithm;
        Axis_Monitor monitor;
    };

    uint32_t check_time(uint64_t now_us);
    uint32_t check_motion(uint64_t now_us, const Sample &sample);
    static constexpr uint32_t DRIVEN_ON_US = 50000;
    static constexpr float DRIVING = 0.25f;  // less of the demand limit does not make a joint run away
    void watch_load(uint64_t now_us);
    bool driven_on(uint8_t i, bool upward) const;
    uint32_t check_sample(uint64_t now_us, uint64_t elapsed_us, const Sample &sample);
    void latch(uint32_t faults, uint64_t now_us);
    void stop(State next, Stop_Reason reason);
    void activate(uint64_t now_us, const Sample &sample);
    Command_Result check_command(uint64_t now_us, const Command &command) const;
    void accept(const Command &command);
    bool control(const Sample &sample, float dt_s, Output &output);
    void publish(Output &output) const;

    Profile profile_{};
    Axis_State axis_[AXIS_COUNT]{};
    Counters counters_{};
    uint64_t last_us_{};
    uint64_t last_sample_us_{};
    uint64_t lease_start_us_{};
    uint64_t last_receipt_us_{};
    uint64_t motion_expiry_us_{};
    uint64_t fault_time_us_{};
    uint64_t drive_fault_time_us_{};
    uint32_t fault_bits_{};
    State state_{State::BOOT};
    Fault primary_fault_{Fault::NONE};
    Stop_Reason stop_reason_{Stop_Reason::NONE};
    uint32_t lost_us_{};     // flight rule: time lost to pauses, drained slowly
    uint32_t pause_left_us_{};  // flight rule: good time still needed before driving again
    uint64_t loaded_us_{};
    bool recentre_{};          // load_ asked for it since the last step
    Motor_Load load_{};         // voltage drives only
    Lasting driven_on_[AXIS_COUNT]{};
    uint8_t inside_axes_{};  // have been within their travel since arming
    Source lease_source_{Source::NONE};
    Source arm_source_{Source::NONE};
    const Pointing_Demand *pointing_{};  // only during step()
    uint8_t present_axes_{};
    uint8_t uncalibrated_axes_{};
    bool stop_unseen_{};  // disarmed, but no inhibited output published yet
    bool stopped_{};      // the newest receipt time carried a stop or a refused target
    bool configured_{};
    bool has_sample_{};
};

}  // namespace Gimbal
