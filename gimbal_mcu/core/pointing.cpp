#include "kinematics.h"
#include "record.h"
#include "pointing.h"

#include <math.h>

#include "units.h"

namespace Gimbal {

namespace {

// Stabiliser joint signs to the controller's: both right-handed about the vehicle's axes
// for an upright gimbal, except that the stabiliser counts yaw to the left.
constexpr float joint_sign(uint8_t axis)
{
    return axis == YAW ? -1.0f : 1.0f;
}

}  // namespace

bool Pointing::init(const Profile &profile, const Gain_Set &gains, Stabiliser_Config config)
{
    const Motor_Load load = controller_.load();
    *this = Pointing{};
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const Axis_Profile &axis = profile.axis[i];
        if (!axis.present || axis.continuous || axis.centre_rad != 0.0f || axis.drive != Drive_Kind::VOLTAGE) {
            return false;
        }
        config.rate_max_rads[i] = lesser(axis.rate_max_rads, config.rate_max_rads[i]);
        config.accel_max_radss[i] = lesser(axis.accel_max_radss, config.accel_max_radss[i]);
        config.joint_min_rad[i] = i == YAW ? -axis.max_rad : axis.min_rad;
        config.joint_max_rad[i] = i == YAW ? -axis.min_rad : axis.max_rad;
    }
    config.timing = profile.timing;
    controller_.set_load(load);
    if (controller_.init(profile, gains) != Config_Error::NONE || !stabiliser_.init(config)) {
        return false;
    }
    ticks_per_ms_ = config.tick_hz / 1000U;
    input_.yaw_mode = Yaw_Mode::FOLLOW;
    return true;
}

bool Pointing::clear_fault()
{
    if (!controller_.clear_fault()) {
        return false;  // and a gimbal in flight is not disturbed
    }
    stabiliser_.clear_faults();
    last_us_ = 0;  // a count that was refused may now step to the true one, which is no speed
    return true;
}

Command_Result Pointing::frame_result(const Command &command) const
{
    if (command.mode != Mode::ANGLE && command.mode != Mode::RATE) {
        return Command_Result::ACCEPTED;  // a stop needs no reference, and a recentre ends at the joints' zero
    }
    constexpr uint8_t LEVEL_AXES = axis_bit(ROLL) | axis_bit(PITCH);
    if ((command.axes & ~command.earth_axes & LEVEL_AXES) || (command.earth_axes & ~command.axes)) {
        return Command_Result::BAD_FRAME;
    }
    if (!status_.aligned) {
        return Command_Result::NO_ATTITUDE;
    }
    if (command.mode == Mode::ANGLE && (command.earth_axes & axis_bit(YAW)) && !stabilised_.heading_valid) {
        return Command_Result::NO_HEADING;
    }
    return Command_Result::ACCEPTED;
}

void Pointing::apply(const Command &command)
{
    if (command.mode == Mode::KEEP_ALIVE) {
        return;
    }
    const bool yaw = (command.axes & axis_bit(YAW)) != 0;
    const bool lock = (command.earth_axes & axis_bit(YAW)) != 0;
    const float side = inverted() ? -1.0f : 1.0f;
    if (yaw) {
        input_.yaw_mode = lock && command.mode != Mode::RECENTER ? Yaw_Mode::LOCK : Yaw_Mode::FOLLOW;
    }
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const bool turns = command.mode == Mode::RATE && (command.axes & axis_bit(i));
        input_.rate_rads[i] = turns ? joint_sign(i) * command.rate_rads[i] : 0.0f;
    }
    switch (command.mode) {
    case Mode::ANGLE:
    case Mode::RECENTER: {
        const bool centre = command.mode == Mode::RECENTER;
        Pointing_Goal goal{};
        goal.axes = command.axes;
        if (!centre) {
            goal.roll_rad = command.angle_rad[ROLL];
            goal.pitch_rad = side * command.angle_rad[PITCH];
            goal.yaw_rad = -side * command.angle_rad[YAW];
            goal.yaw_is_heading = lock && yaw;
            if (goal.yaw_is_heading && inverted()) {
                goal.yaw_rad -= PI_F;  // an inverted gimbal's axes start facing the other way
            }
        }
        stabiliser_.point(goal);
        break;
    }
    case Mode::RATE:
        // An axis that goes on turning keeps its speed.
        stabiliser_.stop(stabiliser_.pointed() ? ALL_AXES : static_cast<uint8_t>(ALL_AXES & ~command.axes));
        break;
    case Mode::HOLD:
    case Mode::KEEP_ALIVE:
        // A repeated stop keeps the pose of the first one, also if the joint limits have
        // since carried the camera away from it.
        if (moving_axes_) {
            finish(ALL_AXES);
        }
        break;
    }
    moving_axes_ = command.mode == Mode::HOLD ? uint8_t{0} : command.axes;
}

// The motion is over. Only the given axes give up a target that is out of reach.
void Pointing::finish(uint8_t axes)
{
    for (float &rate : input_.rate_rads) {
        rate = 0.0f;
    }
    stabiliser_.hold(axes);
    moving_axes_ = 0;
}

// The most an axis may get now, whoever asks: the controller, a trial of its monitor or the stabiliser.
float Pointing::ceiling(uint8_t axis) const
{
    return lesser(controller_.ceiling(axis), stabilised_.ceiling_v);
}

// Joint speed from the encoders. The gyro cannot tell it from the vehicle's own turning.
void Pointing::measure(uint64_t now_us)
{
    constexpr float FILTER_S = 0.01f;
    const float dt_s = now_us > last_us_ ? static_cast<float>(static_cast<uint32_t>(now_us - last_us_)) * 1.0e-6f : 0.0f;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const float turned = stabilised_.joint_rad[i] - last_joint_rad_[i];
        if (last_us_ && dt_s > 0.0f) {
            joint_rads_[i] += (turned / dt_s - joint_rads_[i]) * dt_s / (FILTER_S + dt_s);
        }
        last_joint_rad_[i] = stabilised_.joint_rad[i];
    }
    last_us_ = now_us;
}

void Pointing::supervise(uint64_t now_us, Output &output)
{
    // LEVEL turns slowly on purpose, so a large error there is not poor tracking.
    constexpr float GENTLE_RAD = 0.17453293f;
    Sample sample;  // every member of both records is set below
    sample.time_us = now_us;
    // In flight a railed IMU leaves driven motors on. It does not let them start.
    const bool unfit = held_.state != State::ACTIVE && (stabilised_.doubts & sensor_fault_bit(Sensor_Fault::IMU_SATURATED));
    sample.valid_axes = stabilised_.faults || unfit ? uint8_t{0} : ALL_AXES;
    sample.aircraft = input_.aircraft;
    // A joint that cannot be where its encoder says waits in CHECKS, like one without calibration.
    const uint8_t implausible = held_.state == State::ACTIVE ? uint8_t{0} : stabilised_.implausible_axes;
    sample.calibrated_axes = static_cast<uint8_t>(ALL_AXES & ~(uncalibrated_axes_ | implausible));
    sample.drive_fault_axes = drive_fault_axes_;
    sample.drive_fault_time_us = drive_fault_time_us_;
    drive_fault_axes_ = uncalibrated_axes_ = 0;
    Pointing_Demand demand;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        sample.angle_rad[i] = joint_sign(i) * stabilised_.joint_rad[i];
        sample.rate_rads[i] = joint_sign(i) * joint_rads_[i];
        demand.error_rad[i] = joint_sign(i) * clamp(stabilised_.error_rad[i], GENTLE_RAD);
        demand.setpoint_rad[i] = sample.angle_rad[i] + demand.error_rad[i];
        demand.voltage_v[i] = q_voltage(i, stabilised_.q_v[i]);
        demand.ceiling_v[i] = ceiling(i);
    }
    const Command *command = has_stop_ ? &stop_ : has_pending_ ? &pending_ : nullptr;
    (has_stop_ ? has_stop_ : has_pending_) = false;
    demand.frame_result = command ? frame_result(*command) : Command_Result::NONE;
    const Source owner = held_.lease_source;
    controller_.step(now_us, sample, command, output, &demand);
    const bool active = output.state == State::ACTIVE;
    if (command && active && output.lease_source != owner && moving_axes_) {
        finish(ALL_AXES);  // a new owner starts afresh, also if its first target is refused
    }
    if (output.command_result == Command_Result::ACCEPTED) {
        apply(*command);
    }
    if (!active) {
        finish(ALL_AXES);
    } else if (moving_axes_ && now_us >= controller_.motion_expiry_us()) {
        finish(moving_axes_);  // the horizon of the others is still wanted
    } else if (stabilised_.state == Stabiliser_State::CENTRE) {
        for (float &rate : input_.rate_rads) {
            rate = 0.0f;  // the attitude was lost, which cancels the motion
        }
    }
    if (output.recentre) {
        Command neutral{};
        neutral.mode = Mode::RECENTER;
        neutral.axes = ALL_AXES;
        apply(neutral);
        moving_axes_ = 0;  // no lease ends it, and no stop
    }
    if (!active) {
        input_.yaw_mode = Yaw_Mode::FOLLOW;
    }
    input_.enable = active;
    input_.held_axes = output.degraded_axes;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        input_.voltage_limit_v[i] = active ? controller_.demand_limit(i) : 0.0f;
    }
}

void Pointing::report(const Output &output)
{
    const float side = inverted() ? -1.0f : 1.0f;
    const bool known = stabilised_.attitude_status == Attitude_Status::VALID ||
                       stabilised_.attitude_status == Attitude_Status::COASTING;
    status_.state = stabilised_.state;
    status_.mount = stabilised_.mount;
    status_.aligned = output.state == State::ACTIVE && known && stabilised_.mount != Mount::UNKNOWN &&
                      (stabilised_.state == Stabiliser_State::STABILISE || stabilised_.state == Stabiliser_State::LEVEL);
    // Also when the attitude is given up, which is what a failed gyro leads to.
    status_.horizon_degraded = stabilised_.attitude_degraded;
    status_.angle_rad[ROLL] = stabilised_.attitude.roll_rad;
    status_.angle_rad[PITCH] = side * stabilised_.attitude.pitch_rad;
    status_.angle_rad[YAW] = -side * stabilised_.joint_rad[YAW];
    status_.rate_rads[ROLL] = joint_rads_[ROLL];
    status_.rate_rads[PITCH] = side * joint_rads_[PITCH];
    status_.rate_rads[YAW] = -side * joint_rads_[YAW];
    status_.yaw_mode = input_.yaw_mode;
    status_.heading_valid = stabilised_.heading_valid;
    status_.heading_rad = wrap_pi(inverted() ? stabilised_.heading_rad + PI_F : -stabilised_.heading_rad);
    status_.heading_held = stabilised_.heading_held;
    status_.limited_axes = stabilised_.limited_axes;
    status_.sensor_faults = stabilised_.faults;
    status_.imu_railed = (stabilised_.doubts & sensor_fault_bit(Sensor_Fault::IMU_SATURATED)) != 0;
    status_.implausible_axes = stabilised_.implausible_axes;
}

// The controller takes one command each millisecond. The owner's stop has a place of its own
// and goes first. Another sender's stop is not replaced by what follows it either.
// The controller refuses anything else, which must not cost the owner its command.
bool Pointing::entitled(const Command &command) const
{
    return command.source == held_.lease_source || (command.takeover && command.mode != Mode::KEEP_ALIVE);
}

void Pointing::queue(const Command &command)
{
    if (command.mode == Mode::HOLD && command.source == held_.lease_source) {
        stop_ = command;
        has_stop_ = true;
        if (has_pending_ && pending_.source == command.source) {
            has_pending_ = false;  // the stop is newer
        }
    } else if (!has_pending_ || entitled(command) > entitled(pending_) ||
               (entitled(command) == entitled(pending_) && (pending_.mode != Mode::HOLD || command.mode == Mode::HOLD))) {
        pending_ = command;
        has_pending_ = true;
    }
}

void Pointing::step(const Pointing_Input &input, const Command *command, Output &output)
{
    input_.time_us = input.time_us;
    input_.imu = input.imu;
    input_.imu_valid = input.imu_valid;
    input_.encoder = input.encoder;
    input_.aircraft = input.aircraft;
    tick_++;
    controller_.applied(input.time_us, applied_v_);  // since the last tick
    stabiliser_.step(input_, stabilised_);
    if (input.drive_fault_axes && !drive_fault_axes_) {
        const bool known = input.drive_fault_time_us && input.drive_fault_time_us <= input.time_us;
        drive_fault_time_us_ = known ? input.drive_fault_time_us : input.time_us;
    }
    drive_fault_axes_ |= input.drive_fault_axes;
    uncalibrated_axes_ |= static_cast<uint8_t>(ALL_AXES & ~input.calibrated_axes);
    if (command) {
        queue(*command);
    }
    held_.command_result = Command_Result::NONE;
    // Half a millisecond from the estimator, to spread the work over the ticks.
    const bool supervised = tick_ % ticks_per_ms_ == ticks_per_ms_ / 2U;
    if (tick_ % ticks_per_ms_ == (ticks_per_ms_ > 1 ? ticks_per_ms_ / 2U - 1U : 0U)) {
        measure(input.time_us);
        report(held_);
    }
    if (supervised) {
        supervise(input.time_us, held_);
    }
    // Do not wait for the controller's next turn to stop.
    const bool inhibit = stabilised_.faults || drive_fault_axes_ || uncalibrated_axes_ ||
                         controller_.state() != State::ACTIVE;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (inhibit || !(held_.enabled_axes & axis_bit(i))) {
            held_.axis[i] = Axis_Output{};
        } else if (!supervised && !controller_.testing(i)) {  // the controller has just set its own
            const float limit = controller_.demand_limit(i);
            held_.axis[i].voltage_v = clamp(q_voltage(i, stabilised_.q_v[i]), limit);
        }
    }
    if (inhibit) {
        held_.enabled_axes = 0;
    }
    // The last word on every voltage, wherever it came from.
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        held_.axis[i].voltage_v = clamp(held_.axis[i].voltage_v, ceiling(i));
        applied_v_[i] = held_.axis[i].voltage_v;
    }
    copy_record(output, held_);
}

}  // namespace Gimbal
