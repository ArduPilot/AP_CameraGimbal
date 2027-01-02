#include "kinematics.h"
#include "record.h"
#include "stabiliser.h"

#include <math.h>

#include "units.h"

namespace Gimbal {

namespace {

constexpr float STOCK_TICK_HZ = 4000.0f;
constexpr float ANGLE_HZ = 500.0f;
constexpr float RAD_PER_COUNT = 0.001533981f;
constexpr float COUNTS_PER_RAD = 651.8986f;
constexpr float SHAPE_S = 0.002f;

// Roll, pitch, yaw. V per rad/s unless noted.
constexpr Loop_Gains STABILISE_ANGLE = {55.0f, 1.0e-4f, 0.0f, 100.0f, 45.0f};  // rad/s per rad
constexpr Loop_Gains STABILISE_RATE[AXIS_COUNT] = {
    {4.0f, 0.1f, 1.0f, 4.5f, 5.0f}, {2.0f, 0.1f, 2.8f, 4.5f, 5.0f}, {4.0f, 0.1f, 1.0f, 4.5f, 5.0f}};
constexpr Loop_Gains LEVEL_ANGLE = {10.0f, 0.0f, 0.0f, 50.0f, 1.0f};  // rad/s per rad
constexpr Loop_Gains LEVEL_RATE[AXIS_COUNT] = {
    {1.3f, 0.05f, 0.5f, 2.0f, 2.0f}, {1.1f, 0.05f, 0.5f, 2.0f, 2.0f}, {1.5f, 0.05f, 0.5f, 2.0f, 2.0f}};
constexpr Loop_Gains CENTRE[AXIS_COUNT] = {  // V per rad, at 500 Hz
    {13.0f, 0.13f, 350.0f, 1.0f, 2.0f}, {11.0f, 0.11f, 250.0f, 1.0f, 2.0f}, {15.0f, 0.15f, 450.0f, 1.0f, 2.0f}};

constexpr float FOLLOW_GAIN = 0.6f * 2.0e-5f;  // rad/s per squared count
constexpr float LIMIT_RECOVERY_VS = 10.0f;
constexpr float HELD_INTEGRAL_V = 0.5f;
constexpr uint32_t HEADING_SETTLE_MS = 200;
constexpr float STICK_FULL = 500.0f;
constexpr float STICK_DEAD = 1.0f;

// Advance a target at a stick rate, slowing linearly over the last 5 degrees of travel.
void move_at_rate(float &target, float stick, float low, float high)
{
    constexpr float EASE_RAD = 0.08726646f;
    constexpr float STEP = SHAPE_S * 0.0017453292f * 1.5f;
    if (stick > STICK_DEAD && target < high) {
        const float left = high - target;
        target += (stick - STICK_DEAD) * STEP * (left < EASE_RAD ? left / EASE_RAD : 1.0f);
    } else if (stick < -STICK_DEAD && target > low) {
        const float left = target - low;
        target += (stick + STICK_DEAD) * STEP * (left < EASE_RAD ? left / EASE_RAD : 1.0f);
    }
}

// Gains speed and brakes at no more than accel. The sign of speed is the direction, so that a goal
// behind the camera starts from rest. The last bit is 7.5/s times the distance, as in stock.
void approach(float &target, float goal, float &speed, float rate_max_rads, float accel_radss)
{
    constexpr float CREEP_RADS = 0.026179939f, CLOSING_PER_S = 7.5f;
    const float distance = fabsf(goal - target), side = goal < target ? -1.0f : 1.0f;
    float rads = lesser(greater(speed * side, 0.0f) + accel_radss * SHAPE_S, rate_max_rads);
    rads = lesser(rads, greater(lesser(CLOSING_PER_S * distance, sqrtf(2.0f * accel_radss * distance)), CREEP_RADS));
    speed = rads * side;
    target = distance <= rads * SHAPE_S ? goal : target + speed * SHAPE_S;
}

// A commanded speed rises by at most step, and falls at once.
float ramp(float from, float to, float step)
{
    from = from * to < 0.0f ? 0.0f : from;
    return fabsf(to) <= fabsf(from) ? to : from + clamp(to - from, step);
}

// Stock's approach: 75 deg/s^2 up to 75 deg/s, then 7.5/s times the distance left.
void move_to_goal(float &target, float goal, float &speed, float rate_max_rads)
{
    constexpr float UNIT_RAD = 0.0017453292f;  // speed is in tenths of a degree per step
    speed = lesser(speed + 0.003f, 1.5f * (rate_max_rads / Stabiliser::RATE_MAX_RADS));
    const float distance = fabsf(target - goal);
    const float step = lesser(lesser(speed, greater(distance * 8.594367f, 0.03f)) * UNIT_RAD, distance);
    if (distance <= step) {
        target = goal;
    } else {
        target += target < goal ? step : -step;
    }
}

// The angle equal to value up to whole turns that lies nearest to near.
float unwrapped(float value, float near)
{
    return near + wrap_turns(value - near);
}

}  // namespace

bool Stabiliser::init(const Stabiliser_Config &config)
{
    *this = Stabiliser{};
    const uint32_t hz = config.tick_hz;
    bool valid = hz == 1000 || hz == 2000 || hz == 4000 || hz == 8000;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        valid = valid && config.neutral_count[i] < Sensor_Guard::ENCODER_COUNTS &&
                config.joint_min_rad[i] < 0.0f && config.joint_max_rad[i] > 0.0f &&
                config.accel_max_radss[i] > 0.0f && config.rate_max_rads[i] > 0.0f && config.rate_max_rads[i] <= RATE_MAX_RADS &&
                config.joint_min_rad[i] > -PI_F && config.joint_max_rad[i] < PI_F;
    }
    if (!valid || !imu_.configure(config.imu, static_cast<float>(hz))) {
        return false;
    }
    config_ = config;
    ticks_per_ms_ = static_cast<uint16_t>(hz / 1000U);
    ticks_per_angle_ = static_cast<uint16_t>(2U * ticks_per_ms_);
    restart();
    configured_ = true;
    return true;
}

void Stabiliser::restart()
{
    imu_.reset();
    estimator_.reset();
    estimator_.set_stock(config_.stock_heading);
    vehicle_.reset();
    guard_.configure(config_.tick_hz, config_.timing == Timing_Rule::FLIGHT);
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        centre_lp_[i] = q_v_[i] = 0.0f;
    }
    mount_ = Mount::UNKNOWN;
    detect_mount_ = true;
    holding_ = heading_goal_ = false;
    pointed_axes_ = 0;
    target_roll_ = 0.0f;
    angle_active_ = angle_started_ = aided_ = previous_aided_ = false;
    tick_ = 0;
    enter(Stabiliser_State::OFF);
    angle_tick_ = 0;
}

void Stabiliser::clear_faults()
{
    if (configured_) {
        faults_ = 0;
        restart();
    }
}

void Stabiliser::enter(Stabiliser_State state)
{
    state_ = state;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        switch (state) {
        case Stabiliser_State::STABILISE:
            angle_[i].configure(STABILISE_ANGLE, ANGLE_HZ, ANGLE_HZ);
            rate_[i].configure(STABILISE_RATE[i], STOCK_TICK_HZ, static_cast<float>(config_.tick_hz));
            break;
        case Stabiliser_State::LEVEL:
            angle_[i].configure(LEVEL_ANGLE, ANGLE_HZ, ANGLE_HZ);
            rate_[i].configure(LEVEL_RATE[i], STOCK_TICK_HZ, static_cast<float>(config_.tick_hz));
            break;
        case Stabiliser_State::CENTRE:
            angle_[i].configure(CENTRE[i], ANGLE_HZ, ANGLE_HZ);
            rate_[i].reset();
            break;
        case Stabiliser_State::OFF:
            angle_[i].reset();
            rate_[i].reset();
            break;
        }
    }
    centre_start_ = true;
    yaw_turned_ = 0.0f;
    state_ticks_ = centre_ticks_ = stall_ticks_ = stop_ticks_ = 0;
    overloaded_ = Lasting{};
    overload_ = false;
    angle_tick_ = static_cast<uint16_t>(ticks_per_angle_ - 1U);  // run the slow loop in the next tick
}

bool Stabiliser::command_angle(float pitch_rad, float yaw_rad)
{
    if (!configured_ || !(fabsf(pitch_rad) < 100.0f) || !(fabsf(yaw_rad) < 100.0f)) {
        return false;
    }
    goal_pitch_ = within(pitch_rad, PITCH_MIN_RAD, PITCH_MAX_RAD);
    goal_yaw_ = clamp(yaw_rad, YAW_MAX_RAD);
    goal_roll_ = target_roll_;
    heading_goal_ = returning_ = false;
    pointed_axes_ = 0;
    angle_active_ = true;
    estimator_.boost();
    vehicle_.resync();
    return true;
}

bool Stabiliser::point(const Pointing_Goal &goal)
{
    constexpr float LARGE_RAD = 0.08726646f;
    const float wanted[AXIS_COUNT] = {goal.roll_rad, goal.pitch_rad, goal.yaw_rad};
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (!configured_ || ((goal.axes & axis_bit(i)) && !__builtin_isfinite(wanted[i]))) {
            return false;
        }
    }
    const float roll = !(goal.axes & axis_bit(ROLL)) ? target_roll_ : within(goal.roll_rad, config_.joint_min_rad[ROLL], config_.joint_max_rad[ROLL]);
    const float pitch = !(goal.axes & axis_bit(PITCH)) ? target_pitch_ : within(goal.pitch_rad, PITCH_MIN_RAD, PITCH_MAX_RAD);
    // Stock trusts gravity more for a while after a command. Do so for real moves only, or
    // an autopilot that repeats its target would keep the estimator in that mode.
    if (fabsf(pitch - target_pitch_) > LARGE_RAD || fabsf(roll - target_roll_) > LARGE_RAD) {
        estimator_.boost();
    }
    stop(pointed_axes_ ? static_cast<uint8_t>(ALL_AXES & ~goal.axes) : ALL_AXES);  // a repeated goal goes on smoothly
    goal_roll_ = roll;
    goal_pitch_ = pitch;
    if (!(goal.axes & axis_bit(YAW))) {
        // stays where it stopped
    } else if (goal.yaw_is_heading) {
        heading_goal_ = true;
        returning_ = false;
        goal_heading_ = wrap_turns(goal.yaw_rad);
    } else {
        heading_goal_ = returning_ = false;
        goal_yaw_ = within(goal.yaw_rad, config_.joint_min_rad[YAW], config_.joint_max_rad[YAW]);
    }
    pointed_axes_ = goal.axes;
    angle_active_ = true;
    return true;
}

void Stabiliser::stop(uint8_t axes)
{
    if (axes & axis_bit(ROLL)) {
        slew_roll_ = roll_rads_ = 0.0f;
        goal_roll_ = target_roll_;
    }
    if (axes & axis_bit(PITCH)) {
        slew_pitch_ = stick_pitch_ = 0.0f;
        goal_pitch_ = target_pitch_;
    }
    if (axes & axis_bit(YAW)) {
        slew_yaw_ = stick_yaw_ = 0.0f;
        heading_goal_ = false;
        goal_yaw_ = returning_ ? goal_yaw_ : target_yaw_;  // back to where a knock found it
    }
    pointed_axes_ = static_cast<uint8_t>(pointed_axes_ & ~axes);
    angle_active_ = angle_active_ && pointed_axes_;
    resume_ = resume_ && axes != ALL_AXES;
}

void Stabiliser::step(const Stabiliser_Input &input, Stabiliser_Output &output)
{
    clear_record(output);
    output.state = Stabiliser_State::OFF;
    if (!configured_) {
        output.faults = sensor_fault_bit(Sensor_Fault::TIMING);
        return;
    }
    const bool first = tick_ == 0;
    if (!first && (input.time_us <= last_us_ || input.time_us - last_us_ > pause_max_us())) {
        faults_ |= sensor_fault_bit(Sensor_Fault::TIMING);
    }
    const uint32_t elapsed_us = first || input.time_us <= last_us_ ? 0U : static_cast<uint32_t>(input.time_us - last_us_);
    last_us_ = input.time_us;
    tick_us_ = elapsed_us > FLIGHT_LATE_MAX_US ? elapsed_us : 1000U / ticks_per_ms_;
    if (!config_.stock_heading && elapsed_us > FLIGHT_LATE_MAX_US) {
        gap_ = true;
        for (uint8_t i = 0; i < AXIS_COUNT; i++) {
            angle_[i].resume();
            rate_[i].resume();
        }
    }
    tick_++;

    faults_ |= guard_.check_raw(input.imu_valid, input.imu, input.encoder, count_, elapsed_us);
    vehicle_.receive(input.time_us, input.aircraft);
    // A word on its rail says nothing about the rate, so keep the one before it. If it lasts,
    // the gyro loops stop below.
    if (input.imu_valid && !guard_.gyro_on_rail()) {
        imu_.update(input.imu);
    }
    if (guard_.gyro_railed() && !faults_) {
        estimator_.reacquire();
        if (state_ == Stabiliser_State::STABILISE || state_ == Stabiliser_State::LEVEL) {
            lose_attitude();
        }
    }
    control(input);
    if (tick_ % ticks_per_ms_ == 0) {
        estimate(input);
        if (tick_ % ticks_from_ms(1000) == 0) {
            vehicle_.end_second();
        }
    }
    if (tick_ % ticks_per_ms_ == ticks_per_ms_ - 1U) {
        // Away from the estimator and the controller. The attitude is this millisecond's.
        faults_ |= supervise(input);
    }

    if (faults_) {
        if (state_ != Stabiliser_State::OFF) {
            enter(Stabiliser_State::OFF);
        }
        for (float &q : q_v_) {
            q = 0.0f;
        }
    }
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        output.q_v[i] = q_v_[i];
        output.joint_rad[i] = joint_rad_[i];
    }
    output.state = state_;
    output.ceiling_v = state_ == Stabiliser_State::STABILISE ? STABILISE_RATE[ROLL].output_limit
                     : state_ == Stabiliser_State::OFF ? 0.0f : CENTRE[ROLL].output_limit;
    output.mount = mount_;
    output.attitude_status = estimator_.status();
    // Where stock assumes the stops, and 10 degrees for stops that differ and a camera that sank into them.
    constexpr float BEYOND = 114.0f;
    static constexpr float LOWEST[AXIS_COUNT] = {-290.0f - BEYOND, -1490.0f - BEYOND, -1890.0f - BEYOND};
    static constexpr float HIGHEST[AXIS_COUNT] = {290.0f + BEYOND, 495.0f + BEYOND, 1890.0f + BEYOND};
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        if (guard_.lifeless(i) || joint_counts_[i] < LOWEST[i] || joint_counts_[i] > HIGHEST[i]) {
            output.implausible_axes |= axis_bit(i);
        }
    }
    output.attitude_degraded = estimator_.degraded() || guard_.doubtful();
    output.attitude = attitude_;
    output.target_rad[ROLL] = target_roll_;
    output.target_rad[PITCH] = target_pitch_;
    output.target_rad[YAW] = target_yaw_;
    output.faults = faults_;
    output.doubts = guard_.doubts();
    output.aided = aided_;
    output.moving = angle_active_;
    output.heading_valid = aided_ && vehicle_.heading_ready(HEADING_SETTLE_MS);
    output.heading_rad = heading_;
    output.heading_held = heading_goal_ && state_ == Stabiliser_State::STABILISE;
    if (state_ == Stabiliser_State::STABILISE || state_ == Stabiliser_State::LEVEL) {
        for (uint8_t i = 0; i < AXIS_COUNT; i++) {
            output.error_rad[i] = angle_[i].error();
        }
        output.limited_axes = limited_axes_;
    } else if (state_ == Stabiliser_State::CENTRE) {
        for (uint8_t i = 0; i < AXIS_COUNT; i++) {
            output.error_rad[i] = angle_[i].error() * (i == ROLL ? -1.0f : 1.0f);
        }
    }
}

void Stabiliser::control(const Stabiliser_Input &input)
{
    update_limits(input);
    if ((tick_ - 1U) % ticks_per_ms_ == 0) {
        const float sign = mount_ == Mount::INVERTED ? -1.0f : 1.0f;
        constexpr float STICK_PER_RADS = STICK_FULL / RATE_MAX_RADS;
        if (mount_ == Mount::UNKNOWN) {
            stick_pitch_ = stick_yaw_ = 0.0f;
        } else {
            const float pitch = sign * clamp(input.rate_rads[PITCH], config_.rate_max_rads[PITCH]) * STICK_PER_RADS;
            const float yaw = sign * clamp(input.rate_rads[YAW], config_.rate_max_rads[YAW]) * STICK_PER_RADS;
            const float pitch_now = stick_pitch_ + 0.01f * (pitch - stick_pitch_), yaw_now = stick_yaw_ + 0.01f * (yaw - stick_yaw_);
            constexpr float STICK_STEP = STICK_PER_RADS * 0.001f;
            stick_pitch_ = config_.stock_heading ? pitch_now : ramp(stick_pitch_, pitch_now, config_.accel_max_radss[PITCH] * STICK_STEP);
            stick_yaw_ = config_.stock_heading ? yaw_now : ramp(stick_yaw_, yaw_now, config_.accel_max_radss[YAW] * STICK_STEP);
        }
        half_rate_ = !half_rate_;
        if (!half_rate_) {
            shape_targets(input);
        }
        read_attitude();
        read_joints();
        soften_limits();
        const float yaw_step = wrap_pi(attitude_.yaw_rad - previous_yaw_);
        previous_yaw_ = attitude_.yaw_rad;
        camera_yaw_ += yaw_step;
        if (fabsf(camera_yaw_) > 400.0f) {
            camera_yaw_ = 0.0f;  // the sensor guard starts a new comparison, which costs it nothing
        }
        yaw_turned_ = config_.stock_heading ? 2.0f * yaw_step : yaw_turned_ + yaw_step;  // since the last slow loop
    }

    switch (state_) {
    case Stabiliser_State::STABILISE:
        run_stabilise(input);
        break;
    case Stabiliser_State::LEVEL:
        run_level(input);
        break;
    case Stabiliser_State::CENTRE:
        run_centre(input);
        break;
    case Stabiliser_State::OFF:
        for (float &q : q_v_) {
            q = 0.0f;
        }
        if (++angle_tick_ >= ticks_per_angle_) {
            angle_tick_ = 0;
            if (input.enable && !faults_) {
                detect_mount_ = true;
                enter(Stabiliser_State::CENTRE);
            }
        }
        break;
    }
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        q_v_[i] = clamp(q_v_[i], limit_v_[i]);  // the slow loops may have run before the limit fell
    }
    if (!input.enable && state_ != Stabiliser_State::OFF) {
        enter(Stabiliser_State::OFF);
    }
}

// A lower limit applies at once. A higher one is approached slowly so that an axis freed
// from an outside force does not receive a step.
void Stabiliser::update_limits(const Stabiliser_Input &input)
{
    const float rise = LIMIT_RECOVERY_VS / static_cast<float>(config_.tick_hz);
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const float wanted = input.voltage_limit_v[i] > 0.0f ? lesser(input.voltage_limit_v[i], 5.0f) : 0.0f;
        limit_v_[i] = tick_ == 1 ? wanted : lesser(wanted, limit_v_[i] + rise);
    }
}

void Stabiliser::hold_heading(float joint_yaw_rad)
{
    target_yaw_ = joint_yaw_rad;
    heading_offset_ = wrap_pi(heading_ - joint_yaw_rad);
}

void Stabiliser::shape_targets(const Stabiliser_Input &input)
{
    const Yaw_Mode mode = input.yaw_mode;
    if (!angle_active_) {
        move_at_rate(target_pitch_, stick_pitch_, PITCH_MIN_RAD, PITCH_MAX_RAD);
        if (mode == Yaw_Mode::LOCK && state_ == Stabiliser_State::STABILISE) {
            // The limits belong to the joint, which turns under a locked heading.
            const float turn = target_yaw_ - yaw_feedback_, joint = joint_rad_[YAW];
            move_at_rate(target_yaw_, stick_yaw_, target_yaw_ - (joint + turn - config_.joint_min_rad[YAW]),
                         target_yaw_ + (config_.joint_max_rad[YAW] - joint - turn));
            if (!config_.stock_heading) {
                find_heading();
            }
            turn_back();
        } else {
            move_at_rate(target_yaw_, stick_yaw_, -YAW_MAX_RAD, YAW_MAX_RAD);
            target_yaw_ = clamp(target_yaw_, YAW_MAX_RAD);
        }
        roll_rads_ = ramp(roll_rads_, clamp(input.rate_rads[ROLL], config_.rate_max_rads[ROLL]), config_.accel_max_radss[ROLL] * SHAPE_S);
        target_roll_ = within(target_roll_ + roll_rads_ * SHAPE_S,
                              config_.joint_min_rad[ROLL], config_.joint_max_rad[ROLL]);
    } else if (pointed_axes_) {
        slew_to_point(mode);
    } else {
        slew_angles(mode);
    }
    target_trig_ = {sinf(target_pitch_), cosf(target_pitch_), sinf(target_roll_), cosf(target_roll_)};
    angle_started_ = angle_active_;
}

void Stabiliser::slew(float &target, float goal, float &speed, uint8_t axis)
{
    if (config_.stock_heading) {
        move_to_goal(target, goal, speed, config_.rate_max_rads[axis]);
    } else {
        approach(target, goal, speed, config_.rate_max_rads[axis], config_.accel_max_radss[axis]);
    }
}

void Stabiliser::slew_angles(Yaw_Mode mode)
{
    if (!angle_started_ && mode == Yaw_Mode::LOCK) {
        // A joint target replaces the held heading, so start from the present joint angle.
        hold_heading(joint_counts_[YAW] * RAD_PER_COUNT);
        yaw_reference_ = target_yaw_;
    }
    if (target_pitch_ == goal_pitch_ && target_yaw_ == goal_yaw_) {
        slew_pitch_ = slew_yaw_ = 0.0f;
        angle_active_ = false;
        return;
    }
    slew(target_pitch_, goal_pitch_, slew_pitch_, PITCH);
    target_pitch_ = within(target_pitch_, PITCH_MIN_RAD, PITCH_MAX_RAD);
    slew(target_yaw_, goal_yaw_, slew_yaw_, YAW);
    target_yaw_ = clamp(target_yaw_, YAW_MAX_RAD);
}

void Stabiliser::hold(uint8_t axes)
{
    stop(axes);
    if (state_ != Stabiliser_State::STABILISE && state_ != Stabiliser_State::LEVEL) {
        return;
    }
    const uint8_t limited = limited_axes_ & axes;
    if (limited & axis_bit(ROLL)) {
        target_roll_ = reachable(ROLL, target_roll_, attitude_.roll_rad);
    }
    if (limited & axis_bit(PITCH)) {
        target_pitch_ = within(reachable(PITCH, target_pitch_, attitude_.pitch_rad), PITCH_MIN_RAD, PITCH_MAX_RAD);
    }
    if ((limited & axis_bit(YAW)) && state_ == Stabiliser_State::LEVEL) {
        returning_ = false;  // LEVEL holds the joint
    } else if (limited & axis_bit(YAW)) {
        target_yaw_ = reachable(YAW, target_yaw_, yaw_feedback_);
        returning_ = false;
    }
}

// A locked heading that stays out of reach falls behind by whole turns as the vehicle goes round.
// Once it can be reached on the other side, go there as to a commanded heading.
void Stabiliser::find_heading()
{
    constexpr float TURN = 2.0f * PI_F, BEHIND = PI_F + 0.17f;
    const float left = target_yaw_ - yaw_feedback_;
    if (!(limited_axes_ & axis_bit(YAW)) || state_ != Stabiliser_State::STABILISE || fabsf(left) < BEHIND) {
        return;
    }
    const float nearest = wrap_pi(left), joint = joint_rad_[YAW] + nearest;
    if (joint >= config_.joint_min_rad[YAW] && joint <= config_.joint_max_rad[YAW]) {
        goal_yaw_ = yaw_feedback_ + nearest;
        target_yaw_ = yaw_feedback_;
        slew_yaw_ = 0.0f;
        returning_ = true;
    } else if (fabsf(left) > TURN) {
        target_yaw_ -= copysignf(TURN, left);
    }
}

// The turn that puts the camera on goal_heading_, as a target in the frame of target_yaw_.
float Stabiliser::heading_goal() const
{
    constexpr float TURN = 2.0f * PI_F;
    const float joint = joint_counts_[YAW] * RAD_PER_COUNT;
    const float low = config_.joint_min_rad[YAW], high = config_.joint_max_rad[YAW];
    float wanted = joint + wrap_pi(goal_heading_ - heading_);
    const float other = wanted > 0.0f ? wanted - TURN : wanted + TURN;
    const bool reached = wanted >= low && wanted <= high, other_reached = other >= low && other <= high;
    // Behind the limits on both sides, wait on the side where the joint already is.
    if (!reached && (other_reached || (wanted > 0.0f) != (joint > 0.0f))) {
        wanted = other;
    }
    // Only whole turns come from the noisy measurement.
    const float goal = goal_heading_ - heading_offset_;
    return goal + TURN * roundf((yaw_feedback_ + wanted - joint - goal) / TURN);
}

// After a knock that LEVEL had to catch, go back to the heading that was locked.
void Stabiliser::turn_back()
{
    if (returning_ && fabsf(stick_yaw_) <= STICK_DEAD) {
        slew(target_yaw_, goal_yaw_, slew_yaw_, YAW);
        returning_ = target_yaw_ != goal_yaw_;
    } else {
        returning_ = false;
    }
}

// Something may hold a joint for as long as it likes, so a goal cannot wait for the end of LEVEL. A target may
// come back as far as the camera, which takes the drive off. Further away would throw a joint that is let go.
void Stabiliser::slew_in_level(Yaw_Mode mode)
{
    const auto come_back = [this](float &target, float goal, float &speed, uint8_t axis, float now) {
        slew(target, within(goal, lesser(target, now), greater(target, now)), speed, axis);
    };
    come_back(target_roll_, goal_roll_, slew_roll_, ROLL, attitude_.roll_rad);
    come_back(target_pitch_, goal_pitch_, slew_pitch_, PITCH, attitude_.pitch_rad);
    if (mode == Yaw_Mode::FOLLOW && !heading_goal_ && !returning_) {  // yaw aims at a joint angle here
        come_back(target_yaw_, goal_yaw_, slew_yaw_, YAW, joint_counts_[YAW] * RAD_PER_COUNT);
    }
}

void Stabiliser::slew_to_point(Yaw_Mode mode)
{
    if (state_ == Stabiliser_State::LEVEL) {
        slew_in_level(mode);
    }
    if (state_ != Stabiliser_State::STABILISE) {
        return;
    }
    if (heading_goal_) {
        if (mode != Yaw_Mode::LOCK || previous_mode_ != Yaw_Mode::LOCK) {
            return;  // starts once the yaw loop holds a heading
        }
        if (previous_aided_) {  // the yaw loop is on the vehicle's heading
            goal_yaw_ = heading_goal();
            if (limited_axes_ & axis_bit(YAW)) {
                target_yaw_ = yaw_feedback_ + wrap_pi(target_yaw_ - yaw_feedback_);  // without the turns it waited
            }
        }
    }
    slew(target_roll_, goal_roll_, slew_roll_, ROLL);
    slew(target_pitch_, goal_pitch_, slew_pitch_, PITCH);
    slew(target_yaw_, goal_yaw_, slew_yaw_, YAW);
    if (target_roll_ == goal_roll_ && target_pitch_ == goal_pitch_ && target_yaw_ == goal_yaw_) {
        slew_roll_ = slew_pitch_ = slew_yaw_ = 0.0f;
        angle_active_ = false;
    }
}

// Limits the turn asked of a joint to its travel. Within travel the target is unchanged, so
// the camera waits at the limit and leaves it without a step.
float Stabiliser::reachable(uint8_t axis, float target_rad, float feedback_rad)
{
    const float joint = joint_rad_[axis], low = config_.joint_min_rad[axis], high = config_.joint_max_rad[axis];
    const float wanted = joint + target_rad - feedback_rad;
    if (wanted >= low && wanted <= high) {
        limited_axes_ = static_cast<uint8_t>(limited_axes_ & ~axis_bit(axis));
        return target_rad;
    }
    limited_axes_ |= axis_bit(axis);
    return feedback_rad + (wanted < low ? low : high) - joint;
}

void Stabiliser::lose_attitude()
{
    const float roll = angle_active_ && pointed_axes_ ? goal_roll_ : target_roll_, pitch = angle_active_ ? goal_pitch_ : target_pitch_;
    enter(Stabiliser_State::CENTRE);
    holding_ = true;
    returning_ = false;
    stop();
    goal_roll_ = roll;
    goal_pitch_ = pitch;
    resume_ = !config_.stock_heading;
}

void Stabiliser::read_attitude()
{
    attitude_ = estimator_.attitude();
    heading_ = vehicle_.yaw_rad();
    if (mount_ == Mount::INVERTED) {
        attitude_.pitch_rad += attitude_.pitch_rad <= 0.0f ? PI_F : -PI_F;
        attitude_.roll_rad = -attitude_.roll_rad;
        attitude_.yaw_rad = -attitude_.yaw_rad;
        heading_ = -heading_;
    }
    camera_trig_ = {sinf(attitude_.pitch_rad), cosf(attitude_.pitch_rad), sinf(target_roll_), cosf(target_roll_)};
}

void Stabiliser::read_joints()
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        int32_t moved = count_[i] - config_.neutral_count[i];
        if (moved < 0) {
            moved += Sensor_Guard::ENCODER_COUNTS;
        }
        if (moved >= Sensor_Guard::ENCODER_COUNTS / 2) {
            moved -= Sensor_Guard::ENCODER_COUNTS;
        }
        joint_counts_[i] = static_cast<float>(moved);
        joint_rad_[i] = joint_counts_[i] * (i == ROLL ? -RAD_PER_COUNT : RAD_PER_COUNT);
    }
    trig_ = joint_trig(joint_rad_);
}

// The gyro loops do not see how fast a joint nears its limit, or that a steep camera on a banked
// vehicle can ask for any yaw speed. Slow the joint by what it has too much. AT_LIMIT_RADS keeps
// the steps of the encoder out of the drive.
void Stabiliser::soften_limits()
{
    constexpr float SPEED_MAX_RADS = 5.4f, SPEED_PER_RAD = 12.0f, FILTER = 0.1f, AT_LIMIT_RADS = 0.5f;
    constexpr float STEP_MAX_RAD = 0.03f;  // more is a pause, or the turn of a count past zero
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const float moved = joint_rad_[i] - last_joint_rad_[i];
        last_joint_rad_[i] = joint_rad_[i];
        joint_rads_[i] += FILTER * (fabsf(moved) < STEP_MAX_RAD ? moved * 1000.0f - joint_rads_[i] : 0.0f);
        const float up = lesser(SPEED_PER_RAD * (config_.joint_max_rad[i] - joint_rad_[i]) + AT_LIMIT_RADS, SPEED_MAX_RADS);
        const float down = greater(SPEED_PER_RAD * (config_.joint_min_rad[i] - joint_rad_[i]) - AT_LIMIT_RADS, -SPEED_MAX_RADS);
        excess_rads_[i] = config_.stock_heading ? 0.0f : greater(joint_rads_[i] - up, 0.0f) + lesser(joint_rads_[i] - down, 0.0f);
    }
}

void Stabiliser::yaw_reference(Yaw_Mode mode, float &feedback)
{
    const float joint = joint_counts_[YAW] * RAD_PER_COUNT;
    const float offset = joint_counts_[YAW] - target_yaw_ * COUNTS_PER_RAD;
    follow_lp_ = 0.75f * follow_lp_ + 0.25f * offset;
    const float gain = mode == Yaw_Mode::FOLLOW ? FOLLOW_GAIN : 0.0f;
    constexpr float PROBE_RADS = 0.034906585f;  // 2 deg/s
    constexpr float FOLLOW_MAX_RADS = 2.617994f;  // or a joint far from its target is thrown
    const float follow = gain * follow_lp_ * fabsf(follow_lp_);
    const float pull = config_.stock_heading ? follow : clamp(follow, FOLLOW_MAX_RADS);
    yaw_reference_ += yaw_turned_ + (pull + (guard_.probe_yaw() ? PROBE_RADS : 0.0f)) * SHAPE_S;
    yaw_turned_ = 0.0f;
    feedback = yaw_reference_;

    if (mode == Yaw_Mode::FOLLOW) {
        if (previous_mode_ != Yaw_Mode::FOLLOW) {
            target_yaw_ = yaw_reference_ = feedback = joint;
            follow_lp_ = 0.0f;
        }
        previous_mode_ = mode;
        return;
    }

    if (previous_mode_ != Yaw_Mode::LOCK) {
        angle_[YAW].reset();
        hold_heading(joint);
        follow_lp_ = 0.0f;
        feedback = target_yaw_;
    }
    previous_mode_ = mode;
    // Stock uses the vehicle heading at once and swings the camera while its filter catches up.
    const bool aided = aided_ && vehicle_.heading_ready(config_.stock_heading ? 0U : HEADING_SETTLE_MS);
    if (aided != previous_aided_) {
        previous_aided_ = aided;
        if (config_.stock_heading) {
            hold_heading(joint);  // locks whatever the joint shows now
            feedback = target_yaw_;
        }
        heading_offset_ = wrap_pi(heading_ - feedback);  // the other reference takes over where this one is
    } else if (aided) {
        feedback = target_yaw_ + unwrapped(heading_ - heading_offset_ - target_yaw_, feedback - target_yaw_);
    }
    // Turns add up while the vehicle circles under a heading goal. Keep the numbers small.
    constexpr float TURN = 2.0f * PI_F;
    if (fabsf(feedback) > 2.0f * TURN) {
        const float excess = copysignf(TURN, feedback);
        feedback -= excess;
        target_yaw_ -= excess;
        goal_yaw_ -= excess;
    }
    yaw_reference_ = feedback;
}

void Stabiliser::angle_loops(Yaw_Mode mode)
{
    angle_[PITCH].step(reachable(PITCH, target_pitch_, attitude_.pitch_rad), attitude_.pitch_rad);
    angle_[ROLL].step(reachable(ROLL, target_roll_, attitude_.roll_rad), attitude_.roll_rad);
    yaw_reference(mode, yaw_feedback_);
    angle_[YAW].step(reachable(YAW, target_yaw_, yaw_feedback_), yaw_feedback_);
}

void Stabiliser::level_loops(Yaw_Mode mode)
{
    angle_[PITCH].step(reachable(PITCH, target_pitch_, attitude_.pitch_rad), attitude_.pitch_rad);
    angle_[ROLL].step(reachable(ROLL, target_roll_, attitude_.roll_rad), attitude_.roll_rad);
    yaw_reference_ = 0.55f * yaw_reference_ + 0.45f * joint_counts_[YAW] * RAD_PER_COUNT;
    // Stock turns to the opposite direction here if a locked camera looks more than 90 degrees
    // to a side, so that one knock points it the wrong way.
    const float limit = config_.stock_heading ? YAW_MAX_RAD : lesser(YAW_MAX_RAD, lesser(-config_.joint_min_rad[YAW], config_.joint_max_rad[YAW]));
    angle_[YAW].step(clamp(target_yaw_, limit), yaw_reference_);
    turn_left_ = mode == Yaw_Mode::LOCK ? turn_left_ - yaw_turned_ : 0.0f;
    yaw_turned_ = 0.0f;
}

void Stabiliser::centre_loops()
{
    // Stock always aims at neutral, which throws a joint that starts or is released far away.
    // Here the aim stays within reach of the joint and moves no faster than the camera slews.
    constexpr float REACH_RAD = 0.08726646f;
    constexpr float ACCEL_RADSS = 2.6179939f;  // 150 deg/s^2, or the joint overshoots the speed
    const bool rest = holding_ && !guard_.gyro_lost();
    centre_rads_ = centre_start_ || rest ? 0.0f : lesser(centre_rads_ + ACCEL_RADSS * SHAPE_S, RATE_MAX_RADS);
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const float joint = joint_counts_[i] * RAD_PER_COUNT;
        if (centre_start_) {
            centre_aim_[i] = holding_ || fabsf(joint) > REACH_RAD ? joint : 0.0f;
            centre_lp_[i] = holding_ || fabsf(joint) > REACH_RAD ? joint : centre_lp_[i];
        }
        if (!rest) {
            centre_aim_[i] -= clamp(centre_aim_[i], lesser(centre_rads_, config_.rate_max_rads[i]) * SHAPE_S);
        }
        centre_aim_[i] = within(centre_aim_[i], joint - REACH_RAD, joint + REACH_RAD);
        centre_lp_[i] = gap_ ? joint : 0.85f * centre_lp_[i] + 0.15f * joint;
        float u = angle_[i].step(centre_aim_[i], centre_lp_[i], limit_v_[i]);
        // A vehicle that swings in step with this soft loop would build up speed.
        constexpr float FAST_RADS = 3.0f, BRAKE_V_PER_RADS = 2.0f;
        const float rads = i == ROLL ? -joint_rads_[i] : joint_rads_[i];
        if (!config_.stock_heading && fabsf(rads) > FAST_RADS) {
            u = clamp(u - BRAKE_V_PER_RADS * (rads - copysignf(FAST_RADS, rads)), limit_v_[i]);
        }
        q_v_[i] = -u;
    }
    centre_start_ = gap_ = false;
}

void Stabiliser::rate_loops(const Camera_Trig &trig, uint8_t held_axes)
{
    // Its encoder may have failed while something held it. The gyro can still stop it.
    const float yaw = guard_.yaw_adrift() ? 0.0f : angle_[YAW].output();
    const Vector3 wanted = camera_rates(trig, angle_[ROLL].output(), angle_[PITCH].output(), yaw);
    float setpoint[AXIS_COUNT], measured[AXIS_COUNT];
    joint_rates(trig_, wanted, setpoint);
    roll_guarded_ = !joint_rates(trig_, imu_.gyro_rads(), measured);
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const float excess = excess_rads_[i], slower = measured[i] - excess;
        // Blended in, since a step here would shake a joint that waits at its limit.
        const float needed = excess > 0.0f ? lesser(slower - setpoint[i], 0.0f) : greater(slower - setpoint[i], 0.0f);
        const float wanted_rads = setpoint[i] + lesser(2.0f * fabsf(excess), 1.0f) * needed;
        const float u = rate_[i].step(wanted_rads, measured[i], limit_v_[i]);
        // Nor does any loop drive a joint on that is already this fast.
        constexpr float FULL_RADS = 5.3f, NONE_RADS = 6.0f;
        const bool along = u * joint_rads_[i] > 0.0f && !config_.stock_heading;
        const float speed = fabsf(joint_rads_[i]);
        const float allowed = along && speed > FULL_RADS ? greater((NONE_RADS - speed) / (NONE_RADS - FULL_RADS), 0.0f) : 1.0f;
        q_v_[i] = allowed * (i == ROLL ? u : -u);
        if (held_axes & axis_bit(i)) {
            rate_[i].bound_integral(HELD_INTEGRAL_V);  // or the axis is thrown when it is let go
        }
    }
}

bool Stabiliser::overloaded()
{
    const float roll = fabsf(q_v_[ROLL]), pitch = fabsf(q_v_[PITCH]), yaw = fabsf(q_v_[YAW]);
    const bool high = roll > 4.5f || pitch > 4.5f || yaw > 4.5f || roll + pitch + yaw > 10.0f;
    if (overloaded_.check(high, tick_us_, 250000U)) {
        overload_ = true;
    }
    return overload_;
}

void Stabiliser::run_stabilise(const Stabiliser_Input &input)
{
    if (++angle_tick_ >= ticks_per_angle_) {
        angle_tick_ = 0;
        angle_loops(input.yaw_mode);
    }
    rate_loops(target_trig_, input.held_axes);

    const bool overload = overloaded();
    if (!estimator_.valid()) {
        lose_attitude();
    } else if (overload || fabsf(angle_[PITCH].error()) > 0.1308997f || fabsf(angle_[ROLL].error()) > 0.1308997f ||
               fabsf(angle_[YAW].error()) > 0.13962634f) {
        enter(Stabiliser_State::LEVEL);
        yaw_reference_ = joint_counts_[YAW] * RAD_PER_COUNT;
        if (input.yaw_mode == Yaw_Mode::LOCK) {
            turn_left_ = (returning_ ? goal_yaw_ : target_yaw_) - yaw_feedback_;
            target_yaw_ = yaw_reference_;
            returning_ = !config_.stock_heading;
        }
    }
}

void Stabiliser::run_level(const Stabiliser_Input &input)
{
    if (++angle_tick_ >= ticks_per_angle_) {
        angle_tick_ = 0;
        level_loops(input.yaw_mode);
    }
    rate_loops(camera_trig_, input.held_axes);

    if (state_ticks_ < ticks_from_ms(250)) {
        state_ticks_++;
    }
    const bool settled = fabsf(angle_[PITCH].error()) < 0.008726646f && fabsf(angle_[ROLL].error()) < 0.008726646f &&
                         fabsf(angle_[YAW].error()) < 0.02617994f && state_ticks_ >= ticks_from_ms(250);
    const bool waiting = limited_axes_ && !config_.stock_heading;  // for the vehicle to turn back
    stop_ticks_ = at_stop() && !waiting ? stop_ticks_ + 1U : 0U;
    stall_ticks_ = waiting ? 0U : stall_ticks_;
    if (!estimator_.valid()) {
        lose_attitude();
    } else if (settled) {
        enter(Stabiliser_State::STABILISE);
        yaw_reference_ = target_yaw_;
        yaw_feedback_ = target_yaw_;
        heading_offset_ = wrap_pi(heading_ - target_yaw_);
        returning_ = returning_ && input.yaw_mode == Yaw_Mode::LOCK;
        if (returning_) {
            goal_yaw_ = target_yaw_ + turn_left_;
        }
        returning_ = returning_ && !heading_goal_;  // which leads there, and further
        angle_active_ = angle_active_ || pointed_axes_;  // finish a move that was interrupted
    } else if (++stall_ticks_ > ticks_from_ms(60000) || stop_ticks_ >= ticks_from_ms(10000)) {
        enter(Stabiliser_State::CENTRE);
    }
}

void Stabiliser::run_centre(const Stabiliser_Input &)
{
    if (holding_ && estimator_.valid() && !detect_mount_ && !config_.stock_heading) {
        resume();
        return;
    }
    holding_ = holding_ && !estimator_.valid();
    if (++angle_tick_ >= ticks_per_angle_) {
        angle_tick_ = 0;
        centre_loops();
    }
    // While the vehicle rocks, the joints may never rest. Then near the centre is good enough.
    constexpr float NEAR_COUNTS = 50.0f, ROCKING_COUNTS = 170.0f;
    centre_ticks_ = centre_ticks_ < ticks_from_ms(3000) ? centre_ticks_ + 1U : centre_ticks_;
    const float near = !config_.stock_heading && centre_ticks_ >= ticks_from_ms(3000) ? ROCKING_COUNTS : NEAR_COUNTS;
    const bool centred = fabsf(joint_counts_[ROLL]) < near && fabsf(joint_counts_[PITCH]) < near &&
                         fabsf(joint_counts_[YAW]) < near;
    if (!centred) {
        state_ticks_ = 0;
        return;
    }
    if (state_ticks_ < ticks_from_ms(500)) {
        state_ticks_++;
    }
    if (state_ticks_ < ticks_from_ms(500) || !estimator_.valid()) {
        return;
    }
    if (detect_mount_) {
        const Mount found = detect_mount();
        if (found == Mount::UNKNOWN) {
            return;  // neither upright nor inverted: stay centred
        }
        mount_ = found;
        detect_mount_ = false;
    }
    enter(Stabiliser_State::LEVEL);
    estimator_.boost();
    vehicle_.resync();
    target_pitch_ = target_roll_ = 0.0f;
    target_trig_ = {0.0f, 1.0f, 0.0f, 1.0f};
    target_yaw_ = yaw_reference_ = joint_counts_[YAW] * RAD_PER_COUNT;
    returning_ = false;
}

// The attitude is back. Start from where the camera was held, then ease to the old target.
void Stabiliser::resume()
{
    holding_ = false;
    enter(Stabiliser_State::LEVEL);
    estimator_.boost();
    vehicle_.resync();
    target_roll_ = within(attitude_.roll_rad, config_.joint_min_rad[ROLL], config_.joint_max_rad[ROLL]);
    target_pitch_ = within(attitude_.pitch_rad, PITCH_MIN_RAD, PITCH_MAX_RAD);
    target_trig_ = {sinf(target_pitch_), cosf(target_pitch_), sinf(target_roll_), cosf(target_roll_)};
    target_yaw_ = yaw_reference_ = joint_counts_[YAW] * RAD_PER_COUNT;
    if (!pointed_axes_) {  // no new goal since, as the neutral pose for a hot motor
        goal_yaw_ = target_yaw_;
        pointed_axes_ = resume_ ? ALL_AXES : uint8_t{0};
    }
    angle_active_ = pointed_axes_ != 0;
}

Mount Stabiliser::detect_mount() const
{
    const Vector3 &a = level_accel_g_;
    const float length = norm(a);
    if (!(length > 0.5f)) {
        return Mount::UNKNOWN;
    }
    const float roll_deg = deg_from_radians(asinf(clamp(-a.x / length, 1.0f)));
    const float pitch_deg = deg_from_radians(atan2f(a.y, a.z));
    if (fabsf(roll_deg) >= 25.0f) {
        return Mount::UNKNOWN;
    }
    return fabsf(pitch_deg) < 30.0f ? Mount::UPRIGHT : (fabsf(pitch_deg) > 150.0f ? Mount::INVERTED : Mount::UNKNOWN);
}

bool Stabiliser::at_stop() const
{
    return fabsf(joint_counts_[ROLL]) >= 290.0f || joint_counts_[PITCH] >= 495.0f ||
           joint_counts_[PITCH] <= -1490.0f || fabsf(joint_counts_[YAW]) >= 1890.0f;
}

void Stabiliser::estimate(const Stabiliser_Input &input)
{
    const bool first = last_estimate_us_ == 0;
    const uint64_t elapsed_us = input.time_us - last_estimate_us_;
    float dt_s = first || elapsed_us > pause_max_us() ? 0.0f : static_cast<float>(elapsed_us) * 1.0e-6f;
    last_estimate_us_ = input.time_us;
    aided_ = mount_ != Mount::UNKNOWN && vehicle_.fresh(input.time_us);
    if (!aided_ && heading_goal_) {
        heading_goal_ = false;  // keep the present heading on the gyro
        goal_yaw_ = target_yaw_;
    }
    const bool current = config_.stock_heading || vehicle_.current(input.time_us);
    for (float left = dt_s; left > 0.01f; left -= 0.01f) {  // a pause in flight
        estimator_.update(imu_.accel_g(), imu_.gyro_rads(), 0.01f, nullptr);
        dt_s -= 0.01f;
    }
    estimator_.update(imu_.accel_g(), imu_.gyro_rads(), dt_s, aided_ && current ? &vehicle_.gravity() : nullptr);
    level_accel_g_ = imu_.accel_g();
    vehicle_.project(trig_, mount_ == Mount::INVERTED);
    vehicle_.update_yaw(aided_, current, estimator_.attitude().yaw_rad, dt_s);
    imu_.refresh_offset();
}

uint32_t Stabiliser::supervise(const Stabiliser_Input &input)
{
    Sensor_Guard::Motion motion{};
    motion.camera_rad[ROLL] = attitude_.roll_rad;
    motion.camera_rad[PITCH] = attitude_.pitch_rad;
    motion.camera_rad[YAW] = camera_yaw_;
    joint_rates(trig_, imu_.gyro_rads(), motion.joint_rads);
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        motion.q_v[i] = q_v_[i];
        motion.error_rad[i] = angle_[i].error();
        motion.count[i] = count_[i];
    }
    constexpr float NEAR = 20.0f;  // counts short of where stock assumes the stops
    if (fabsf(joint_counts_[ROLL]) >= 290.0f - NEAR) {
        motion.near_stop_axes |= axis_bit(ROLL);
    }
    if (joint_counts_[PITCH] >= 495.0f - NEAR || joint_counts_[PITCH] <= -1490.0f + NEAR) {
        motion.near_stop_axes |= axis_bit(PITCH);
    }
    if (fabsf(joint_counts_[YAW]) >= 1890.0f - NEAR) {
        motion.near_stop_axes |= axis_bit(YAW);
    }
    if (config_.timing == Timing_Rule::FLIGHT) {
        // A joint that waits at its limit turns the whole target with the vehicle. The others may then
        // rest as the camera turns, unless they are being sent somewhere.
        constexpr float SENT_RADS = 0.0523599f;
        const float speed[AXIS_COUNT] = {greater(fabsf(slew_roll_), fabsf(roll_rads_)),
                                         greater(fabsf(slew_pitch_), fabsf(stick_pitch_) * (RATE_MAX_RADS / STICK_FULL)),
                                         greater(fabsf(slew_yaw_), fabsf(stick_yaw_) * (RATE_MAX_RADS / STICK_FULL))};
        for (uint8_t i = 0; i < AXIS_COUNT; i++) {
            if (limited_axes_ && ((limited_axes_ & axis_bit(i)) || speed[i] < SENT_RADS)) {
                motion.near_stop_axes |= axis_bit(i);
            }
        }
    }
    motion.stabilising = state_ == Stabiliser_State::STABILISE || state_ == Stabiliser_State::LEVEL;
    motion.centring = state_ == Stabiliser_State::CENTRE;
    motion.held_axes = input.held_axes;
    motion.yaw_held = state_ == Stabiliser_State::LEVEL;
    motion.following = input.yaw_mode == Yaw_Mode::FOLLOW;
    motion.yaw_target_rad = target_yaw_;
    motion.roll_guarded = roll_guarded_;
    motion.aided = aided_;
    motion.aid_gravity = vehicle_.gravity();
    motion.mean_accel_g = estimator_.mean_accel_g();
    motion.reference_g = estimator_.reference_g();
    return guard_.check_motion(motion);
}

}  // namespace Gimbal
