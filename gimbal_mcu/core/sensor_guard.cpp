#include "sensor_guard.h"

#include <math.h>

namespace Gimbal {

namespace {

// Not Lasting: on a bad line a good reading comes now and then, and must not clear the others. So good
// readings take away only what bad ones added.
bool mostly(uint16_t &counter, bool evidence, uint16_t limit)
{
    if (!evidence) {
        counter = counter ? static_cast<uint16_t>(counter - 1U) : uint16_t{0};
        return false;
    }
    if (counter < limit) {
        counter++;
    }
    return counter >= limit;
}

bool saturated(int16_t word)
{
    return word >= 32700 || word <= -32700;
}

}  // namespace

void Sensor_Guard::configure(uint32_t tick_hz, bool flight)
{
    *this = Sensor_Guard{};
    flight_ = flight;
    ticks_per_ms_ = static_cast<uint16_t>(tick_hz / 1000U);
}

void Sensor_Guard::reset()
{
    configure(ticks_per_ms_ * 1000U, flight_);
}

uint32_t Sensor_Guard::check_raw(bool imu_valid, const Imu_Raw &imu, const Encoder_Raw &encoder,
                                 uint16_t count[AXIS_COUNT], uint32_t elapsed_us)
{
    uint32_t faults = 0;
    // Evidence is counted in samples, so that one sample after a late tick is not worth more.
    const uint32_t sample_us = elapsed_us > FLIGHT_LATE_MAX_US ? elapsed_us : 1000U / ticks_per_ms_;
    paused_ = paused_ || elapsed_us > FLIGHT_LATE_MAX_US;
    const int16_t word[6] = {imu.accel[0], imu.accel[1], imu.accel[2], imu.gyro[0], imu.gyro[1], imu.gyro[2]};

    bool same = true, frozen = has_imu_, one_stuck = false;
    for (uint8_t i = 0; i < 6; i++) {
        same = same && word[i] == word[0];
        const bool unchanged = has_imu_ && word[i] == last_word_[i];
        frozen = frozen && unchanged;
        one_stuck = word_frozen_[i].check(unchanged, sample_us, WORD_FROZEN_MS * 1000U) || one_stuck;
        last_word_[i] = word[i];
    }
    has_imu_ = true;
    const bool dead = !imu_valid || (same && (word[0] == 0 || word[0] == -1));
    if (mostly(dead_ticks_, dead, ticks_from_ms(READ_MS))) {
        faults |= sensor_fault_bit(Sensor_Fault::IMU_READ);
    }
    if (all_frozen_.check(frozen, sample_us, IMU_FROZEN_MS * 1000U) || one_stuck) {
        faults |= sensor_fault_bit(Sensor_Fault::IMU_STUCK);
    }
    const bool gyro_rail = saturated(word[3]) || saturated(word[4]) || saturated(word[5]);
    const bool accel_rail = saturated(word[0]) || saturated(word[1]) || saturated(word[2]);
    const bool gyro_lasted = gyro_saturated_.check(gyro_rail, sample_us, GYRO_SATURATED_MS * 1000U);
    const bool accel_lasted = accel_saturated_.check(accel_rail, sample_us, ACCEL_SATURATED_MS * 1000U);
    if (gyro_lasted || accel_lasted) {
        faults |= sensor_fault_bit(Sensor_Fault::IMU_SATURATED);
    }

    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const uint16_t raw = encoder.count[i];
        const bool bad = !(encoder.valid_axes & axis_bit(i)) || raw >= ENCODER_COUNTS;
        alive_[i] = alive_[i] || (!bad && raw != 0 && raw != ENCODER_COUNTS - 1U);
        bool jump = false;
        if (!bad && has_count_[i] && !(flight_ && elapsed_us > GAP_US)) {
            const int32_t moved = static_cast<int32_t>((raw - last_count_[i] + 6144U) % ENCODER_COUNTS) - 2048;
            jump = moved >= JUMP_COUNTS || moved <= -JUMP_COUNTS;
        }
        // Counts readings of no use for any reason. A good one now and then does not clear a line on
        // which most are wrong.
        if (mostly(encoder_bad_[i], bad || jump, ticks_from_ms(READ_MS))) {
            faults |= sensor_fault_bit(Sensor_Fault::ENCODER_READ);
        }
        // Keeps counting while the reading stays away from the last good one.
        if (mostly(encoder_jump_[i], jump, ticks_from_ms(JUMP_MS))) {
            faults |= sensor_fault_bit(Sensor_Fault::ENCODER_JUMP);
        }
        if (!bad && !jump) {
            last_count_[i] = raw;
            has_count_[i] = true;
        }
        count[i] = last_count_[i];
    }
    return shut_off(faults);
}

// In flight only a dead or frozen sensor switches the motors off. Anything else makes the horizon
// doubtful, and is over when the evidence is.
uint32_t Sensor_Guard::shut_off(uint32_t faults)
{
    constexpr uint32_t DEAD = sensor_fault_bit(Sensor_Fault::IMU_READ) | sensor_fault_bit(Sensor_Fault::IMU_STUCK) |
                              sensor_fault_bit(Sensor_Fault::ENCODER_READ) | sensor_fault_bit(Sensor_Fault::ENCODER_JUMP) |
                              sensor_fault_bit(Sensor_Fault::ENCODER_STUCK);
    if (!flight_) {
        return faults;
    }
    if (faults & ~DEAD) {
        doubt_ms_ = DOUBT_MS;
        doubts_ |= faults & ~DEAD;
    }
    return faults & DEAD;
}

uint32_t Sensor_Guard::check_motion(const Motion &m)
{
    uint32_t faults = 0;
    const bool paused = paused_;
    const uint32_t sample_us = paused ? FLIGHT_LATE_MAX_US + 1U : 1000U;
    paused_ = false;
    doubt_ms_ = doubt_ms_ ? static_cast<uint16_t>(doubt_ms_ - 1U) : uint16_t{0};
    doubts_ = doubt_ms_ ? doubts_ : 0U;
    const float gravity = norm(m.mean_accel_g);
    if (settle_ms_ < 200) {
        settle_ms_++;  // the accelerometer average is still filling
    } else if (no_gravity_.check(gravity < 0.3f, sample_us, NO_GRAVITY_MS * 1000U)) {
        faults |= sensor_fault_bit(Sensor_Fault::IMU_IMPLAUSIBLE);
    }
    if (roll_range_.check(m.stabilising && m.roll_guarded, sample_us, ROLL_RANGE_MS * 1000U)) {
        faults |= sensor_fault_bit(Sensor_Fault::ENCODER_RANGE);
    }

    if (m.yaw_held && (m.held_axes & axis_bit(YAW)) && m.count[YAW] == drift_count_) {
        drift_rad_ += m.joint_rads[YAW] * 0.001f;
    } else {
        drift_rad_ = 0.0f;
        drift_count_ = m.count[YAW];
    }

    bool mismatch = false;
    const float along = m.mean_accel_g.x * m.aid_gravity.x + m.mean_accel_g.y * m.aid_gravity.y + m.mean_accel_g.z * m.aid_gravity.z;
    // Two signs: another direction, and less than 1 g along the vehicle's down. In a turn the
    // force also leans away, but the part along down stays 1 g.
    if (m.aided && fabsf(gravity - m.reference_g) < 0.05f && along < 0.96f * m.reference_g) {
        const float scale = 1.0f / gravity;
        const Vector3 error = {m.mean_accel_g.x * scale - m.aid_gravity.x,
                               m.mean_accel_g.y * scale - m.aid_gravity.y,
                               m.mean_accel_g.z * scale - m.aid_gravity.z};
        mismatch = norm(error) > 0.35f;  // 20 degrees
    }
    if (mismatch_.check(mismatch, sample_us, MISMATCH_MS * 1000U)) {
        faults |= sensor_fault_bit(Sensor_Fault::GRAVITY_MISMATCH);
    }

    constexpr float TURNED_RAD = 0.1745329f;  // 10 degrees
    constexpr float FOLLOWED_RAD = 0.2617994f;
    constexpr float DRIVEN_RAD = 0.0523599f;
    // Positive voltage lowers every count. The roll joint angle is minus its count.
    constexpr float JOINT_PER_VOLT[AXIS_COUNT] = {1.0f, -1.0f, -1.0f};
    const bool resumed = m.stabilising && !stabilising_;  // what the vehicle turned while the joints were held is no evidence
    stabilising_ = m.stabilising;
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        Frozen &f = frozen_[i];
        // Centring drives away from a stop, so a joint at one must move too.
        const bool watched = (m.centring || (m.stabilising && !(m.near_stop_axes & axis_bit(i)))) &&
                             !(i == YAW && m.yaw_held);
        // A newly detected mounting changes the attitude without any movement.
        const bool renumbered = fabsf(m.camera_rad[i] - f.last_camera_rad) > 0.1f;
        if (renumbered && m.centring) {
            f.camera_rad = m.camera_rad[i];  // what the encoder loop drove so far still counts
        }
        if (!watched || (renumbered && !m.centring) || m.count[i] != f.count || ((resumed || paused) && flight_)) {
            f = {m.count[i], 0, 0, 0, m.camera_rad[i], m.camera_rad[i], 0.0f, m.yaw_target_rad};
            continue;
        }
        f.last_camera_rad = m.camera_rad[i];
        if (f.still_ms < UINT16_MAX) {
            f.still_ms++;
        }
        bool stuck = false;
        if (m.stabilising) {
            // A fixed joint means that the vehicle turned exactly with the camera. That is
            // normal in follow mode, so yaw then needs much longer evidence.
            const float turned = fabsf(m.camera_rad[i] - f.camera_rad);
            // In follow the demand turns the camera with the vehicle while the joint rests. Not if
            // its target has moved since the count last did.
            const bool follows = i == YAW && m.following && fabsf(m.yaw_target_rad - f.yaw_target_rad) < 0.1f;
            // In flight a commanded turn can match the vehicle's for a moment.
            const bool chance = flight_ && i == YAW;
            stuck = follows ? turned > FOLLOWED_RAD && f.still_ms >= FOLLOW_STUCK_MS
                            : turned > (chance ? 1.4f : 1.0f) * TURNED_RAD && f.still_ms >= (chance ? 560U : STABILISE_STUCK_MS);
            // A joint that something holds looks the same. Judge it once the controller sees it at
            // its target again: then it was the count that stood still.
            if (m.held_axes & axis_bit(i)) {
                stuck = false;
            }
            if (follows && flight_ && stuck) {
                f.probe_ms++;
                stuck = f.probe_ms >= PROBE_MS;
            }
        } else {
            const float direction = m.q_v[i] * JOINT_PER_VOLT[i];
            const bool astray = fabsf(m.error_rad[i]) > 0.003f;  // two counts
            if (fabsf(direction) >= 1.0f) {
                f.driven_ms = f.driven_ms < UINT16_MAX ? static_cast<uint16_t>(f.driven_ms + 1U) : f.driven_ms;
                // A dead encoder lets the joint run away, which takes the gyro to its rail. So a railed rate
                // counts, except for a joint that rests at its aim.
                if (astray || !gyro_railed()) {
                    f.driven_rad += copysignf(m.joint_rads[i], m.joint_rads[i] * direction) * 0.001f;
                }
            } else {
                f.driven_ms = 0;
                f.driven_rad = 0.0f;
            }
            // Without a gyro nothing tells a dead encoder from a joint that something holds. Then it is off,
            // since a dead one would leave the joint pressed on its stop.
            stuck = f.driven_ms >= CENTRE_STUCK_MS && (f.driven_rad > DRIVEN_RAD || (gyro_lost() && astray));
        }
        if (stuck) {
            faults |= sensor_fault_bit(Sensor_Fault::ENCODER_STUCK);
        }
    }
    return shut_off(faults);
}

}  // namespace Gimbal
