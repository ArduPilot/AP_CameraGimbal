// Judges each count of a joint encoder before it turns a motor's field. A wrong count turns the torque
// round, so a step that no joint can make is never used.
#pragma once

#include <stdint.h>

namespace Gimbal {

// Call check() for every sample, also while the motor is off.
class Encoder_Guard {
public:
    // Per sample of 250 us. A joint at 45 rad/s, the highest rate that stock asks for, moves 7.4 counts.
    // 20 counts turn the field by 7 degrees, which costs 1 % of the torque.
    static constexpr int32_t STEP_MAX = 20;
    // An impossible step costs COST and every good sample gives 1 back. So four in a row are bridged, and
    // more than one in 17 stop the motor in the end, however many good ones come in between.
    static constexpr uint16_t COST = 16, LIMIT = 80;
    static constexpr uint16_t SETTLED = 100;  // samples that agree with each other are believed again

    // elapsed: samples since the last call, 1 if none was lost. Returns the count to use.
    uint16_t check(uint16_t raw, uint32_t elapsed)
    {
        elapsed = elapsed == 0 ? 1 : elapsed > 8 ? 8 : elapsed;
        const int32_t around = difference(raw, raw_);
        raw_ = raw;
        agreeing_ = around > STEP_MAX || around < -STEP_MAX ? 0 : agreeing_ < SETTLED ? agreeing_ + 1 : SETTLED;
        if (!started_ || (errors_ >= LIMIT && agreeing_ >= SETTLED)) {
            started_ = true;
            errors_ = 0;
            speed_ = 0;
            position_ = raw * ONE;
            return raw;
        }
        const int32_t steps = static_cast<int32_t>(elapsed);
        const int32_t expected = (position_ + speed_ * steps) & (TURN * ONE - 1);
        const int32_t off = difference(raw, static_cast<uint16_t>(expected / ONE));
        if (off > STEP_MAX * steps || off < -STEP_MAX * steps) {
            errors_ = errors_ + COST > LIMIT ? LIMIT : errors_ + COST;
            total_++;
            position_ = expected;
            return static_cast<uint16_t>(expected / ONE);
        }
        errors_ = errors_ == 0 ? 0 : errors_ - 1;
        speed_ += off * ONE / (16 * steps);  // smooth, as one count is the resolution
        speed_ = speed_ > STEP_MAX * ONE ? STEP_MAX * ONE : speed_ < -STEP_MAX * ONE ? -STEP_MAX * ONE : speed_;
        position_ = raw * ONE;
        return raw;
    }
    bool good() const { return errors_ < LIMIT; }
    uint32_t total() const { return total_; }  // impossible steps since power-up

private:
    static constexpr int32_t TURN = 4096, ONE = 256;  // counts, and parts of one
    static int32_t difference(uint16_t to, uint16_t from)
    {
        return ((to - from + TURN + TURN / 2) & (TURN - 1)) - TURN / 2;
    }

    int32_t position_{}, speed_{};
    uint32_t total_{};
    uint16_t raw_{}, errors_{}, agreeing_{};
    bool started_{};
};

}  // namespace Gimbal
