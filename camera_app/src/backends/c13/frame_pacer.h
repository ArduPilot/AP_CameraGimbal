#pragma once
#include <cstdint>

/* Chooses which frames to keep when a source runs faster than the rate wanted.
 * Frames are chosen by their timestamps, so the result is an even cadence at the
 * wanted rate whatever the source rate. The due time advances by exactly one
 * period, so the average rate does not drift. A frame may come a little early,
 * by 1/8 of a period; without that, a frame stamped slightly early would wait for
 * the next source frame and the gap between kept frames would jump by a whole
 * source period. After a stall, or if the clock steps, it resynchronises on the
 * next frame instead of sending a burst. */
class FramePacer {
public:
    explicit FramePacer(unsigned fps = 30, unsigned source_fps = 30) { set_rate(fps, source_fps); }

    void set_rate(unsigned fps, unsigned source_fps = 30)
    {
        passthrough_ = fps == 0 || fps >= source_fps;
        period_us_ = 1000000ULL / (fps ? fps : 1);
        due_us_ = 0;
    }

    // True when the frame stamped pts_us (microseconds) should be kept.
    bool take(uint64_t pts_us)
    {
        if (passthrough_) return true;
        if (due_us_ && pts_us + 4 * period_us_ < due_us_) due_us_ = 0; // the clock went back
        if (pts_us + period_us_ / 8 < due_us_) return false;
        due_us_ = (due_us_ && pts_us < due_us_ + 4 * period_us_) ? due_us_ + period_us_ : pts_us + period_us_;
        return true;
    }

    uint64_t period_us() const { return period_us_; }

private:
    bool passthrough_{true};
    uint64_t period_us_{33333}, due_us_{};
};
