// For how long a condition has held without a break. Every protection that waits before it acts uses this.
//
// Evidence starts again when the condition ends, and when control paused: nobody saw what happened then.
// Where evidence must decay instead, the code there says why.
#pragma once

#include "profile.h"

namespace Gimbal {

class Lasting {
public:
    // Call at every check, also while the condition is false. elapsed_us: since the check before.
    bool check(bool holds, uint64_t elapsed_us, uint32_t needed_us)
    {
        if (!holds) {
            us_ = 0;
        } else if (elapsed_us > FLIGHT_LATE_MAX_US) {
            us_ = 1;
        } else if (us_ < needed_us) {
            us_ += static_cast<uint32_t>(elapsed_us);
        }
        return holds && reached(needed_us);
    }
    bool reached(uint32_t needed_us) const { return us_ >= needed_us; }
    bool begun() const { return us_ != 0; }

private:
    uint32_t us_{};
};

}  // namespace Gimbal
