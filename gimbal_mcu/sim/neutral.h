#pragma once

#include <cstdio>
#include <cstdlib>

namespace Sim {

// Encoder counts at the neutral of roll, pitch and yaw in every simulation. They are made up.
// The counts of a real unit belong in that unit's calibration, never in this repository.
constexpr int NEUTRAL[3] = {700, 2900, 3500};

// GIMBAL_NEUTRAL=roll,pitch,yaw runs a test with other counts. No result may depend on them.
inline int neutral_count(int axis)
{
    static const struct Counts {
        int value[3] = {NEUTRAL[0], NEUTRAL[1], NEUTRAL[2]};
        Counts()
        {
            const char *text = std::getenv("GIMBAL_NEUTRAL");
            if (text && std::sscanf(text, "%d,%d,%d", &value[0], &value[1], &value[2]) != 3) {
                std::fprintf(stderr, "GIMBAL_NEUTRAL needs three counts\n");
                std::exit(2);
            }
        }
    } counts;
    return counts.value[axis];
}

}  // namespace Sim
