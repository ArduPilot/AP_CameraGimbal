#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

// SkyDroid's stock C13 firmware crops the 2880 x 1620 capture in 68 steps (0-67) before the
// live encoder. Step 67 is 468 x 280, about 6.15x across.
struct C13Zoom {
    static constexpr uint32_t max_step = 67;
    static constexpr uint32_t full_width = 2880, full_height = 1620;
    uint32_t step;
    static C13Zoom from_ratio(float ratio)
    {
        const long step = std::lround((1.0f - 1.0f / ratio) * 80);
        return {static_cast<uint32_t>(std::min<long>(std::max<long>(step, 0), max_step))};
    }
    uint32_t x() const { return 18 * step; }
    uint32_t y() const { return 10 * step; }
    uint32_t width() const { return full_width - 36 * step; }
    uint32_t height() const { return full_height - 20 * step; }
    float ratio() const { return float(full_width) / width(); }
};
