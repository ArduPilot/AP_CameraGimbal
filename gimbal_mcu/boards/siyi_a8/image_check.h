// CRC-32 of this image and of the four stock calibration pages, calculated once at the start.
#pragma once

#include <stdint.h>

namespace Siyi_A8 {

struct Calibration;

struct Image_Check {
    bool good;              // the image matches the number that the build stored in it
    uint16_t calibration;   // one bit per part that can be used. Names in tools/a8_update.py
    uint32_t size, crc;
    uint32_t saved_crc[4];  // 0x0807D800 and the three pages after it
};

void image_check_init(const Calibration &calibration);
const Image_Check &image_check();

}  // namespace Siyi_A8
