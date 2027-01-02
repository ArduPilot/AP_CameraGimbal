// Whether this image is in flash as it was built. The loader compares only a sum of bytes, so two that
// changed places pass it. The installer compares the CRC-32 that is calculated here with its package.
#include "image_check.h"

#include "board.h"
#include "registers.h"

extern "C" const uint8_t _image_end[];

namespace Siyi_A8 {

namespace {

// tools/a8_package.py fills in both numbers after the link. The CRC leaves out its own four bytes.
struct Stamp {
    char magic[8];
    uint32_t size, crc;
};
extern const Stamp image_stamp;
__attribute__((section(".imgcrc"), used)) const Stamp image_stamp = {{'A', '8', 'G', 'M', 'F', 'C', 'R', 'C'}, 0, 0};

constexpr uint32_t IMAGE_START = 0x08003800, SAVED_START = 0x0807D800, SAVED_SIZE = 0x800;

Image_Check check;

uint32_t crc32(uint32_t crc, uint32_t from, uint32_t to)
{
    static constexpr uint32_t TABLE[16] = {0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4,
                                           0x4DB26158, 0x5005713C, 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C,
                                           0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C};
    for (; from != to; from++) {
        crc ^= *reinterpret_cast<const volatile uint8_t *>(from);
        crc = (crc >> 4) ^ TABLE[crc & 15];
        crc = (crc >> 4) ^ TABLE[crc & 15];
    }
    return crc;
}

}  // namespace

void image_check_init(const Calibration &calibration)
{
    // Read through registers, or the compiler would use the zeros above.
    const uint32_t stamp = reinterpret_cast<uint32_t>(&image_stamp);
    const uint32_t end = reinterpret_cast<uint32_t>(_image_end);
    check.size = end - IMAGE_START;
    check.crc = ~crc32(crc32(0xFFFFFFFF, IMAGE_START, stamp + 12), stamp + 16, end);
    check.good = reg32(stamp + 8) == check.size && reg32(stamp + 12) == check.crc;

    uint32_t bits = 0;
    for (uint32_t i = 0; i < 4; i++) {
        check.saved_crc[i] = ~crc32(0xFFFFFFFF, SAVED_START + i * SAVED_SIZE, SAVED_START + (i + 1) * SAVED_SIZE);
        bits |= (record_version_ok(static_cast<Record>(i)) ? 1U : 0U) << i;
    }
    for (uint32_t i = 0; i < ENCODER_COUNT; i++) {
        bits |= (calibration.joint[i].valid ? 1U : 0U) << (4 + i);
    }
    bits |= (calibration.imu.valid ? 1U : 0U) << 7;
    check.calibration = static_cast<uint16_t>(bits);
}

const Image_Check &image_check()
{
    return check;
}

}  // namespace Siyi_A8
