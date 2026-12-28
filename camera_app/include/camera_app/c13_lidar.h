#ifndef CAMERA_APP_C13_LIDAR_H
#define CAMERA_APP_C13_LIDAR_H

#include <stdbool.h>
#include <stdint.h>

/* The C13 laser rangefinder, on its own UART (115200 8N1). Both directions use
 * 8-byte frames: 55 AA, command, four data bytes and a checksum, which in a
 * request is the sum of bytes 2-6. */
#define CA_C13_LIDAR_FRAME 8U
#define CA_C13_LIDAR_MEASURE 0x88U
#define CA_C13_LIDAR_MAX_DM 10000U /* the laser reaches 1000 m; more is a damaged reply */

static inline void ca_c13_lidar_request(uint8_t frame[CA_C13_LIDAR_FRAME])
{
    const uint8_t bytes[CA_C13_LIDAR_FRAME] = {0x55, 0xAA, CA_C13_LIDAR_MEASURE, 0xFF, 0xFF, 0xFF, 0xFF,
                                               (uint8_t)(CA_C13_LIDAR_MEASURE + 4U * 0xFFU)};
    for (unsigned i = 0; i < CA_C13_LIDAR_FRAME; i++) frame[i] = bytes[i];
}

struct ca_c13_lidar_parser {
    uint8_t frame[CA_C13_LIDAR_FRAME];
    unsigned used;
};

/* Feed one received byte. Returns true when it completes a measure reply and
 * sets *range_m, which is 0 when the laser reports no return or a range beyond
 * 1000 m. The reply's checksum is not the plain sum the request uses, so it is
 * not checked. */
static inline bool ca_c13_lidar_feed(struct ca_c13_lidar_parser *parser, uint8_t byte, float *range_m)
{
    static const uint8_t header[3] = {0x55, 0xAA, CA_C13_LIDAR_MEASURE};
    if (parser->used < 3U && byte != header[parser->used]) {
        parser->used = byte == header[0] ? 1U : 0U;
        return false;
    }
    parser->frame[parser->used++] = byte;
    if (parser->used < CA_C13_LIDAR_FRAME) return false;
    parser->used = 0U;
    // byte 3 is 1 for a valid reading; bytes 5-6 are big-endian decimetres
    const unsigned decimetres = ((unsigned)parser->frame[5] << 8U) | parser->frame[6];
    const bool valid = parser->frame[3] == 1U && decimetres <= CA_C13_LIDAR_MAX_DM;
    *range_m = valid ? (float)decimetres / 10.0f : 0.0f;
    return true;
}

#endif /* CAMERA_APP_C13_LIDAR_H */
