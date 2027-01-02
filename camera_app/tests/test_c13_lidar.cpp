#include "camera_app/c13_lidar.h"
#include <assert.h>
#include <string.h>

static unsigned feed_all(ca_c13_lidar_parser *parser, const uint8_t *bytes, unsigned count, float *range)
{
    unsigned replies = 0;
    for (unsigned i = 0; i < count; i++) replies += ca_c13_lidar_feed(parser, bytes[i], range);
    return replies;
}

int main()
{
    uint8_t request[CA_C13_LIDAR_FRAME];
    ca_c13_lidar_request(request);
    const uint8_t expected[] = {0x55, 0xAA, 0x88, 0xFF, 0xFF, 0xFF, 0xFF, 0x84};
    assert(!memcmp(request, expected, sizeof(expected)));

    // a reply read from the camera: 5.2 m
    const uint8_t reply[] = {0x55, 0xAA, 0x88, 0x01, 0xFF, 0x00, 0x34, 0xBB};
    ca_c13_lidar_parser parser{};
    float range = -1.0f;
    assert(feed_all(&parser, reply, sizeof(reply), &range) == 1);
    assert(range > 5.19f && range < 5.21f);

    // line noise and a partial frame before the reply do not matter
    parser = {};
    const uint8_t noisy[] = {0x00, 0x55, 0x55, 0xAA, 0x12, 0x55, 0xAA, 0x88, 0x01, 0xFF, 0x03, 0xE8, 0x00};
    range = -1.0f;
    assert(feed_all(&parser, noisy, sizeof(noisy), &range) == 1);
    assert(range == 100.0f);

    // two replies back to back
    parser = {};
    uint8_t twice[2 * sizeof(reply)];
    memcpy(twice, reply, sizeof(reply));
    memcpy(twice + sizeof(reply), reply, sizeof(reply));
    assert(feed_all(&parser, twice, sizeof(twice), &range) == 2);

    // a status other than 1 is no return, whatever the distance field holds
    parser = {};
    const uint8_t none[] = {0x55, 0xAA, 0x88, 0x00, 0xFF, 0x00, 0x34, 0x00};
    range = -1.0f;
    assert(feed_all(&parser, none, sizeof(none), &range) == 1);
    assert(range == 0.0f);

    // a range beyond the laser's 1000 m is a damaged reply, not a reading
    parser = {};
    const uint8_t far_away[] = {0x55, 0xAA, 0x88, 0x01, 0xFF, 0x2B, 0x00, 0x00};
    range = -1.0f;
    assert(feed_all(&parser, far_away, sizeof(far_away), &range) == 1);
    assert(range == 0.0f);
    const uint8_t limit[] = {0x55, 0xAA, 0x88, 0x01, 0xFF, 0x27, 0x10, 0x00};
    assert(feed_all(&parser, limit, sizeof(limit), &range) == 1);
    assert(range == 1000.0f);

    // other commands are not measure replies
    parser = {};
    const uint8_t other[] = {0x55, 0xAA, 0x89, 0x01, 0xFF, 0x00, 0x34, 0xBB};
    assert(feed_all(&parser, other, sizeof(other), &range) == 0);
    return 0;
}
