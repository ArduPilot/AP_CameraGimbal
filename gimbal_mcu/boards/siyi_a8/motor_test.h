// The first motor test: one motor, weak and brief, started over USB. Only in the image that is built
// with SIYI_A8_MOTOR_TEST=1. See docs/first-motor-test.md.
//
// This file decides when to stop and where the field points. It writes no timer and no pin: motor.cpp asks
// it before every update, keeps all its own trips, and remains the only writer of the motor outputs.
#pragma once

#include <stdint.h>

#include "board.h"

namespace Siyi_A8 {
namespace Motor_Test {

constexpr uint32_t CEILING_MV = 4000;        // amplitude of one phase against the star point
constexpr uint32_t RAMP_MV_MS = 5;           // jog: how fast the voltage may change
constexpr float RATE_MAX = 120.0f, RATE_CHANGE = 200.0f;  // jog: degrees per second, and per second squared
constexpr int32_t LEAD_MAX = 170;            // jog: counts, 15 degrees. The field waits for a joint that is held
constexpr uint32_t MEASURE_MS = 300;         // everything off: what the readings are at rest
constexpr uint32_t EQUAL_MS = 50;            // nine equal phases, PA9 still low
constexpr uint32_t WAKE_MS = 1500;           // PA9 high, nine equal phases
constexpr uint32_t SETTLE_MS = 100, RAMP_MS = 200, TURN_MS = 600, HOLD_MS = 100;  // nudge, 1.8 s in all
constexpr uint32_t AWAKE_MAX_MS = 1950;
constexpr uint32_t KEEP_ALIVE_MS = 300;
constexpr uint16_t SWEEP_MAX = 128;          // encoder counts: 1/8 electrical turn is 11.25 degrees

// The limits on movement, supply and current are left out of this first test on purpose: the bench supply limits
// the current, and the field only swings through a small fixed angle.

enum class Stage : uint8_t { IDLE, MEASURE, EQUAL, AWAKE, ENDED };
enum Operation : uint8_t { STOP = 0, WAKE = 1, NUDGE = 2, KEEP_ALIVE = 3, JOG = 4 };
enum Answer : uint8_t { DONE, BUSY, BAD_REQUEST, TOO_MUCH_VOLTAGE, NOT_READY };
// Why a test ended
constexpr uint32_t COMPLETE = 1;
constexpr uint32_t USB_STOP = 2;
constexpr uint32_t LOST_HOST = 4;
constexpr uint32_t TIME_LIMIT = 8;
constexpr uint32_t WRONG_AXIS = 16;
constexpr uint32_t MOVED_TOO_FAR = 32;
constexpr uint32_t TRAVEL_LIMIT = 64;
// 128 was a limit on the motor currents. The owner chose the current limit of the bench supply instead.
constexpr uint32_t SUPPLY = 256;
constexpr uint32_t SENSOR = 512;
constexpr uint32_t DRIVE = 1024;  // a trip of motor.cpp, in drive_trips
constexpr uint32_t REST_CURRENT = 2048;  // an input was not near 1.65 V before the start
constexpr uint32_t NOT_CALIBRATED = 4096;

struct Drive {  // what motor.cpp may do in this update
    bool on, awake, lasting;  // lasting: a jog, which ends when the computer stops asking
    uint16_t field[ENCODER_COUNT];  // takes the place of the encoder count where there is a demand
    float demand_v[ENCODER_COUNT];  // on the 9 V scale of commutate()
};

void init(const Calibration &calibration);
// Sensor interrupt, before each update. count: the judged encoders. tripped: trips of the drive, or 0
Drive step(const Sensor_Frame &frame, const uint16_t (&count)[ENCODER_COUNT], uint32_t tripped, bool active);
// USB interrupt. Returns the length of the report.
uint8_t request(const uint8_t *payload, uint8_t length, uint8_t (&report)[100]);

}  // namespace Motor_Test
}  // namespace Siyi_A8
