// Gimbal Protocol v2 device messages. Encoding only: no state, queues or addressing.
#pragma once

#include "frames.h"
#include "mavlink_fields.h"
#include "types.h"

namespace Gimbal {
namespace Protocol {

namespace Mavlink_Id {
constexpr uint32_t HEARTBEAT = Mavlink_Field::Heartbeat::ID;
constexpr uint32_t ATTITUDE = Mavlink_Field::Attitude::ID;
constexpr uint32_t COMMAND_INT = Mavlink_Field::Command_Int::ID;
constexpr uint32_t COMMAND_LONG = Mavlink_Field::Command_Long::ID;
constexpr uint32_t COMMAND_ACK = Mavlink_Field::Command_Ack::ID;
constexpr uint32_t GIMBAL_DEVICE_INFORMATION = Mavlink_Field::Gimbal_Device_Information::ID;
constexpr uint32_t GIMBAL_DEVICE_SET_ATTITUDE = Mavlink_Field::Gimbal_Device_Set_Attitude::ID;
constexpr uint32_t GIMBAL_DEVICE_ATTITUDE_STATUS = Mavlink_Field::Gimbal_Device_Attitude_Status::ID;
constexpr uint32_t AUTOPILOT_STATE_FOR_GIMBAL_DEVICE = Mavlink_Field::Autopilot_State_For_Gimbal_Device::ID;
}  // namespace Mavlink_Id

// MAV_RESULT values.
enum class Mav_Result : uint8_t {
    ACCEPTED = 0,
    TEMPORARILY_REJECTED = 1,
    DENIED = 2,
    UNSUPPORTED = 3,
    COMMAND_LONG_ONLY = 7,
};

// Copies a payload, restoring zeros that MAVLink 2 dropped. A short MAVLink 1 payload
// is malformed.
bool expand_payload(const Mavlink_View &view, uint8_t *out, size_t size);

// Capabilities of a stabilised gimbal: horizon roll and pitch, yaw that follows or locks.
constexpr uint16_t STABILISED_CAPABILITIES = 0x17B6;

// From roll, pitch and yaw in radians at payload + 4, as in ATTITUDE and SIYI 22.
bool attitude_from_euler(const uint8_t *payload, float q[4]);
constexpr size_t EULER_ATTITUDE_SIZE = Mavlink_Field::Attitude::SIZE;
constexpr size_t AUTOPILOT_STATE_SIZE = Mavlink_Field::Autopilot_State_For_Gimbal_Device::SIZE;

constexpr size_t SET_ATTITUDE_SIZE = Mavlink_Field::Gimbal_Device_Set_Attitude::SIZE;

// Fills motion, axes, earth_axes and targets. False for contents that are malformed or
// that ask for something contradictory. Retract wins over neutral, and both win over
// every other field, so those are not examined. There is no retracted position on
// the A8, so both mean centre. Rates are applied as joint rates.
bool decode_set_attitude(const uint8_t payload[SET_ATTITUDE_SIZE], Motion_Command &command);

constexpr size_t HEARTBEAT_SIZE = Mavlink_Field::Heartbeat::SIZE;
constexpr size_t COMMAND_ACK_SIZE = Mavlink_Field::Command_Ack::SIZE;
constexpr size_t DEVICE_INFORMATION_SIZE = Mavlink_Field::Gimbal_Device_Information::SIZE;
constexpr size_t ATTITUDE_STATUS_SIZE = Mavlink_Field::Gimbal_Device_Attitude_Status::SIZE;

// custom_mode carries the exact fault bits. The attitude status has only broad flags, and
// it stops when a fault makes the pose unusable. The heartbeat does not.
void encode_heartbeat(uint8_t out[HEARTBEAT_SIZE], const Status &status);
void encode_ack(uint8_t out[COMMAND_ACK_SIZE], uint16_t command, Mav_Result result, uint8_t system,
                uint8_t component);
// The limits are those of the angles that a sender asks for, so they turn over with the gimbal.
void encode_information(uint8_t out[DEVICE_INFORMATION_SIZE], const Config &config, Mounting mounting, uint32_t time_ms);
void encode_attitude_status(uint8_t out[ATTITUDE_STATUS_SIZE], const Status &status, uint32_t time_ms);

}  // namespace Protocol
}  // namespace Gimbal
