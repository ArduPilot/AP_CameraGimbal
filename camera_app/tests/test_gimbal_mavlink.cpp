// The camera application's MAVLink between ArduPilot and the gimbal, on the A8 with its replacement
// gimbal firmware: telemetry rates, travel, directions and refusals. Real handlers, local clock.
#include "../../gimbal_mcu/protocols/mavlink_fields.h"  // before MAVLink's own macros
#define clock_gettime test_clock_gettime
#include "../src/protocol/mavlink_server.cpp"
#undef clock_gettime
#include <assert.h>
#include <string>
#include <vector>

// The gimbal firmware's byte offsets against the official headers, whose structures have the wire's layout.
#define SAME(message, field, at) static_assert(offsetof(mavlink_##message##_t, field) == at, #message "." #field);
GIMBAL_MAVLINK_FIELDS(SAME)
#undef SAME

static uint64_t now_ms = 100000;
int test_clock_gettime(clockid_t, struct timespec *value)
{
    value->tv_sec = now_ms / 1000;
    value->tv_nsec = (now_ms % 1000) * 1000000;
    return 0;
}
void ca_log(const char *, ...) {}
uint64_t ca_binlog_time_us() { return now_ms * 1000; }
void ca_binlog_emit(uint8_t, const void *, size_t) {}
void ca_binlog_message(const char *) {}
bool ca_binlog_active() { return false; }
void ca_metadata_set_vehicle_attitude_motion(float, float, float, float, uint64_t) {}
void ca_metadata_set_velocity(float, float, float, uint64_t) {}
void ca_media_tracking_stop(ca_media *, ca_tracking_owner) {}

static bool inverted;
static float pitch_sent, yaw_sent;
static std::vector<mavlink_message_t> sent;
static ca_gimbal_mcu_link mcu;
bool ca_backend_gimbal_inverted(const ca_backend *) { return inverted; }
bool ca_backend_replacement_gimbal(const ca_backend *) { return mcu.known(); }
ca_gimbal_mcu_link *ca_backend_gimbal_mcu(ca_backend *) { return &mcu; }
int ca_backend_set_gimbal_angles(ca_backend *, float pitch, float yaw) { pitch_sent = pitch; yaw_sent = yaw; return 0; }
int ca_backend_set_gimbal_rates(ca_backend *, float, float) { return 0; }
int ca_backend_set_gimbal_neutral(ca_backend *) { return 0; }

// What waits for the MCU, as MAVLink messages.
static void collect(ca_mavlink_server &server)
{
    for (size_t at = 0; at < server.mcu_output_length;) {
        const size_t length = server.mcu_output[at] | size_t(server.mcu_output[at + 1]) << 8;
        mavlink_status_t status {};
        mavlink_message_t buffer {}, message {};
        unsigned whole = 0;
        for (size_t i = 0; i < length; i++) {
            if (mavlink_frame_char_buffer(&buffer, &status, server.mcu_output[at + 2 + i], &message, &status) == MAVLINK_FRAMING_OK) whole++;
        }
        assert(whole == 1);
        sent.push_back(message);
        at += 2 + length;
    }
    server.mcu_output_length = 0;
}

static constexpr float DEG = PI_F / 180;
static const route uart = {.kind = ROUTE_MCU};

static void start(ca_mavlink_server &server)
{
    server.autopilot_system_id = server.system_id = 1;
    server.autopilot_component_id = 1;
    server.camera_component_id = 100;
    server.gimbal_component_id = 154;
    server.udp_fd = server.listener_fd = server.uart_fd = -1;
    for (auto &client : server.clients) client.fd = -1;
    server.have_mcu_peer = true;
    sent.clear();
}

// As the MCU sends it.
static void mcu_status(unsigned refusal = 0, uint8_t health = 0, uint8_t layout = APCAM_GMCU_LAYOUT)
{
    uint8_t status[APCAM_GMCU_STATUS_SIZE] = {layout, APCAM_GMCU_ACTIVE};
    status[7] = uint8_t(refusal << APCAM_GMCU_REFUSAL_SHIFT);
    mcu.receive(APCAM_GMCU_STATUS, status, sizeof(status), now_ms);
    uint8_t report[APCAM_GMCU_HEALTH_SIZE] = {APCAM_GMCU_LAYOUT};
    report[6] = health;
    mcu.receive(APCAM_GMCU_HEALTH, report, sizeof(report), now_ms);
}

// An autopilot that sends the vehicle's state at hz until the camera sets another interval.
static float state_rate(float hz, bool replacement, unsigned seconds = 30)
{
    static ca_mavlink_server server;
    server = {};
    start(server);
    mcu = {};
    double due = now_ms;
    for (unsigned ms = 0; ms < seconds * 1000; ms++) {
        now_ms++;
        if (replacement && ms % 500 == 0) mcu_status();
        mavlink_message_t message;
        if (hz > 0 && now_ms >= due) {
            due += 1000.0 / hz;
            const float q[4] = {1, 0, 0, 0};
            mavlink_msg_autopilot_state_for_gimbal_device_pack(1, 1, &message, now_ms * 1000, 0, 0, q, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            process_message(&server, &uart, &message);
        }
        if (ms % 1000 == 0) {
            mavlink_msg_heartbeat_pack(1, 1, &message, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, MAV_STATE_ACTIVE);
            process_message(&server, &uart, &message);
        }
        collect(server);
        for (const mavlink_message_t &out : sent) {
            if (out.msgid != MAVLINK_MSG_ID_COMMAND_LONG) continue;
            mavlink_command_long_t command;
            mavlink_msg_command_long_decode(&out, &command);
            if (command.command != MAV_CMD_SET_MESSAGE_INTERVAL || command.param1 != MAVLINK_MSG_ID_AUTOPILOT_STATE_FOR_GIMBAL_DEVICE) continue;
            assert(out.compid == 100 && command.target_system == 1 && command.target_component == 1);
            hz = 1e6f / command.param2;
            due = now_ms;
        }
        sent.clear();
    }
    return hz;
}

static void rates()
{
    for (const float hz : {0.0f, 4.0f, 10.0f, 16.0f, 25.0f, 39.0f, 41.0f, 50.0f, 100.0f, 400.0f}) {
        const float with = state_rate(hz, true), without = state_rate(hz, false);
        printf("vehicle state at %g Hz: %g with our firmware, %g with stock\n", hz, with, without);
        assert(with >= hz && with >= 40 && without == 10);
    }
}

static void travel()
{
    float low, high;
    mcu = {};
    inverted = true;  // stock firmware: as upstream
    ca_backend_gimbal_pitch_range(nullptr, &low, &high);
    assert(fabsf(low + 90 * DEG) < 1e-5f && fabsf(high - 25 * DEG) < 1e-5f);
    mcu_status();
    inverted = false;
    ca_backend_gimbal_pitch_range(nullptr, &low, &high);
    assert(fabsf(low + 90 * DEG) < 1e-5f && fabsf(high - 25 * DEG) < 1e-5f);
    inverted = true;
    ca_backend_gimbal_pitch_range(nullptr, &low, &high);
    assert(fabsf(low + 25 * DEG) < 1e-5f && fabsf(high - 90 * DEG) < 1e-5f);
    inverted = false;
}

static void multiply(const float a[4], const float b[4], float out[4])
{
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}
// Yaw, then roll, then pitch, each about its own axis.
static void joints(float roll, float pitch, float yaw, float q[4])
{
    const float z[4] = {cosf(yaw / 2), 0, 0, sinf(yaw / 2)}, x[4] = {cosf(roll / 2), sinf(roll / 2), 0, 0};
    const float y[4] = {cosf(pitch / 2), 0, sinf(pitch / 2), 0};
    float turned[4];
    multiply(z, x, turned);
    multiply(turned, y, q);
}
static float apart(const float a[4], const float b[4])
{
    const float dot = fabsf(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
    return 2 * acosf(fminf(1, dot)) / DEG;
}

static void directions()
{
    static ca_mavlink_server server;
    start(server);
    mcu_status();
    for (int pitch = -90; pitch <= 25; pitch += 5) {
        for (int yaw = -135; yaw <= 135; yaw += 15) {
            float q[4];
            mavlink_message_t message;
            // ArduPilot's own conversion, in single precision, rounds off differently near the vertical.
            euler_to_quaternion(0, pitch * DEG, yaw * DEG, q);
            mavlink_msg_gimbal_device_set_attitude_pack(1, 1, &message, 1, 154, 0, q, NAN, NAN, NAN);
            assert(handle_gimbal_set_attitude(&server, &message) == MAV_RESULT_ACCEPTED);
            if (fabsf(pitch_sent / DEG - pitch) > 0.1f || fabsf(yaw_sent / DEG - yaw) > 0.1f) {
                printf("asked for pitch %d yaw %d, got %.3f %.3f\n", pitch, yaw, pitch_sent / DEG, yaw_sent / DEG);
                assert(!"direction lost");
            }
            for (const float roll : {-10.0f, 0.0f, 10.0f}) {
                ca_gimbal_attitude pose {};
                pose.roll_rad = roll * DEG;
                pose.pitch_rad = pitch * DEG;
                pose.yaw_rad = yaw * DEG;
                pack_gimbal_status(&server, &message, &pose);
                mavlink_gimbal_device_attitude_status_t status;
                mavlink_msg_gimbal_device_attitude_status_decode(&message, &status);
                joints(pose.roll_rad, pose.pitch_rad, pose.yaw_rad, q);
                assert(apart(q, status.q) < 0.1f);
            }
        }
    }
    // A vehicle that stands on its tail keeps its attitude, whatever share of it is called yaw.
    for (const float pitch : {-90.0f, -89.99f, 89.99f, 90.0f}) {
        for (int yaw = -180; yaw < 180; yaw += 30) {
            float q[4], again[4], r, p, y;
            euler_to_quaternion(20 * DEG, pitch * DEG, yaw * DEG, q);
            quaternion_to_euler(q, &r, &p, &y, true);
            euler_to_quaternion(r, p, y, again);
            assert(apart(q, again) < 0.2f);
        }
    }
    float pitch, yaw;
    for (const float bad : {0.0f, NAN, INFINITY, 1e20f, 0.5f}) {
        const float q[4] = {bad, 0, 0, 0};
        assert(!quaternion_to_gimbal(q, &pitch, &yaw));
    }
}

static std::vector<std::string> complaints(unsigned refusal, uint8_t health, unsigned seconds, uint8_t layout = APCAM_GMCU_LAYOUT)
{
    static ca_mavlink_server server;
    server = {};
    start(server);
    mcu = {};
    std::vector<std::string> texts;
    for (unsigned ms = 0; ms < seconds * 1000; ms += 100) {
        now_ms += 100;
        mcu_status(refusal, health, layout);
        report_gimbal_complaint(&server, now_ms);
        collect(server);
        for (const mavlink_message_t &out : sent) {
            char text[51] = {};
            assert(out.msgid == MAVLINK_MSG_ID_STATUSTEXT && out.compid == 100);
            mavlink_msg_statustext_get_text(&out, text);
            texts.push_back(text);
        }
        sent.clear();
    }
    return texts;
}

static void refusals()
{
    assert(complaints(0, 0, 60).empty());
    assert(complaints(8, 0, 60).empty());  // another source is in control, which is no fault
    assert(complaints(APCAM_GMCU_NO_HEADING, 0, 1).empty());  // passes at every start
    const auto heading = complaints(APCAM_GMCU_NO_HEADING, 0, 60);
    assert(heading.size() == 2 && heading[0] == "Gimbal refused: no heading from autopilot");
    assert(complaints(APCAM_GMCU_NO_ATTITUDE, 0, 10).size() == 1);
    const auto limited = complaints(0, APCAM_GMCU_LIMITED, 60);
    assert(limited.size() == 1 && limited[0] == "Gimbal: target is beyond its travel");
    const auto mismatched = complaints(0, 0, 60, APCAM_GMCU_LAYOUT + 1);
    assert(mismatched.size() == 2 && mismatched[0] == "Gimbal and camera firmware do not match");
}

int main()
{
    rates();
    travel();
    directions();
    refusals();
    printf("gimbal MAVLink: rates, travel, directions and refusals passed\n");
}
