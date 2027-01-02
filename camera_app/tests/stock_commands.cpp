// Everything that the A8 camera application writes to a gimbal with stock firmware, as text. Built by
// test_stock_commands.py from this tree and from upstream's, so use only what both have. The clock is ours.
#include "../src/protocol/mavlink_server.cpp"
#include "camera_app/manual_control.h"
#include "camera_app/private_uart.h"
#include "camera_app/siyi.h"
#include "apcam/manual_control.h"
#include <netinet/in.h>
#include <pty.h>
#undef NDEBUG
#include <assert.h>
#include <string>

static uint64_t now_us = 100000000;
static int gimbal_fd = -1;
static std::string from_gimbal;
extern "C" {
int __wrap_clock_gettime(clockid_t, struct timespec *t)
{
    t->tv_sec = now_us / 1000000;
    t->tv_nsec = now_us % 1000000 * 1000;
    return 0;
}
ssize_t __real_write(int, const void *, size_t);
ssize_t __wrap_write(int fd, const void *data, size_t length)
{
    if (fd != gimbal_fd) return __real_write(fd, data, length);
    for (size_t i = 0; i < length; i++) printf("%02x", static_cast<const uint8_t *>(data)[i]);
    puts("");
    return length;
}
ssize_t __real_read(int, void *, size_t);
ssize_t __wrap_read(int fd, void *data, size_t length)
{
    if (fd != gimbal_fd) return __real_read(fd, data, length);
    length = std::min(length, from_gimbal.size());
    memcpy(data, from_gimbal.data(), length);
    from_gimbal.erase(0, length);
    if (!length) errno = EAGAIN;
    return length ? length : -1;
}
}
void ca_log(const char *, ...) {}
uint64_t ca_binlog_time_us() { return now_us; }
void ca_binlog_emit(uint8_t, const void *, size_t) {}
void ca_binlog_message(const char *) {}
bool ca_binlog_active() { return false; }
void ca_binlog_feedback(const ca_gimbal_attitude *) {}
void ca_binlog_vendor(uint8_t, const uint8_t *, uint16_t) {}
void ca_binlog_packet(bool, uint8_t, uint8_t, uint32_t, uint16_t, const uint8_t *, size_t, int) {}
void ca_metadata_set_vehicle_attitude_motion(float, float, float, float, uint64_t) {}
void ca_metadata_set_gimbal_attitude(float, float, float, uint64_t) {}
void ca_metadata_set_velocity(float, float, float, uint64_t) {}
void ca_metadata_set_position(int32_t, int32_t, float, float, float, uint64_t) {}
void ca_support_mavlink_send(ca_support_mavlink *, const mavlink_message_t *) {}
void ca_media_tracking_stop(ca_media *, ca_tracking_owner) {}
const ca_config *ca_media_settings(const ca_media *) { static ca_config settings{}; return &settings; }
float ca_media_zoom(const ca_media *) { return 1; }
int ca_media_capture_photo(ca_media *, ca_photo_scope) { return 0; }
int ca_media_set_recording(ca_media *, bool) { return 0; }

static ca_backend *backend;
static ca_mavlink_server server;
static ca_manual_control manual;
static uint32_t noise = 1;
static uint8_t next_byte() { noise = noise * 1664525 + 1013904223; return noise >> 24; }

static void link_frame(uint8_t flags, uint8_t command, const uint8_t *payload, size_t size)
{
    static uint16_t sequence;
    uint8_t frame[300] = {0xaa, flags, 2, uint8_t(size), 0, uint8_t(sequence), uint8_t(sequence >> 8), 0x2e, 0x2c, 0x6b, command};
    sequence++;
    frame[4] = ca_crc8_maxim(frame, 4);
    memcpy(frame + 11, payload, size);
    const uint16_t crc = ca_crc16(frame, 11 + size);
    frame[11 + size] = crc;
    frame[12 + size] = crc >> 8;
    from_gimbal.append(reinterpret_cast<char *>(frame), 13 + size);
    while (!from_gimbal.empty()) assert(ca_backend_handle_fd(backend) == 0);
}
static void siyi_from_gimbal(uint8_t opcode, const uint8_t *payload, size_t size)
{
    uint8_t packet[300];
    const size_t length = ca_siyi_build(packet, sizeof(packet), 2, 1, opcode, payload, size);
    link_frame(8, 0x16, packet, length);
}
static void pose(int roll, int pitch, int yaw)
{
    const int values[] = {yaw * 10, pitch * 10, roll * 10, 0, 0, 0};
    uint8_t payload[12];
    for (unsigned i = 0; i < 6; i++) { payload[2 * i] = values[i]; payload[2 * i + 1] = values[i] >> 8; }
    siyi_from_gimbal(0x0d, payload, sizeof(payload));
}
static void mavlink(const mavlink_message_t &message)
{
    uint8_t bytes[300];
    const size_t length = mavlink_msg_to_send_buffer(bytes, &message);
    for (size_t at = 0; at < length; at += 200) link_frame(8, 0x3f, bytes + at, std::min<size_t>(200, length - at));
}
static void pass(unsigned ms)
{
    for (; ms >= 20; ms -= 20) {
        now_us += 20000;
        ca_manual_control_update(&manual);
        ca_backend_periodic(backend);
        flush_mcu(&server, now_us / 1000);
    }
}
static void network(uint8_t opcode, const uint8_t *payload, size_t size)
{
    uint8_t packet[300];
    const size_t length = ca_siyi_build(packet, sizeof(packet), 1, 7, opcode, payload, size);
    (void)ca_backend_handle_siyi(backend, packet, length);
}

static void vehicle(float roll, float pitch, float yaw)
{
    float q[4];
    euler_to_quaternion(roll, pitch, yaw, q);
    mavlink_message_t message;
    mavlink_msg_autopilot_state_for_gimbal_device_pack(1, 1, &message, now_us, 1, 154, q, 0, 1, 2, 3, 0, 0, 0, 0, 0);
    mavlink(message);
    mavlink_msg_attitude_pack(1, 1, &message, now_us / 1000, roll, pitch, yaw, 0, 0, 0.1f);
    mavlink(message);
}

static void run(int mounting, int client)
{
    printf("# mounting %d: %s\n", mounting, client == 0 ? "start" : client == 1 ? "angles and rates" : client == 2 ? "SDK" :
           client == 3 ? "web" : client == 4 ? "MAVLink" : "other replies of the gimbal");
    const float degree = PI_F / 180;
    if (client == 0) {
        const uint8_t direction = mounting;
        pass(1500);
        link_frame(10, 0x17, &direction, 1);
        pose(0, mounting == 2 ? 180 : 0, 0);
        pass(3000);
    } else if (client == 1) {
        for (int pitch = -200; pitch <= 200; pitch += 7)
            for (int yaw = -200; yaw <= 200; yaw += 23) (void)ca_backend_set_gimbal_angles(backend, pitch * degree, yaw * degree);
        for (int rate = -120; rate <= 120; rate++) (void)ca_backend_set_gimbal_rates(backend, rate * degree, rate * -0.7f * degree);
        (void)ca_backend_set_gimbal_neutral(backend);
        ca_vehicle_state state{};
        state.attitude_rad[2] = 1;
        (void)ca_backend_send_vehicle_state(backend, &state);
        state.have_position = true;
        (void)ca_backend_send_vehicle_state(backend, &state);
        for (int command : {0x9a, 0x9b, 0x06, 0x07, 0x20})
            for (int value = -128; value < 128; value += 3) {
                const uint8_t payload[2] = {uint8_t(value), uint8_t(-value)};
                ca_private_frame frame{};
                frame.control = 9;
                frame.source = 0x11;
                frame.destination = 0x2e;
                frame.link = 0x11;
                frame.command = command;
                frame.payload = payload;
                frame.payload_length = command == 0x9b ? 1 : 2;
                (void)ca_backend_handle_private(backend, &frame);
            }
    } else if (client == 2) {
        for (unsigned opcode = 0; opcode < 256; opcode++) {
            uint8_t payload[24] = {};
            network(opcode, payload, 0);
            for (unsigned value = 0; value < 12; value++) { payload[0] = value; network(opcode, payload, 1); }
            for (unsigned size : {2, 3, 4, 8, 12, 16, 20}) {
                for (unsigned i = 0; i < size; i++) payload[i] = next_byte();
                network(opcode, payload, size);
            }
        }
    } else if (client == 3) {
        const int browser = socket(AF_INET, SOCK_DGRAM, 0);
        struct sockaddr_in address{};
        socklen_t length = sizeof(address);
        assert(getsockname(manual.fd, (struct sockaddr *)&address, &length) == 0);
        apcam_manual_packet token{};
        const auto send = [&](unsigned action, float value, uint32_t sequence) {
            apcam_manual_packet packet = token;
            packet.magic = APCAM_MANUAL_MAGIC;
            packet.action = action;
            packet.value = value;
            packet.sequence = sequence;
            assert(sendto(browser, &packet, sizeof(packet), 0, (struct sockaddr *)&address, sizeof(address)) == sizeof(packet));
            printf("# action %u value %g sequence %u\n", action, value, sequence);
            pass(20);
            assert(recv(browser, &packet, sizeof(packet), 0) == sizeof(packet));
            if (action == APCAM_MANUAL_ACQUIRE) token = packet;
        };
        send(APCAM_MANUAL_RIGHT, 30, 1);
        for (uint32_t first : {0, 1}) {
            send(APCAM_MANUAL_ACQUIRE, 0, 0);
            uint32_t sequence = first;
            for (unsigned action : {APCAM_MANUAL_LEFT, APCAM_MANUAL_STOP, APCAM_MANUAL_RIGHT, APCAM_MANUAL_UP, APCAM_MANUAL_DOWN,
                                    APCAM_MANUAL_CENTER, APCAM_MANUAL_RENEW, APCAM_MANUAL_UP, APCAM_MANUAL_ZOOM}) {
                send(action, action == APCAM_MANUAL_ZOOM ? 2 : 30, sequence);
                send(action, action == APCAM_MANUAL_ZOOM ? 2 : 30, sequence);
                if (first) sequence++;
            }
            send(APCAM_MANUAL_STOP, 0, 0);
            pass(400);
            const uint8_t stop[2] = {20, 20};
            network(0x07, stop, 2);  // blocked by the lease
            send(APCAM_MANUAL_RIGHT, 30, sequence + 2);
            if (first) pass(6000);  // the lease ends by itself
            else send(APCAM_MANUAL_RELEASE, 0, 0);
        }
        close(browser);
    } else if (client == 4) {
        mavlink_message_t message;
        mavlink_msg_heartbeat_pack(1, 1, &message, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, MAV_STATE_ACTIVE);
        for (unsigned second = 0; second < 12; second++) {
            mavlink(message);
            for (unsigned i = 0; i < 50; i++) {
                if (second > 4) vehicle(0.1f, -0.2f, 1);
                pose(i % 7, mounting == 2 ? 190 : -10, i);
                pass(20);
            }
        }
        for (float roll : {0.0f, 0.3f, -2.5f})
            for (float tilt : {0.0f, -PI_F / 2, PI_F / 2}) {
                vehicle(roll, tilt, 1);
                for (int pitch = -180; pitch <= 180; pitch += 15)
                    for (int yaw = -180; yaw <= 180; yaw += 40)
                        for (unsigned flags : {0U, 16U, 32U, 64U, 1U, 2U}) {
                            float q[4];
                            euler_to_quaternion(roll, pitch * degree, yaw * degree, q);
                            if (pitch == 30) q[1] = NAN;
                            if (pitch == 45) for (float &part : q) part *= 3;
                            mavlink_msg_gimbal_device_set_attitude_pack(1, 1, &message, 1, 154, flags, q, NAN,
                                pitch == 60 ? 0.5f : NAN, pitch == 75 ? -0.5f : NAN);
                            mavlink(message);
                        }
                pass(100);
            }
        for (float a : {-100.0f, -60.0f, 0.0f, 40.0f, NAN})
            for (float b : {-170.0f, 20.0f, NAN})
                for (float rate : {NAN, 15.0f}) {
                    mavlink_msg_command_long_pack(1, 1, &message, 1, 154, MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, 0, a, b, rate, rate, 0, 0, 0);
                    mavlink(message);
                    mavlink_msg_command_long_pack(1, 1, &message, 1, 154, MAV_CMD_DO_MOUNT_CONTROL, 0, a, 0, b, 0, 0, 0, 2);
                    mavlink(message);
                    pass(100);
                }
        ca_gimbal_attitude attitude{};
        attitude.roll_rad = 0.2f;
        attitude.pitch_rad = -1.4f;
        attitude.yaw_rad = 0.7f;
        pack_gimbal_status(&server, &message, &attitude);
        mavlink_msg_command_long_pack(1, 1, &message, 1, 154, MAV_CMD_REQUEST_MESSAGE, 0, MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION, 0, 0, 0, 0, 0, 0);
        mavlink(message);
        pass(4000);
    } else {
        for (unsigned command = 0; command < 256; command++) {
            if (command >= 0x60 && command <= 0x64) continue;  // only replacement firmware sends them
            for (unsigned size : {0, 1, 2, 6, 12, 20}) {
                uint8_t payload[20];
                for (uint8_t &part : payload) part = next_byte() % 5;
                if (command == 0x17) payload[0] = mounting;
                link_frame(10, command, payload, size);
                if (command != 1 || size) siyi_from_gimbal(command, payload, size);  // 01 is a question, and not one of stock
                pass(20);
            }
        }
        pass(2000);
    }
}

int main(int argc, char **argv)
{
    assert(argc == 3);
    setenv("CAMERA_APP_READY_PATH", "/nonexistent/ready", 1);
    int master;
    char name[100];
    assert(openpty(&master, &gimbal_fd, name, nullptr, nullptr) == 0);
    close(gimbal_fd);  // the backend gets the same number, the lowest that is free
    ca_backend_config config{};
    config.manual_control = &manual.active;
    config.manual_command = &manual.executing;
    config.name = "a8";
    config.uart_device = name;
    config.emit = [](void *, const uint8_t *, size_t) {};
    config.uart_emit = [](void *, const uint8_t *data, size_t length) { ca_mavlink_server_feed_mcu(&server, data, length); };
    config.private_emit = [](void *, const ca_private_frame *) {};
    config.recording_set = [](void *, bool) { return 0; };
    config.recording_get = [](void *) { return false; };
    config.zoom_set = [](void *, float) { return 0; };
    config.zoom_get = [](void *) { return 1.0f; };
    config.lens_set = [](void *, bool) { return 0; };
    config.lens_wide = [](void *) { return true; };
    config.autofocus = [](void *, uint16_t, uint16_t) { return 0; };
    config.manual_focus = [](void *, int) { return 0; };
    config.photo_capture = [](void *) { return 0; };
    config.thermal_gain_get = [](void *, uint8_t *value) { *value = 0; return 0; };
    config.thermal_gain_set = [](void *, uint8_t) { return 0; };
    config.thermal_palette_get = [](void *, uint8_t *value) { *value = 0; return 0; };
    config.thermal_palette_set = [](void *, uint8_t) { return 0; };
    config.inverted_set = [](void *, bool) { return 0; };
    config.orientation = CA_MOUNT_AUTO;
    assert(ca_backend_open(&backend, &config) == 0 && ca_backend_fd(backend) == gimbal_fd);
    server.backend = backend;
    server.autopilot_system_id = server.system_id = 1;
    server.autopilot_component_id = 1;
    server.camera_component_id = 100;
    server.gimbal_component_id = 154;
    server.udp_fd = server.listener_fd = server.uart_fd = -1;
    server.settings.gimbal_vehicle_state = true;
    for (auto &client : server.clients) client.fd = -1;
    struct sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    manual.backend = backend;
    manual.mavlink = &server;
    manual.fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    assert(bind(manual.fd, (struct sockaddr *)&address, sizeof(address)) == 0);
    run(atoi(argv[1]), 0);
    if (argv[2][0] != '0') run(atoi(argv[1]), atoi(argv[2]));
}
