// The gimbal firmware's links, controller and stabiliser with a SYNTHETIC gimbal, in real time, for
// ArduPilot SITL and the SITL camera application. Everything portable is the real code.
//
// sitl_gimbal EXTERNAL_TCP_PORT CAMERA_UDP_PORT upright|inverted
//   EXTERNAL_TCP_PORT  ArduPilot connects here, as to the gimbal's serial port at 115200 baud
//   CAMERA_UDP_PORT    the camera application's udp:// port, 0 for none
// Standard input: "roll pitch yaw" of the vehicle in degrees. The gimbal is switched on by the
// first, and off and on again by any other line. Standard output: one JSON line each 0.2 s, with the true direction of the camera.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../boards/sim_a8_voltage/profile.h"
#include "../core/pointing.h"
#include "../protocols/adapter.h"
#include "../protocols/link.h"
#include "gimbal_plant.h"

using namespace Gimbal;
namespace P = Gimbal::Protocol;

namespace {

constexpr double DEG = M_PI / 180.0;

uint64_t clock_us()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<uint64_t>(t.tv_sec) * 1000000 + static_cast<uint64_t>(t.tv_nsec) / 1000;
}

int listener(int type, int port)
{
    const int fd = socket(AF_INET, type | SOCK_NONBLOCK, 0), on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(static_cast<uint16_t>(port));
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) || (type == SOCK_STREAM && listen(fd, 1))) {
        perror("port");
        exit(2);
    }
    return fd;
}

Sim::Base_Motion base_of(const double rpy[3], bool inverted)
{
    Sim::Base_Motion m;  // right-forward-up, so heading turns the other way
    m.angle_rad[ROLL] = rpy[0] * DEG + (inverted ? M_PI : 0);
    m.angle_rad[PITCH] = rpy[1] * DEG;
    m.angle_rad[YAW] = -rpy[2] * DEG;
    return m;
}

// Until the test ends or the power is switched off.
int run(int external, int camera, bool inverted, int &autopilot, double wanted[3], double rpy[3], bool &off)
{
    static sockaddr_in camera_peer{};  // kept: a serial port needs no address
    Sim::Gimbal_Plant plant{Sim::Plant_Config{}};
    plant.set_base(base_of(rpy, inverted));
    Pointing pointing;
    if (!pointing.init(sim_a8_voltage_profile, sim_a8_voltage_gains, Sim::Gimbal_Plant::controller_config(4000))) return 2;
    P::Config config;
    config.stabilised = true;
    config.camera_must_answer = camera >= 0;
    config.boot_id = static_cast<uint32_t>(clock_us()) | 1U;
    config.build_id = "sitl";
    config.firmware_version = 0x00040900;
    P::Link link(config);
    P::Reporter reporter;
    P::Status status{};
    Output output{};
    Pointing_Input input{};
    unsigned attitudes = 0, refused = 0, ready_ms = 0;
    uint64_t last_attitude = 0;
    const uint64_t start = clock_us();
    char text[256];
    size_t text_size = 0;

    for (uint64_t ms = 1;; ms++) {
        const uint64_t due = start + ms * 1000, real = clock_us();
        if (real < due) usleep(static_cast<useconds_t>(due - real));
        const uint64_t now_us = ms * 1000;
        for (ssize_t n; (n = read(0, text + text_size, sizeof(text) - 1 - text_size)) != -1;) {
            if (n == 0) return 0;  // the test is over
            text_size += static_cast<size_t>(n);
            text[text_size] = 0;
            while (char *end = static_cast<char *>(memchr(text, '\n', text_size))) {
                off |= sscanf(text, "%lf %lf %lf", &wanted[0], &wanted[1], &wanted[2]) != 3;
                text_size -= static_cast<size_t>(end + 1 - text);
                memmove(text, end + 1, text_size + 1);
            }
            if (text_size == sizeof(text) - 1) text_size = 0;
            if (off) return 0;
        }
        if (autopilot < 0 && (autopilot = accept4(external, nullptr, nullptr, SOCK_NONBLOCK)) >= 0) {
            const int on = 1;
            setsockopt(autopilot, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
        }
        uint8_t data[2048];
        // 115200 baud brings 11.52 bytes each millisecond.
        const size_t room = (ms * 1152 / 100) - ((ms - 1) * 1152 / 100);
        const ssize_t got = autopilot < 0 ? -1 : read(autopilot, data, room);
        if (got == 0) return 0;
        for (ssize_t i = 0; i < got; i++) link.receive_external(data[i], now_us);
        if (camera >= 0) {
            socklen_t size = sizeof(camera_peer);
            for (ssize_t n; (n = recvfrom(camera, data, sizeof(data), 0, reinterpret_cast<sockaddr *>(&camera_peer), &size)) > 0;) {
                for (ssize_t i = 0; i < n; i++) link.receive_camera(data[i], now_us);
            }
        }
        if (link.attitude().receipt_us != last_attitude) {
            last_attitude = link.attitude().receipt_us;
            attitudes++;
        }
        for (int i = 0; i < 4; i++) {
            float q_v[3];
            for (uint8_t k = 0; k < 3; k++) q_v[k] = Pointing::q_voltage(k, output.axis[k].voltage_v);
            for (int k = 0; k < 3; k++) rpy[k] += std::remainder(wanted[k] - rpy[k], 360.0) * 0.25e-3 / 0.1;  // it arrives in steps
            plant.step(q_v, base_of(rpy, inverted));
            input.time_us = now_us + static_cast<uint64_t>(i) * 250;
            input.imu = plant.imu();
            input.imu_valid = true;
            input.encoder = plant.encoder();
            input.calibrated_axes = ALL_AXES;
            input.aircraft = P::aircraft_attitude(link.attitude());
            P::Motion_Command request;
            Command command{};
            if (link.take_disarm() || link.take_release()) pointing.disarm();
            const bool any = i == 1 && link.take_command(now_us, request);
            if (any) command = P::controller_command(request);
            // As boards/siyi_a8/control.cpp: only motion starts the motors, once the checks have passed for a while.
            ready_ms = output.state != State::READY ? 0 : ready_ms + (i == 1);
            if (any && ready_ms >= 300 && command.mode != Mode::KEEP_ALIVE && command.mode != Mode::HOLD) pointing.arm(command.source);
            pointing.step(input, any ? &command : nullptr, output);
            refused += output.command_result > Command_Result::ACCEPTED;
            if (i == 1) status = reporter.report(input.time_us, Sample{}, any ? &command : nullptr, output, P::Mounting::UNKNOWN);
        }
        P::add_pointing(pointing.status(), now_us, status);
        link.update(now_us, status);
        for (size_t n; (n = link.pull_external(data, sizeof(data), now_us)) > 0;) {
            if (autopilot >= 0 && write(autopilot, data, n) < 0 && errno != EAGAIN) return 0;
        }
        for (size_t n; (n = link.pull_camera(data, sizeof(data), now_us)) > 0;) {
            if (camera_peer.sin_port) sendto(camera, data, n, 0, reinterpret_cast<sockaddr *>(&camera_peer), sizeof(camera_peer));
        }
        if (ms % 200 == 0) {
            const Euler e = plant.camera();
            const double cr = cos(e.roll_rad), sr = sin(e.roll_rad), cp = cos(e.pitch_rad), sp = sin(e.pitch_rad);
            const double cy = cos(e.yaw_rad), sy = sin(e.yaw_rad), side = inverted ? -1 : 1;
            const double forward[3] = {sy * sr * sp + cy * cp, cy * sr * sp - sy * cp, -cr * sp};  // north, east, down
            const double right[3] = {side * sy * cr, side * cy * cr, side * sr};
            static unsigned seen = 0;
            printf("{\"t\":%.1f,\"forward\":[%.5f,%.5f,%.5f],\"right\":[%.5f,%.5f,%.5f],\"late_ms\":%.1f,\"attitude_hz\":%u,\"refused\":%u,"
                   "\"refusal\":%u,\"aligned\":%d,\"heading\":%d,\"faults\":%u,\"sensor\":%u,\"yaw_lock\":%d}\n",
                   static_cast<double>(ms) / 1000, forward[0], forward[1], forward[2], right[0], right[1], right[2],
                   static_cast<double>(clock_us() - due) / 1000, (attitudes - seen) * 5, refused, status.refusal,
                   pointing.status().aligned, pointing.status().heading_valid, output.fault_bits, pointing.status().sensor_faults,
                   pointing.status().yaw_mode == Yaw_Mode::LOCK);
            fflush(stdout);
            seen = attitudes;
        }
    }
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc != 4) return 2;
    const int external_port = atoi(argv[1]), camera_port = atoi(argv[2]);
    const bool inverted = !strcmp(argv[3], "inverted");
    const int external = listener(SOCK_STREAM, external_port);
    const int camera = camera_port ? listener(SOCK_DGRAM, camera_port) : -1;
    fcntl(0, F_SETFL, O_NONBLOCK);
    int autopilot = -1;

    double wanted[3] = {0, 0, 0}, rpy[3];
    {
        char line[128] = "";
        size_t size = 0;
        while (!strchr(line, '\n') && size < sizeof(line) - 1) {
            const ssize_t n = read(0, line + size, sizeof(line) - 1 - size);
            if (n == 0) return 0;
            size += n > 0 ? static_cast<size_t>(n) : 0;
            line[size] = 0;
            usleep(1000);
            uint8_t lost[4096];  // sent to a gimbal without power
            if (autopilot < 0) autopilot = accept4(external, nullptr, nullptr, SOCK_NONBLOCK);
            while (autopilot >= 0 && read(autopilot, lost, sizeof(lost)) > 0) {}
            while (camera >= 0 && read(camera, lost, sizeof(lost)) > 0) {}
        }
        if (sscanf(line, "%lf %lf %lf", &wanted[0], &wanted[1], &wanted[2]) != 3) return 2;
        memcpy(rpy, wanted, sizeof(rpy));
    }
    bool off = false;
    do {
        // Everything new, as after a start. Two seconds without power come before a restart.
        uint8_t lost[4096];
        for (int i = 0; off && i < 2000; i++) {
            usleep(1000);
            if (read(autopilot, lost, sizeof(lost)) == 0) return 0;
            while (camera >= 0 && read(camera, lost, sizeof(lost)) > 0) {}
        }
        off = false;
        if (run(external, camera, inverted, autopilot, wanted, rpy, off)) return 2;
    } while (off);
    return 0;
}
