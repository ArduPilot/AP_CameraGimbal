// A full UART to the gimbal MCU must not stop the control loop, and a stop or a disarm goes out first.
// The real backend and web control, with a modelled UART that takes a given number of bytes.
#include <errno.h>
#include <stdint.h>
#include <string>
#include <unistd.h>
static std::string wire;
static size_t room = SIZE_MAX;
static int broken;
static ssize_t uart_write(int, const void *data, size_t length)
{
    if (broken) { errno = broken; return -1; }
    length = length < room ? length : room;
    if (!length) { errno = EAGAIN; return -1; }
    wire.append(static_cast<const char *>(data), length);
    if (room != SIZE_MAX) room -= length;
    return length;
}
#define write uart_write
#include "../src/backends/a8/control.cpp"
#include "../src/protocol/manual_control.cpp"
#undef NDEBUG
#include <assert.h>
#include <vector>

void ca_log(const char *, ...) {}
void ca_binlog_emit(uint8_t, const void *, size_t) {}
uint64_t ca_binlog_time_us() { return 0; }
void ca_binlog_feedback(const ca_gimbal_attitude *) {}
void ca_binlog_vendor(uint8_t, const uint8_t *, uint16_t) {}
void ca_binlog_packet(bool, uint8_t, uint8_t, uint32_t, uint16_t, const uint8_t *, size_t, int) {}
bool ca_mavlink_server_survey_owns_gimbal(const ca_mavlink_server *) { return false; }
bool ca_mavlink_server_armed(const ca_mavlink_server *) { return false; }
void ca_mavlink_server_suspend_gimbal(ca_mavlink_server *) {}
const ca_config *ca_media_settings(const ca_media *) { static ca_config s{}; return &s; }
float ca_media_zoom(const ca_media *) { return 1; }
int ca_media_capture_photo(ca_media *, ca_photo_scope) { return 0; }
int ca_media_set_recording(ca_media *, bool) { return 0; }

struct rig {
    ca_backend *b = static_cast<ca_backend *>(calloc(1, sizeof(ca_backend)));
    ca_manual_control web{};
    rig(bool replacement)
    {
        wire.clear();
        room = SIZE_MAX;
        broken = 0;
        b->uart_fd = open("/dev/null", O_RDWR);
        b->mounting_direction = 1;
        b->mounting_direction_known = true;
        b->emit = [](void *, const uint8_t *, size_t) {};
        web.fd = -1;
        web.backend = b;
        b->manual_control = &web.active;
        b->manual_command = &web.executing;
        if (replacement) status();
    }
    ~rig() { ca_backend_close(b); }
    void status()
    {
        uint8_t p[APCAM_GMCU_STATUS_SIZE] = {APCAM_GMCU_LAYOUT, APCAM_GMCU_ACTIVE, 0, 0, 1, 1, 0, 0};
        p[12] = 9;
        b->gimbal_mcu.receive(APCAM_GMCU_STATUS, p, sizeof(p), monotonic_ms());
    }
    void health()
    {
        uint8_t p[APCAM_GMCU_HEALTH_SIZE] = {APCAM_GMCU_LAYOUT};
        p[2] = 9;
        b->gimbal_mcu.receive(APCAM_GMCU_HEALTH, p, sizeof(p), monotonic_ms());
    }
    // Everything that reaches the MCU, by kind, each frame whole and valid.
    std::vector<std::pair<ca_uart_queue::kind, unsigned>> arrived()
    {
        room = SIZE_MAX;
        ca_backend_periodic(b);
        assert(b->uart_queue.empty());
        std::string bytes;
        bytes.swap(wire);
        std::vector<std::pair<ca_uart_queue::kind, unsigned>> frames;
        while (!bytes.empty()) {
            const uint8_t *f = reinterpret_cast<const uint8_t *>(bytes.data());
            const size_t length = f[3] + 13u;
            assert(f[0] == 0xaa && bytes.size() >= length && ca_crc16(f, length - 2) == (f[length - 2] | f[length - 1] << 8));
            frames.push_back({ca_uart_queue::classify(f, length), f[10]});
            bytes.erase(0, length);
        }
        return frames;
    }
};
using kind = ca_uart_queue::kind;

static void nothing_waits()
{
    rig r(true);
    apcam_manual_packet p{};
    p.action = APCAM_MANUAL_ACQUIRE;
    assert(command(&r.web, &p) == 0);
    p.action = APCAM_MANUAL_RIGHT;
    p.value = 30;
    p.sequence = 1;
    assert(command(&r.web, &p) == 0);
    (void)r.arrived();
    room = 0;
    const uint64_t due = r.web.stop_ms, start = now_ms();
    for (; now_ms() < due + 5; usleep(1000)) {
        const uint64_t before = now_ms();
        r.status();
        r.health();
        ca_manual_control_update(&r.web);
        (void)ca_backend_request_gimbal_attitude(r.b);
        assert(now_ms() - before < 50);
    }
    assert(now_ms() - start < 400 && !r.web.stop_ms);  // the pulse ended in time
    const auto frames = r.arrived();
    assert(!frames.empty() && frames[0].first == kind::STOP);
    printf("UART full for %llu ms: stop first of %zu frames\n", (unsigned long long)(due - start), frames.size());
}

static void order()
{
    for (const size_t part : {0, 7}) {  // also with the first frame sent in part
        rig r(true);
        room = part;
        assert(ca_backend_request_gimbal_attitude(r.b) == 0);
        assert(ca_backend_set_gimbal_angles(r.b, 0.1f, 0.2f) == 0);
        assert(ca_backend_set_gimbal_rates(r.b, 0.2f, 0) == 0);
        assert(ca_backend_set_gimbal_neutral(r.b) == 0);
        assert(ca_backend_set_gimbal_rates(r.b, 0, 0) == 0);
        uint8_t off[APCAM_GMCU_DISARM_SIZE] = {};
        assert(ca_backend_send_gimbal_mcu(r.b, APCAM_GMCU_DISARM, off, sizeof(off)) == 0);
        assert(ca_backend_set_gimbal_rates(r.b, 0, 0) == 0);
        assert(ca_backend_set_gimbal_rates(r.b, 0.3f, 0) == 0);  // wanted after the stop
        const auto frames = r.arrived();
        std::vector<kind> kinds;
        for (const auto &frame : frames) kinds.push_back(frame.first);
        const std::vector<kind> late{kind::DISARM, kind::STOP, kind::OTHER, kind::MOTION}, begun{kind::OTHER, kind::DISARM, kind::STOP, kind::MOTION};
        assert(kinds == (part ? begun : late));
    }
    // Stock firmware gets what upstream sends, in its order.
    rig r(false);
    room = 0;
    assert(ca_backend_set_gimbal_rates(r.b, 0.2f, 0) == 0 && ca_backend_request_gimbal_attitude(r.b) == 0);
    assert(ca_backend_set_gimbal_rates(r.b, 0, 0) == 0);
    const auto frames = r.arrived();
    assert(frames.size() == 3 && frames[0].first == kind::MOTION && frames[1].first == kind::OTHER && frames[2].first == kind::STOP);
}

static void closing()
{
    {
        rig r(true);
        room = 5;
        assert(ca_backend_set_gimbal_rates(r.b, 0, 0) == 0 && wire.size() == 5);
        room = SIZE_MAX;
    }
    assert(wire.size() == 25);  // the rest of the stop
}

static void overflow()
{
    rig r(true);
    room = 0;
    unsigned accepted = 0;
    while (ca_backend_request_gimbal_attitude(r.b) == 0) accepted++;
    assert(errno == EAGAIN && accepted == 32);
    assert(ca_backend_set_gimbal_rates(r.b, 0, 0) == 0);  // there is always room for it
    const auto frames = r.arrived();
    assert(frames.size() == 32 && frames[0].first == kind::STOP);
    broken = EIO;
    assert(ca_backend_request_gimbal_attitude(r.b) < 0 && errno == EIO && r.b->uart_queue.empty());
}

int main()
{
    setbuf(stdout, nullptr);
    alarm(20);  // code that waits for the UART would never end
    nothing_waits();
    order();
    closing();
    overflow();
    puts("PASS gimbal UART: nothing waits, stop and disarm go first");
}
