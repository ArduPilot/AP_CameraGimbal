// The C13 laser backend, with a pseudo-terminal as its UART and a page of memory as its power registers.
#include "camera_app/backend.h"
#include "camera_app/binlog.h"
#include "camera_app/log.h"
#include "camera_app/metadata.h"
#include "camera_app/udp_transport.h"
#include <assert.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <new>
#include <pty.h>
#include <string>
#include <sys/file.h>
#include <sys/mman.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static uint64_t clock_ms = 10000;
static uint32_t registers[16384]; // both pins' registers start a page, so index 0 is the last level written
static bool registers_fail;
static int register_failures; // this many more opens fail
static int uart_opens;
static std::string uart_path;
enum { READ_REAL, READ_ERROR, READ_HANGUP };
static int read_mode;

static int test_clock(clockid_t, timespec *t)
{
    *t = {time_t(clock_ms / 1000), long(clock_ms % 1000) * 1000000};
    return 0;
}
static int test_open(const char *path, int flags)
{
    if (!strcmp(path, "/dev/mem")) {
        if (registers_fail || (register_failures && register_failures--)) { errno = EPERM; return -1; }
        return open("/dev/null", O_RDWR);
    }
    if (uart_path == path) uart_opens++;
    return open(path, flags);
}
static ssize_t test_read(int fd, void *data, size_t size)
{
    if (read_mode == READ_ERROR) { errno = EIO; return -1; }
    return read_mode == READ_HANGUP ? 0 : read(fd, data, size);
}
static bool write_fails, write_short;
static ssize_t test_write(int fd, const void *data, size_t size)
{
    if (write_fails) { errno = EIO; return -1; }
    if (write_short) { errno = EAGAIN; return write(fd, data, size - 1); } // errno as an earlier call left it
    return write(fd, data, size);
}
static void *test_mmap(void *, size_t, int, int, int, off_t) { return registers; }
static int test_munmap(void *, size_t) { return 0; }

#define clock_gettime test_clock
#define open test_open
#define read test_read
#define write test_write
#define mmap test_mmap
#define munmap test_munmap
#define usleep(us) ((void)(us))
#include "../src/backends/c13/control.cpp"
#undef clock_gettime
#undef open
#undef read
#undef write
#undef mmap
#undef munmap
#undef usleep

void ca_log(const char *, ...) {}
void ca_binlog_feedback(const ca_gimbal_attitude *) {}
void ca_binlog_lidar(float, bool) {}
void ca_metadata_set_lidar(float, uint64_t) {}

static const uint32_t power_on = 0x00080008, power_off = 0x00080000;
static const uint8_t reply[] = {0x55, 0xAA, 0x88, 0x01, 0xFF, 0x00, 0x34, 0xBB}; // 5.2 m

struct Laser {
    int master{-1}, slave{-1};
    ca_backend *backend{};
    Laser()
    {
        char name[64];
        assert(!openpty(&master, &slave, name, nullptr, nullptr));
        uart_path = name;
        uart_opens = 0;
        read_mode = READ_REAL;
        ca_backend_config config{};
        config.name = "c13";
        config.uart_device = "";
        config.lidar_device = uart_path.c_str();
        registers[0] = power_on; // left on by a crash
        assert(!ca_backend_open(&backend, &config) && registers[0] == power_off);
        assert(!ca_backend_set_lidar(backend, true) && registers[0] == power_on);
        run(1200);
    }
    ~Laser()
    {
        ca_backend_close(backend);
        assert(registers[0] == power_off);
        close(master);
        close(slave);
    }
    void run(unsigned ms)
    {
        for (unsigned i = 0; i < ms; i += 50) {
            clock_ms += 50;
            ca_backend_periodic(backend);
        }
    }
    void answer(size_t count) { assert(write(master, reply, count) == ssize_t(count)); }
};

static void test_range()
{
    Laser laser;
    ca_lidar_range range{};
    assert(!ca_backend_request_lidar(laser.backend));
    laser.answer(sizeof(reply));
    laser.run(50);
    assert(ca_backend_lidar(laser.backend, &range) && fabsf(range.range_m - 5.2f) < 0.01f);
    assert(!ca_backend_set_lidar(laser.backend, false) && registers[0] == power_off);
    assert(!ca_backend_lidar(laser.backend, &range));
}

// A reply cut short and still unread at the next request does not change the next range.
static void test_cut_short()
{
    Laser laser;
    ca_lidar_range range{};
    laser.answer(6);
    assert(!ca_backend_request_lidar(laser.backend));
    laser.answer(sizeof(reply));
    laser.run(50);
    assert(ca_backend_lidar(laser.backend, &range) && fabsf(range.range_m - 5.2f) < 0.01f);
}

static void test_hangup_reopens()
{
    Laser laser;
    read_mode = READ_HANGUP;
    laser.run(50);
    read_mode = READ_REAL;
    laser.run(1200);
    assert(uart_opens == 2);
}

// Off is not held back by a UART that keeps failing.
static void test_off_while_uart_fails()
{
    Laser laser;
    read_mode = READ_ERROR;
    laser.run(3000);
    // at every point of the one second between reopens
    for (unsigned i = 0; i < 25; i++) {
        laser.run(50);
        assert(!ca_backend_set_lidar(laser.backend, false) && registers[0] == power_off);
        assert(!ca_backend_set_lidar(laser.backend, true) && registers[0] == power_on);
    }
}

// A failed switch-off is tried again, once a second.
static void test_off_retried()
{
    Laser laser;
    registers_fail = true;
    assert(ca_backend_set_lidar(laser.backend, false) < 0);
    registers_fail = false;
    laser.run(500);
    assert(ca_backend_set_lidar(laser.backend, false) < 0 && registers[0] == power_on);
    laser.run(600);
    assert(!ca_backend_set_lidar(laser.backend, false) && registers[0] == power_off);
}

static void test_failed_request_reopens()
{
    Laser laser;
    write_fails = true;
    assert(ca_backend_request_lidar(laser.backend) < 0);
    write_fails = false;
    laser.run(1200);
    assert(uart_opens == 2 && !ca_backend_request_lidar(laser.backend));
}

static void test_short_request_reopens()
{
    Laser laser;
    write_short = true;
    const int result = ca_backend_request_lidar(laser.backend);
    const int error = errno;
    write_short = false;
    assert(result < 0 && error == EIO);
    laser.run(1200);
    assert(uart_opens == 2 && !ca_backend_request_lidar(laser.backend));
}

// The destructor closes the backend and checks that the laser is off.
static void test_close_tries_again()
{
    Laser laser;
    register_failures = 2;
}

int main(int argc, char **argv)
{
    void (*const tests[])() = {test_range, test_cut_short, test_hangup_reopens, test_off_while_uart_fails,
                               test_off_retried, test_failed_request_reopens, test_short_request_reopens,
                               test_close_tries_again};
    const int only = argc > 1 ? atoi(argv[1]) : -1;
    for (int i = 0; i < int(sizeof(tests) / sizeof(tests[0])); i++) if (only < 0 || only == i) tests[i]();
    puts("PASS C13 laser power, UART recovery and replies");
    return 0;
}
