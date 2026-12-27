#pragma once

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <limits.h>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

// The thermal module's palette, read and set through the c13-temperatures helper.
// The module's index is the ca_thermal_palette value.
class C13Palette {
public:
    explicit C13Palette(std::string program = beside_app(), int limit_ms = 4000) :
        helper(std::move(program)), timeout_ms(limit_ms) {}
    int get(uint8_t *value)
    {
        if (!value) { errno = EINVAL; return -1; }
        std::lock_guard<std::mutex> guard(lock);
        // Only this app changes the palette, so read the module once.
        if (known < 0 && (known = request(nullptr)) < 0) return -1;
        *value = uint8_t(known);
        return 0;
    }
    int set(uint8_t value)
    {
        if (value > 11 || value == 1) { errno = EINVAL; return -1; }
        std::lock_guard<std::mutex> guard(lock);
        if (known == value) return 0;
        char text[4];
        snprintf(text, sizeof text, "%u", unsigned(value));
        known = request(text);
        return known < 0 ? -1 : 0;
    }
private:
    static std::string beside_app()
    {
        char path[PATH_MAX];
        const ssize_t n = readlink("/proc/self/exe", path, sizeof path);
        std::string app(path, n > 0 ? size_t(n) : 0);
        return app.substr(0, app.rfind('/') + 1) + "c13-temperatures";
    }
    static int64_t now_ms()
    {
        timespec t{};
        clock_gettime(CLOCK_MONOTONIC, &t);
        return int64_t(t.tv_sec)*1000 + t.tv_nsec/1000000;
    }
    // Returns the palette the module reports, or -1.
    int request(const char *value)
    {
        int out[2];
        if (pipe2(out, O_CLOEXEC)) return -1;
        const char *argv[] = {helper.c_str(), "--palette", value, nullptr};
        const pid_t child = vfork();
        if (child == 0) {
            if (dup2(out[1], STDOUT_FILENO) >= 0) execv(argv[0], const_cast<char *const *>(argv));
            _exit(127);
        }
        close(out[1]);
        if (child < 0) { close(out[0]); return -1; }
        char text[16]{};
        size_t used = 0;
        const int64_t deadline = now_ms() + timeout_ms;
        bool finished = false;
        while (used < sizeof(text) - 1) {
            const int64_t left = deadline - now_ms();
            pollfd p{out[0], POLLIN, 0};
            if (left <= 0 || (poll(&p, 1, int(left)) < 0 && errno != EINTR)) break;
            if (!p.revents) continue;
            const ssize_t n = read(out[0], text + used, sizeof(text) - 1 - used);
            if (n == 0) { finished = true; break; }
            if (n > 0) used += size_t(n);
            else if (errno != EINTR) break;
        }
        close(out[0]);
        if (!finished) kill(child, SIGKILL);
        int status = 0;
        while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
        char *end = text;
        const long index = strtol(text, &end, 10);
        if (!finished || !WIFEXITED(status) || WEXITSTATUS(status) || end == text || index < 0 || index > 255) {
            errno = finished ? EIO : ETIMEDOUT;
            return -1;
        }
        return int(index);
    }
    const std::string helper;
    const int timeout_ms;
    std::mutex lock;
    int known{-1};
};
