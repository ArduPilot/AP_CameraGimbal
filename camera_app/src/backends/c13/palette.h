#pragma once

#include "camera_app/log.h"
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <limits.h>
#include <mutex>
#include <poll.h>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <time.h>
#include <unistd.h>

// The thermal module's palette, read and set through the c13-temperatures helper.
// The module's index is the ca_thermal_palette value. The helper can take seconds,
// and the callers' loop also stops the gimbal, so a worker thread runs it.
class C13Palette {
public:
    explicit C13Palette(std::string program = beside_app(), int limit_ms = 4000) :
        helper(std::move(program)), timeout_ms(limit_ms) {}
    ~C13Palette()
    {
        {
            std::lock_guard<std::mutex> guard(lock);
            stopping = true;
        }
        wake.notify_one();
        if (worker.joinable()) worker.join();
    }
    // The palette in use or being set. EAGAIN until the module has been read.
    int get(uint8_t *value)
    {
        if (!value) { errno = EINVAL; return -1; }
        std::lock_guard<std::mutex> guard(lock);
        if (wanted < 0 && known < 0) {
            reading = true;
            start();
            errno = EAGAIN;
            return -1;
        }
        *value = uint8_t(wanted >= 0 ? wanted : known);
        return 0;
    }
    // Accepts the choice; the worker sets it and logs a failure.
    int set(uint8_t value)
    {
        if (value > 11 || value == 1) { errno = EINVAL; return -1; }
        std::lock_guard<std::mutex> guard(lock);
        wanted = value;
        failures = 0;
        start();
        return 0;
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
    // Called with the lock held.
    void start()
    {
        if (!worker.joinable()) worker = std::thread(&C13Palette::run, this);
        wake.notify_one();
    }
    void run()
    {
        std::unique_lock<std::mutex> guard(lock);
        while (true) {
            wake.wait(guard, [this] { return stopping || wanted >= 0 || reading; });
            if (stopping) return;
            const int value = wanted;
            reading = false;
            guard.unlock();
            char text[12];
            snprintf(text, sizeof text, "%d", value);
            const int result = request(value < 0 ? nullptr : text);
            const int error = errno;
            guard.lock();
            known = result;
            if (value < 0 || value != wanted || stopping) continue;
            if (result < 0 && ++failures < 3) continue;
            if (result < 0) ca_log("C13 thermal palette %d could not be set: %s", value, strerror(error));
            wanted = -1;
        }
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
        bool open = true, exited = false;
        int status = 0;
        // The limit covers the helper's exit as well as its output.
        while (!exited && !stopping && now_ms() < deadline) {
            if (open) {
                pollfd p{out[0], POLLIN, 0};
                if (poll(&p, 1, 50) > 0) {
                    const ssize_t n = read(out[0], text + used, sizeof(text) - 1 - used);
                    if (n > 0) used += size_t(n);
                    else if (n == 0 || errno != EINTR) open = false;
                    if (used == sizeof(text) - 1) open = false;
                }
            } else {
                exited = waitpid(child, &status, WNOHANG) == child;
                if (!exited) usleep(5000);
            }
        }
        close(out[0]);
        if (!exited) {
            kill(child, SIGKILL);
            while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
        }
        char *end = text;
        const long index = strtol(text, &end, 10);
        if (!exited || !WIFEXITED(status) || WEXITSTATUS(status) || end == text || index < 0 || index > 255) {
            errno = exited ? EIO : ETIMEDOUT;
            return -1;
        }
        return int(index);
    }
    const std::string helper;
    const int timeout_ms;
    std::mutex lock;
    std::condition_variable wake;
    std::thread worker;
    std::atomic<bool> stopping{false};
    bool reading{};
    int wanted{-1}, known{-1}; // -1: nothing to set, not read
    unsigned failures{};
};
