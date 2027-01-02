#pragma once

#include "camera_app/log.h"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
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
    explicit C13Palette(std::string program = beside_app(), int limit_ms = 4000, int again_ms = 2000) :
        helper(std::move(program)), timeout_ms(limit_ms), retry_ms(again_ms) {}
    ~C13Palette()
    {
        {
            std::lock_guard<std::mutex> guard(lock);
            stopping = true;
        }
        wake.notify_one();
        if (worker.joinable()) worker.join();
    }
    // The palette the module last reported. EAGAIN until it is read, and while a change is under way.
    int get(uint8_t *value)
    {
        if (!value) { errno = EINVAL; return -1; }
        std::lock_guard<std::mutex> guard(lock);
        if (wanted < 0 && known < 0) {
            reading = true;
            start();
        }
        if (wanted >= 0 || known < 0) { errno = EAGAIN; return -1; }
        *value = uint8_t(known);
        return 0;
    }
    // Accepts the choice; the worker sets it, and failed() reports when it gave up.
    int set(uint8_t value)
    {
        if (value > 11 || value == 1) { errno = EINVAL; return -1; }
        std::lock_guard<std::mutex> guard(lock);
        gave_up = -1; // an older failure no longer matters
        if (wanted == value) return 0; // already being tried
        wanted = value;
        failures = 0;
        retry_at = 0;
        start();
        return 0;
    }
    // True once if the latest choice was given up on.
    bool failed(uint8_t *value)
    {
        std::lock_guard<std::mutex> guard(lock);
        if (gave_up < 0) return false;
        *value = uint8_t(gave_up);
        gave_up = -1;
        return true;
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
    // Called with the lock held.
    bool due() const { return stopping || reading || (wanted >= 0 && now_ms() >= retry_at); }
    void run()
    {
        std::unique_lock<std::mutex> guard(lock);
        while (true) {
            if (wanted >= 0) {
                const int64_t wait_ms = std::max<int64_t>(0, retry_at - now_ms());
                wake.wait_for(guard, std::chrono::milliseconds(wait_ms), [this] { return due(); });
            } else {
                wake.wait(guard, [this] { return due(); });
            }
            if (stopping) return;
            if (!due()) continue;
            const int value = wanted;
            reading = false;
            guard.unlock();
            char text[12];
            snprintf(text, sizeof text, "%d", value);
            const int result = request(value < 0 ? nullptr : text);
            const int error = errno;
            guard.lock();
            known = result;
            if (known == gave_up) gave_up = -1; // the module took it after all
            if (value < 0 || value != wanted || stopping) continue;
            if (result < 0 && ++failures < max_tries) {
                retry_at = now_ms() + retry_ms;
                continue;
            }
            wanted = -1;
            if (result >= 0) continue;
            gave_up = value;
            // The log can block, and get() runs on the loop that stops the gimbal.
            guard.unlock();
            ca_log("C13 thermal palette %d could not be set: %s", value, strerror(error));
            guard.lock();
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
    const int timeout_ms, retry_ms;
    static constexpr unsigned max_tries = 5;
    std::mutex lock;
    std::condition_variable wake;
    std::thread worker;
    std::atomic<bool> stopping{false};
    bool reading{};
    int wanted{-1}, known{-1}, gave_up{-1}; // -1: nothing to set, not read, none
    unsigned failures{};
    int64_t retry_at{};
};
