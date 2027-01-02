"""Run the C13 thermal helper and the app's palette class against a fake infrared SDK."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

C13 = Path(__file__).resolve().parents[2] / "camera_app/src/backends/c13"
SDK = r"""
#include <stdio.h>
#include <stdlib.h>
static int device;
int ir_control_handle_create(void **p) { *p = &device; return 0; }
void *iri2c_handle_create(void *p) { return p; }
int iri2c_device_open(void *p, const char *name) { (void)p; (void)name; return 0; }
void *ircmd_create_handle(void *p) { return p; }
int basic_frame_temp_info_get(void *p, void *v) { (void)p; (void)v; return 1; }
int basic_palette_idx_get(void *p, int *v) {
    FILE *f = fopen(getenv("FAKE_PALETTE"), "r");
    (void)p;
    if (!f) return -205;
    int ok = fscanf(f, "%d", v) == 1;
    fclose(f);
    return ok ? 0 : -205;
}
int basic_palette_idx_set(void *p, int v) {
    (void)p;
    if (getenv("FAKE_IGNORE")) return 0;
    FILE *f = fopen(getenv("FAKE_PALETTE"), "w");
    if (!f) return -205;
    fprintf(f, "%d", v);
    fclose(f);
    return 0;
}
"""
APP = r"""
#include "palette.h"
#include <cstdarg>
static C13Palette *current;
void ca_log(const char *format, ...) {
    va_list args;
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
    puts("");
    // Hangs if the log is written with the palette lock held.
    uint8_t value;
    if (current) current->get(&value);
}
static int64_t now_ms() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return int64_t(t.tv_sec)*1000 + t.tv_nsec/1000000;
}
// Steps: get (once), read (get until it answers), failed, sleep, or a palette to set.
int main(int argc, char **argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    C13Palette palette(argv[1], 300, 100);
    current = &palette;
    for (int i = 2; i < argc; ++i) {
        const std::string step = argv[i];
        if (step == "sleep") { usleep(2500000); continue; }
        uint8_t value = 99;
        if (step == "failed") {
            if (palette.failed(&value)) printf("failed %u\n", value); else puts("no failure");
            continue;
        }
        int rc;
        const int64_t give_up = now_ms() + 1000;
        do {
            const int64_t before = now_ms();
            rc = step == "get" || step == "read" ? palette.get(&value) : palette.set(uint8_t(atoi(argv[i])));
            const int error = errno;
            if (now_ms() - before > 100) puts("BLOCKED");
            if (rc && step == "read") usleep(5000);
            errno = error;
        } while (rc && step == "read" && now_ms() < give_up);
        if (rc) puts(errno == EINVAL ? "EINVAL" : errno == EAGAIN ? "EAGAIN" : "other");
        else if (value != 99) printf("%u\n", value);
        else puts("ok");
    }
}
"""


class PaletteTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.dir = Path(cls.temp.name)
        (cls.dir / "sdk.c").write_text(SDK)
        (cls.dir / "app.cpp").write_text(APP)
        for name in ("ircam", "iri2c", "ircmd"):
            subprocess.run(["cc", "-shared", "-fPIC", "-o", cls.dir / f"lib{name}.so", cls.dir / "sdk.c"], check=True)
        cls.helper = cls.dir / "c13-temperatures"
        subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-o", cls.helper,
                        f'-DTHERMAL_BUS="{cls.dir}/bus"',
                        C13 / "temperatures.c", "-ldl"], check=True)
        cls.app = cls.dir / "app"
        subprocess.run(["c++", "-std=gnu++17", "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-I", C13,
                        "-I", C13.parents[2] / "include", "-o", cls.app, cls.dir / "app.cpp", "-lpthread"], check=True)
        cls.module = cls.dir / "module"
        cls.bus = cls.dir / "bus"

    def setUp(self):
        self.bus.touch()

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def env(self, **env):
        return {**os.environ, "LD_LIBRARY_PATH": str(self.dir), "FAKE_PALETTE": str(self.module), **env}

    def run_app(self, *steps, helper=None, **env):
        return subprocess.run([self.app, helper or self.helper, *steps], env=self.env(**env), check=True, timeout=10,
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True).stdout.splitlines()

    def script(self, name, body):
        path = self.dir / name
        path.write_text("#!/bin/sh\n" + body)
        path.chmod(0o700)
        return path

    def test_select(self):
        self.module.write_text("0")
        self.assertEqual(self.run_app("get", "read", "10", "read", "3", "sleep", "get", "failed"),
                         ["EAGAIN", "0", "ok", "10", "ok", "3", "no failure"])
        self.assertEqual(self.module.read_text(), "3")
        # The new choice is read back by the next app start.
        self.assertEqual(self.run_app("read"), ["3"])

    def test_invalid(self):
        self.module.write_text("4")
        self.assertEqual(self.run_app("1", "12", "read"), ["EINVAL", "EINVAL", "4"])

    def test_module_ignores_or_fails(self):
        self.module.write_text("4")
        failed = "C13 thermal palette 3 could not be set: Input/output error"
        self.assertEqual(self.run_app("3", "sleep", "failed", "failed", "read", FAKE_IGNORE="1"),
                         ["ok", failed, "failed 3", "no failure", "4"])
        self.module.unlink()
        self.assertEqual(self.run_app("read", "3", "sleep"), ["EAGAIN", "ok", failed])

    def test_hung_helper(self):
        """The caller never waits, and the limit also covers a helper that closed its output."""
        failed = "C13 thermal palette 3 could not be set: Connection timed out"
        for body in ("exec sleep 5\n", "echo 3\nexec sleep 5 >&-\n"):
            slow = self.script("slow", body)
            self.assertEqual(self.run_app("get", "3", "get", "sleep", helper=slow), ["EAGAIN", "ok", "EAGAIN", failed])
        self.assertEqual(self.run_app("3", "sleep", helper=self.dir / "missing"),
                         ["ok", "C13 thermal palette 3 could not be set: Input/output error"])

    def test_requested_is_not_reported_as_read(self):
        """A choice the module has not taken is never given as its palette."""
        self.module.write_text("4")
        self.assertEqual(self.run_app("read", "3", "get", FAKE_IGNORE="1")[:3], ["4", "ok", "EAGAIN"])

    def test_retries_are_spaced(self):
        """A module that is busy for a while still gets the palette, and nothing is reported as failed."""
        calls = self.dir / "busy_calls"
        busy = self.script("busy", f'date +%s%N >> {calls}\n[ $(wc -l < {calls}) -gt 3 ] || exit 1\n'
                                   f'exec {self.helper} "$@"\n')
        self.module.write_text("0")
        self.assertEqual(self.run_app("3", "sleep", "get", "failed", helper=busy), ["ok", "3", "no failure"])
        times = [int(t) for t in calls.read_text().split()]
        self.assertEqual(len(times), 4)
        self.assertTrue(all(b - a >= 95e6 for a, b in zip(times, times[1:])), times)

    def test_older_failure_is_dropped(self):
        """A failure is not reported once there is a new choice, or the module took it after all."""
        self.module.write_text("4")
        failed = "C13 thermal palette 3 could not be set: Input/output error"
        self.assertEqual(self.run_app("3", "sleep", "4", "failed", FAKE_IGNORE="1"),
                         ["ok", failed, "ok", "no failure"])
        calls = self.dir / "late_calls"
        late = self.script("late", f'echo >> {calls}\n[ $(wc -l < {calls}) -gt 5 ] || exit 1\n'
                                   f'exec {self.helper} "$@"\n')
        self.module.write_text("3")
        self.assertEqual(self.run_app("3", "sleep", "read", "failed", helper=late),
                         ["ok", failed, "3", "no failure"])

    def test_select_again_after_outside_change(self):
        """Selecting the palette already shown still reaches the module."""
        calls = self.dir / "calls"
        counted = self.script("counted", f'echo "$*" >> {calls}\nexec {self.helper} "$@"\n')
        self.module.write_text("0")
        self.run_app("3", "sleep", "3", "sleep", helper=counted)
        self.assertEqual(calls.read_text().splitlines(), ["--palette 3", "--palette 3"])

    def helper_rc(self, *args):
        return subprocess.run([self.helper, *args], env=self.env(), stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, timeout=10).returncode

    def test_helper_input(self):
        self.module.write_text("4")
        for bad in ("abc", "3x", "", "1", "12", "-1"):
            self.assertEqual(self.helper_rc("--palette", bad), 2, bad)
        self.assertEqual(self.module.read_text(), "4")
        for good in ("0", "2", "11"):
            self.assertEqual(self.helper_rc("--palette", good), 0, good)

    def test_helper_needs_the_lock(self):
        self.module.write_text("4")
        self.bus.unlink()
        self.assertEqual(self.helper_rc("--palette", "3"), 1)
        self.assertEqual(self.module.read_text(), "4")


if __name__ == "__main__":
    unittest.main()
