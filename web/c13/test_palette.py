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
#include <cstring>
int main(int argc, char **argv) {
    C13Palette palette(argv[1], 300);
    uint8_t value = 99;
    for (int i = 2; i < argc; ++i) {
        int rc = strcmp(argv[i], "get") ? palette.set(uint8_t(atoi(argv[i]))) : palette.get(&value);
        if (rc) printf("%s ", errno == EINVAL ? "EINVAL" : errno == ETIMEDOUT ? "ETIMEDOUT" : "EIO");
        else if (!strcmp(argv[i], "get")) printf("%u ", value);
        else printf("ok ");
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
        subprocess.run(["c++", "-std=gnu++17", "-Wall", "-Wextra", "-Werror", "-I", C13, "-o", cls.app,
                        cls.dir / "app.cpp", "-lpthread"], check=True)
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
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True).stdout.split()

    def test_select(self):
        self.module.write_text("0")
        self.assertEqual(self.run_app("get", "10", "get", "3", "get"), ["0", "ok", "10", "ok", "3"])
        self.assertEqual(self.module.read_text(), "3")
        # The new choice is read back by the next app start.
        self.assertEqual(self.run_app("get"), ["3"])

    def test_invalid(self):
        self.module.write_text("4")
        self.assertEqual(self.run_app("1", "12", "get"), ["EINVAL", "EINVAL", "4"])

    def test_module_ignores_or_fails(self):
        self.module.write_text("4")
        self.assertEqual(self.run_app("3", "get", FAKE_IGNORE="1"), ["EIO", "4"])
        self.module.unlink()
        self.assertEqual(self.run_app("get", "3"), ["EIO", "EIO"])

    def test_hung_helper(self):
        slow = self.dir / "slow"
        slow.write_text("#!/bin/sh\nexec sleep 5\n")
        slow.chmod(0o700)
        self.assertEqual(self.run_app("3", helper=slow), ["ETIMEDOUT"])
        self.assertEqual(self.run_app("3", helper=self.dir / "missing"), ["EIO"])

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
