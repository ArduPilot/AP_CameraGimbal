"""a8_ram_probe.py against a pretended OpenOCD. Nothing here opens USB or a real probe."""
import contextlib
import io
import json
import os
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import a8_ram_probe as tool

# The pretended OpenOCD and MCU. MODE says what is wrong. It logs every command.
FAKE = r'''#!%s -B
import json, os, re, socket, struct, sys
if "--version" in sys.argv:
    sys.exit(print("Open On-Chip Debugger " + os.environ.get("FAKE_VERSION", "0.12.0")))
mode, log = os.environ["MODE"], open(os.environ["FAKE_LOG"], "a")
commands = sys.argv[2::2]
log.write("".join(c + "\n" for c in commands)); log.flush()
if mode == "no probe":
    sys.exit("Error: open failed")
flash, block = open(os.environ["FAKE_FLASH"], "rb").read(), open(os.environ["FAKE_BLOCK"], "rb").read()
ram, state = bytearray(0x8000), dict(was_reset=True, low=False, halted=False, started=False, polls=0)
words = {0xE000ED00: 0x410FC241, 0xE0042000: 0x00080000 | 0x00A04500, 0x4002201C: 0x03FFFFFC, 0x4002101C: 0, 0x40021018: 0, 0x40021024: 0x10000000}
words.update({"wrong chip": {0xE0042000: 0x10036410}, "protected": {0x4002201C: 0x03FFFFFE},
              "protected for ever": {0x4002201C: 0x83FFFFFC}, "hardware watchdog": {0x4002201C: 0x03FFFFF8},
              "stock has run": {0x40021018: 0x1D}}.get(mode, {}))
def answer(c):
    if c == "adapter assert srst":
        state["low"] = True
    if c == "adapter deassert srst" and state["low"]:
        state["was_reset"] = mode != "no reset wire"
    if c == "reset halt":
        state["halted"] = mode not in ("no reset wire", "no catch")
        return "" if state["halted"] else "TARGET: a8.cpu - Not halted"
    if c == "reset run":
        state["halted"] = mode == "reset fails"
    if c == "reg pc":
        return "pc (/32): 0x%%08x\n" %% (struct.unpack_from("<I", flash, 4)[0] & ~1)
    if c.startswith("resume"):
        state.update(halted=False, started=mode != "does not start")
    if c.startswith("write_memory"):
        at = int(c.split()[1], 16) - 0x20000000
        for i, w in enumerate(re.search(r"\{(.*)\}", c)[1].split()):
            struct.pack_into("<I", ram, at + 4 * i, int(w, 16) ^ (mode == "bad load" and at == 0 and i == 5))
    if c.startswith("read_memory"):
        _, at, _, count = c.split()
        at, count = int(at, 16), int(count)
        if at == 0xE000EDF0:
            value = (0x01030003 if state["halted"] else 0x01010001) | state["was_reset"] << 25
            state["was_reset"] = mode == "resets by itself"
            return hex(value)
        if at in words:
            return hex(words[at])
        if at == 0x20000200 and state["started"]:
            state["polls"] += 1
            if mode == "connection lost" and state["polls"] == 2:
                os._exit(1)
            if (mode == "target lost" and state["polls"] >= 2 or mode == "one bad read" and state["polls"] == 2):
                return "Failed to read memory"
            ram[0x200:0x200 + len(block)] = block
            if mode == "reset while running":
                words[0x40021024] = 0x12000000
                ram[0x200:0x210] = bytes(16)
            elif mode == "hangs" or state["polls"] < 3:
                struct.pack_into("<2I", ram, 0x20C, 2, 0 if mode == "hangs" else state["polls"])
        data = flash[at - 0x08000000:] if at < 0x20000000 else ram[at - 0x20000000:]
        return " ".join(map(hex, struct.unpack_from("<%%dI" %% count, data)))
    return ""
server = socket.create_server(("127.0.0.1", int(commands[0].split()[1])))
client, buffer = server.accept()[0], b""
while True:
    part = client.recv(65536)
    if not part:
        sys.exit()
    buffer += part
    while b"\x1a" in buffer:
        command, buffer = buffer.split(b"\x1a", 1)
        command = command.decode()
        log.write(command + "\n"); log.flush()
        client.sendall(answer(command).encode() + b"\x1a")
        if command == "shutdown":
            sys.exit()
''' % sys.executable


def block(**changes):
    """A good result, as the program would leave it."""
    head = dict.fromkeys(tool.NAMES, 0)
    head.update(magic=tool.MAGIC, version=2, bytes=tool.BLOCK_SIZE, state=tool.DONE, heartbeat=40000, core_hz=144000000,
                rounds_started=1000, rounds_completed=1000, frames=1000, imu_id=0x3D, imu_ok=1, samples=100, registers_complete=1,
                same_yaw=0xFFFFFFFF, same_roll=0xFFFFFFFF, same_pitch=0xFFFFFFFF)
    flags = changes.pop("flags", 63)
    head.update(changes)
    raw = tool.HEAD.pack(*head.values()) + bytes(range(96))
    for i in range(100):
        raw += tool.SAMPLE.pack(700000 + 100000 * i, 4095 if i % 2 else 1, 1200, 1400, flags, 662, 0, 4096, 0, 3, -2, 1, 1400)
    words = struct.unpack(f"<{len(raw) // 4}I", raw)
    check = words[0]
    for word in words[5:]:
        check = (check << 5 | check >> 27) & 0xFFFFFFFF ^ word
    return raw + struct.pack("<I", check)


def program():
    image = bytearray(0x2000)
    struct.pack_into("<2I", image, 0, 0x2000C000, 0x20001001)
    struct.pack_into("<4I", image, 0x200, tool.MAGIC, 2, tool.BLOCK_SIZE, tool.LOADED)
    return bytes(image)


class Tool(unittest.TestCase):
    def setUp(self):
        place = tempfile.TemporaryDirectory()
        self.addCleanup(place.cleanup)
        self.folder = Path(place.name)
        self.flash = struct.pack("<2I", 0x20002000, 0x08000101) + bytes(range(256)) * 2047 + bytes(248)
        for name, data in (("fake", FAKE.encode()), ("flash", self.flash), ("block", block()), ("image", program())):
            (self.folder / name).write_bytes(data)
        (self.folder / "fake").chmod(0o700)

    def go(self, mode, *arguments, **more):
        (self.folder / "log").write_text("")
        environment = dict(MODE=mode, FAKE_LOG=str(self.folder / "log"), FAKE_FLASH=str(self.folder / "flash"),
                           FAKE_BLOCK=str(self.folder / "block"), **more)
        with mock.patch.dict(os.environ, environment), contextlib.redirect_stdout(io.StringIO()) as out:
            code = tool.main([*arguments, "--openocd", str(self.folder / "fake"), "--image", str(self.folder / "image")])
        self.log = (self.folder / "log").read_text().splitlines()
        for command in self.log:
            self.assertTrue(tool.allowed(command), command)
        return code, out.getvalue()

    def run_mode(self, mode, *arguments, **more):
        return self.go(mode, "run", "--connect", *arguments, "--out", str(self.folder / f"{mode}-PRIVATE.json"), **more)

    def test_good_run(self):
        code, text = self.run_mode("good")
        self.assertEqual(code, 0, text)
        self.assertIn("All checks passed", text)
        self.assertIn("moved 2", text)      # 4095 and 1 are neighbours
        self.assertEqual(self.log[-3:], ["reset run", "read_memory 0xe000edf0 32 1", "shutdown"])
        self.assertLess(self.log.index("adapter deassert srst"), self.log.index(tool.RESET_WIRE))
        self.assertLess(self.log.index(tool.RESET_WIRE), self.log.index("reset halt"))
        saved = self.folder / "good-PRIVATE.json"
        self.assertEqual(len(json.loads(saved.read_text())["sample"]), 100)
        self.assertEqual(saved.stat().st_mode & 0o777, 0o600)
        self.assertEqual(self.run_mode("good")[0], 2)      # never overwrites
        self.assertEqual(self.log, [])
        self.assertEqual(self.go("good", "run", "--connect", "--out", str(self.folder / "x.json"))[0], 2)

    def test_refusals_write_nothing(self):
        for mode, words in {"no reset wire": "reset wire", "stock has run": "reset wire", "wrong chip": "not the A8's MCU",
                            "protected": "NEVER remove", "protected for ever": "NEVER remove", "hardware watchdog": "by hardware",
                            "no probe": "could not connect"}.items():
            with self.subTest(mode):
                code, text = self.run_mode(mode)
                self.assertEqual(code, 2)
                self.assertIn(words, text)
                self.assertFalse([c for c in self.log if c.startswith(("write", "resume"))])
                # Only a core that we hold is started again. One that we do not hold runs already.
                held = mode in ("hardware watchdog", "stock has run")
                self.assertEqual("reset run" in self.log, held)

    def test_no_halt_without_the_reset_wire(self):
        for action in (self.run_mode, lambda mode: self.go(mode, "wire", "--connect")):
            for mode in ("no reset wire", "resets by itself"):
                code, text = action(mode)
                self.assertEqual((code, "reset wire" in text), (2, True))
                self.assertFalse([c for c in self.log if c.startswith(("reset ", "write", "resume", tool.RESET_WIRE))])
        self.assertEqual(self.go("good", "wire", "--connect")[0], 0)
        self.assertFalse([c for c in self.log if c.startswith(("reset ", "write", "resume", tool.RESET_WIRE))])

    def test_without_the_reset_wire(self):
        code, text = self.run_mode("no wire needed", "--no-reset-wire")
        self.assertEqual((code, "All checks passed" in text), (0, True))
        self.assertIn(tool.NO_RESET, self.log)
        self.assertFalse({tool.RESET_WIRE, tool.PULSE, *tool.PULSE_STEPS} & set(self.log))
        self.assertLess(self.log.index(f"read_memory 0x{tool.CHIP_ID:08x} 32 1"), self.log.index("reset halt"))
        for mode in ("no catch", "stock has run"):      # not stopped, or stopped too late: it must run again
            code, text = self.run_mode(mode, "--no-reset-wire")
            self.assertEqual((code, "did not stop" in text), (2, True))
            self.assertFalse([c for c in self.log if c.startswith(("write", "resume"))])
            self.assertLess(self.log.index("reset halt"), self.log.index("reset run"))
        for mode in ("wrong chip", "protected", "hardware watchdog"):
            self.assertEqual(self.run_mode(mode, "--no-reset-wire")[0], 2)
            self.assertFalse([c for c in self.log if c.startswith(("reset ", "write", "resume"))])

    def test_failures_while_running(self):
        for mode, words in {"bad load": "not started", "does not start": "did not start", "reset while running": "vanished",
                            "hangs": "stopped in state 2", "connection lost": "Cut the gimbal's power",
                            "target lost": "a read failed"}.items():
            with self.subTest(mode):
                code, text = self.run_mode(mode)
                self.assertEqual(code, 2)
                self.assertIn(words, text)
                self.assertIn("No result was saved", text)
                self.assertEqual("reset run" in self.log, mode != "connection lost")
        code, text = self.run_mode("reset fails")
        self.assertIn("Cut the gimbal's power", text)
        self.assertEqual(self.run_mode("good", FAKE_VERSION="0.11.0")[0], 2)

        self.assertEqual(self.run_mode("one bad read")[0], 0)
        text = self.run_mode("reset while running")[1]
        self.assertIn("before the start: command (0x10000000)", text)
        self.assertIn("after the failure: memory protection (MMU), command (0x12000000)", text)
        self.assertLess(text.index("after the failure"), text.index("Resetting the MCU"))

    def test_problems_are_shown(self):
        for changes, row in ((dict(flags=63 - 2), "roll encoder"), (dict(imu_id=0xFF, imu_ok=0), "motion sensor"),
                             (dict(flags=31), "supply"), (dict(flags=63 - 8), "motion readings"), (dict(frames=999), "sensor bus"), (dict(core_hz=8000000), "crystal"),
                             (dict(same_yaw=1), "yaw registers"), (dict(state=tool.READING), "program")):
            bad = [name for name, _, good, _ in tool.judge(tool.decode(block(**changes))) if not good]
            self.assertEqual(bad, [row])
        with self.assertRaises(tool.Stop):
            tool.decode(block()[:-1] + b"\x00")

    def test_compare(self):
        backup = self.folder / "backup"
        backup.write_bytes(self.flash)
        code, text = self.go("good", "compare", str(backup), "--connect")
        self.assertEqual((code, "matches" in text), (0, True))
        self.assertFalse([c for c in self.log if c.startswith(("reset ", "write", "resume", tool.RESET_WIRE))])
        other = bytearray(self.flash)
        other[0x1234] ^= 1
        other[0x1238] ^= 1
        other[-1] ^= 1
        backup.write_bytes(other)
        code, text = self.go("good", "compare", str(backup), "--connect")
        self.assertEqual(code, 1)
        self.assertIn("differs 0x08001234 to 0x08001238\ndiffers 0x0807ffff to 0x0807ffff\n", text)
        self.assertEqual(self.go("protected", "compare", str(backup), "--connect")[0], 2)
        backup.write_bytes(b"short")
        self.assertEqual(self.go("good", "compare", str(backup), "--connect")[0], 2)
        self.assertEqual(self.log, [])

    def test_dry_run_opens_nothing(self):
        with mock.patch.object(tool.subprocess, "Popen", side_effect=AssertionError), \
             mock.patch.object(tool.subprocess, "run", side_effect=AssertionError):
            code, text = self.go("good", "run")
            self.assertEqual(code, 0)
            self.assertIn("reset halt", text)
            self.assertEqual(self.go("good", "check")[1], text)
        self.assertEqual(self.log, [])

    def test_printed_commands_are_the_sent_ones(self):
        """Each kind of command of a real run, in its order, is in the printed list."""
        text = self.go("good", "check")[1].split("\nrun:\n")[1]
        printed = [" ".join(line.split()[:2]) for line in text.splitlines()[1:] if line]
        self.run_mode("good")
        sent = [" ".join(c.split()[:2]) for c in self.log[self.log.index(tool.RESET_WIRE) + 2:]]
        position = 0
        for command in printed:
            self.assertIn(command, sent[position:])
            position = sent.index(command, position) + 1

    def test_nothing_else_is_allowed(self):
        good = "write_memory 0x20000000 32 {0x1}"
        self.assertTrue(tool.allowed(good))
        for command in ("halt", "reset", "reset init", "program x.bin", "load_image x 0x20000000", "flash banks", "flash bank a stm32f1x 0 0 0 0 a8.cpu",
                        "flash probe 0", "flash write_image erase x", "flash erase_sector 0 0 1", "flash protect 0 0 1 off", "stm32f1x unlock 0",
                        "stm32f1x mass_erase 0", "stm32f1x options_write 0 SWWDG", "mww 0x40022004 0x45670123", "mwh 0x1ffff800 0xa5", "mwb 0x20000000 1",
                        "source x.cfg", "exec rm", "reg pc 0x0", "resume", "resume 0x08000000", "write_memory 0x08000000 32 {0x1}",
                        "write_memory 0x40022004 32 {0x45670123}", "write_memory 0x1ffff800 32 {0x1}", "write_memory 0xe000ed0c 32 {0x5fa0004}",
                        "write_memory 0x20007ffc 32 {0x1 0x2}", "write_memory 0x20000002 32 {0x1}", "write_memory 0x20000000 32 {[halt]}",
                        "write_memory 0x20000000 32 {$x}", "write_memory 0x20000000 32 {0x1} phys", "write_memory 0x20000000 16 {0x1}",
                        "write_memory 0x1ffffffc 32 {0x1 0x2}", "read_memory 0x1ffff800 32 4", "read_memory 0x40022000 32 1", "read_memory 0x0807fffc 32 2",
                        good + "; halt", good + "\nhalt", good + "\n", "init\n", "init; halt", "a8.cpu mww 0 0", "tcl_port 80", ""):
            self.assertFalse(tool.allowed(command), command)
            with self.assertRaises(AssertionError):
                tool.checked(command)
        for command in tool.FIXED:
            self.assertNotRegex(command, "flash|erase|unlock|option|program|source|halt(?<!reset halt)")

    def test_every_way_out_is_checked(self):
        """One place writes to OpenOCD and one starts it. Both use only checked commands."""
        source = Path(tool.__file__).read_text()
        self.assertEqual((source.count("sendall("), source.count("self.socket.sendall(checked(command)")), (1, 1))
        self.assertEqual((source.count("Popen("), source.count("Popen(command_line(")), (1, 1))
        self.assertEqual((source.count("subprocess.run("), source.count("subprocess.run([openocd, \"--version\"]")), (1, 1))
        self.assertNotRegex(source, r"os\.(system|popen|exec|spawn)")
        with mock.patch.object(tool, "CONFIG", (*tool.CONFIG, "flash bank x")), self.assertRaises(AssertionError):
            tool.command_line("openocd", tool.NO_RESET, 6666)
        link = tool.Link.__new__(tool.Link)
        link.socket = mock.Mock()
        with self.assertRaises(AssertionError):
            link.send("flash erase_address 0x08000000 0x80000")
        link.socket.sendall.assert_not_called()


if __name__ == "__main__":
    unittest.main()
