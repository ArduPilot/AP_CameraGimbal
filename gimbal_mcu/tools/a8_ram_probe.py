#!/usr/bin/env python3
"""Tests the sensors of a SIYI A8 mini from the gimbal MCU's RAM, through an ST-Link. Writes no flash.

    a8_ram_probe.py check                       print every command that a run sends. Connects to nothing
    a8_ram_probe.py compare BACKUP --connect    compare the flash with a 512 KiB backup, read only
    a8_ram_probe.py wire --connect              pulse the reset wire and see whether the MCU restarts
    a8_ram_probe.py run --connect               the same, then load the test to RAM, run it, show and save the result

Without --connect nothing is opened. Read docs/ram-probe.md first. Needs OpenOCD 0.12 or newer, nothing else.
Every command for OpenOCD passes allowed(). It knows no command that writes, erases or unlocks flash,
writes option bytes, writes a register or halts a running program, so none can be sent.
"""
import argparse
import json
import os
import re
import shutil
import signal
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IMAGE = ROOT / "build/siyi_a8_ram_probe/ram_probe.bin"
FLASH, FLASH_SIZE = 0x08000000, 0x80000
RAM, RAM_END = 0x20000000, 0x20008000       # the only range that is ever written
CPUID, CHIP_ID, OPTIONS, DHCSR = 0xE000ED00, 0xE0042000, 0x4002201C, 0xE000EDF0
APB2_CLOCKS, APB1_CLOCKS = 0x40021018, 0x4002101C
RESET_CAUSES = 0x40021024     # bits stay until the firmware clears them
CAUSES = {23: "RAM parity", 25: "memory protection (MMU)", 26: "reset pin", 27: "power-on", 28: "command", 29: "independent watchdog", 30: "window watchdog", 31: "low power"}
REGISTERS = (CPUID, CHIP_ID, OPTIONS, DHCSR, APB2_CLOCKS, APB1_CLOCKS, RESET_CAUSES)
CHUNK = 256     # words

# As in boards/siyi_a8/ram_probe/ram_probe.cpp
BLOCK, MAGIC, VERSION = RAM + 0x200, 0x50523841, 2
SAMPLES, SAMPLE = 100, struct.Struct("<I3HH7hH")
NAMES = ("magic version bytes state heartbeat reset_flags core_hz rounds_started rounds_completed frames "
         "timeouts rejected imu_id imu_ok adc_health samples registers_complete same_yaw same_roll same_pitch").split()
HEAD = struct.Struct(f"<{len(NAMES)}I")
BLOCK_SIZE = HEAD.size + 96 + SAMPLES * SAMPLE.size + 4
LOADED, STARTING, READING, DONE = range(4)
JOINTS = ("yaw", "roll", "pitch")

# No file of OpenOCD's own is used: its target files define a flash bank, and OpenOCD may probe that.
CONFIG = ("gdb_port disabled", "telnet_port disabled", "adapter driver hla", "hla_layout stlink",
          "hla_vid_pid 0x0483 0x3748 0x0483 0x374b 0x0483 0x374e 0x0483 0x374f 0x0483 0x3752 0x0483 0x3753",
          "transport select hla_swd", "adapter speed 1000", "swd newdap a8 cpu -expected-id 0",
          "dap create a8.dap -chain-position a8.cpu", "target create a8.cpu cortex_m -dap a8.dap")
RESET_WIRE, NO_RESET = "reset_config srst_only srst_nogate connect_assert_srst", "reset_config none"
PULSE = "reset_config srst_only srst_nogate"
# Without polling, nothing but this tool reads DHCSR, whose reset bit clears when read.
PULSE_STEPS = ("poll off", "adapter assert srst", "adapter deassert srst")
FIXED = {*CONFIG, RESET_WIRE, NO_RESET, PULSE, *PULSE_STEPS, "init", "reset halt", "reset run", "reg pc", "shutdown"}

NO_WIRE = """The reset wire (NRST) does not work, so the test was not started.
It needs that wire. Without it SIYI's firmware is already running when the probe connects: it may be driving
the motors, and its watchdog cannot be stopped. Cut the gimbal's power, then check the wire."""

NO_CATCH = """The MCU did not stop at its first instruction after the restart, so the test was not started.
It was restarted once more, without stopping it."""


class Stop(Exception):
    """Ends the run with a message for the user."""


def allowed(command):
    """True for the commands this tool may send, and for nothing else."""
    if command in FIXED:
        return True
    if match := re.fullmatch(r"tcl_port ([0-9]{4,5})", command, re.ASCII):
        return 1024 <= int(match[1]) <= 65535
    if match := re.fullmatch(r"resume 0x([0-9a-f]{8})", command, re.ASCII):
        return RAM <= int(match[1], 16) < RAM_END
    if match := re.fullmatch(r"read_memory 0x([0-9a-f]{8}) 32 ([0-9]{1,3})", command, re.ASCII):
        start, words = int(match[1], 16), int(match[2])
        end = start + 4 * words
        return start % 4 == 0 and 0 < words <= CHUNK and (
            FLASH <= start and end <= FLASH + FLASH_SIZE or RAM <= start and end <= RAM_END
            or start in REGISTERS and words == 1)
    if match := re.fullmatch(r"write_memory 0x([0-9a-f]{8}) 32 \{(0x[0-9a-f]{1,8}(?: 0x[0-9a-f]{1,8})*)\}", command, re.ASCII):
        start, words = int(match[1], 16), match[2].count(" ") + 1
        return start % 4 == 0 and words <= CHUNK and RAM <= start and start + 4 * words <= RAM_END
    return False


def checked(command):
    if "\n" in command or not allowed(command):
        raise AssertionError(f"not an allowed OpenOCD command: {command[:80]!r}")
    return command


def start_commands(reset, port):
    """Everything OpenOCD gets on its command line. init connects."""
    return [checked(c) for c in (f"tcl_port {port}", *CONFIG, reset, "init")]


def command_line(openocd, reset, port):
    return [openocd] + [part for c in start_commands(reset, port) for part in ("-c", c)]


def load_commands(image):
    for at in range(0, len(image), 4 * CHUNK):
        part = image[at:at + 4 * CHUNK]
        words = " ".join(f"0x{w:x}" for w in struct.unpack(f"<{len(part) // 4}I", part))
        yield checked(f"write_memory 0x{RAM + at:08x} 32 {{{words}}}")


def entry(image):
    return struct.unpack_from("<I", image, 4)[0] & ~1


def read_image(path):
    try:
        image = Path(path).read_bytes()
    except OSError:
        raise Stop(f"No test program at {path}. Build it: make -f tools/dev.mk gimbal-mcu-ram-probe")
    good = len(image) % 4 == 0 and BLOCK - RAM + BLOCK_SIZE <= len(image) <= RAM_END - RAM
    good = good and struct.unpack_from("<4I", image, BLOCK - RAM) == (MAGIC, VERSION, BLOCK_SIZE, LOADED)
    if not good or not RAM <= entry(image) < RAM + len(image):
        raise Stop(f"{path} is not the RAM test program of this version")
    return image


class Link:
    """One OpenOCD process and its local command port."""
    def __init__(self, openocd, reset):
        if not shutil.which(openocd):
            raise Stop(f"{openocd} was not found. docs/ram-probe.md says how to install it")
        version = subprocess.run([openocd, "--version"], capture_output=True, text=True, stdin=subprocess.DEVNULL)
        found = re.search(r"Open On-Chip Debugger v?(\d+)\.(\d+)", version.stdout + version.stderr)
        if not found or (int(found[1]), int(found[2])) < (0, 12):
            raise Stop("OpenOCD 0.12 or newer is needed")
        with socket.socket() as free:
            free.bind(("127.0.0.1", 0))
            port = free.getsockname()[1]
        self.socket, self.log = None, tempfile.TemporaryFile()
        # Not in our process group, so that Ctrl-C still lets us reset the MCU.
        self.process = subprocess.Popen(command_line(openocd, reset, port), stdin=subprocess.DEVNULL,
                                        stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        end = time.monotonic() + 15
        while self.socket is None:
            if self.process.poll() is not None or time.monotonic() > end:
                messages = self.messages()
                self.close()
                raise Stop("OpenOCD could not connect. Check the wires, that the gimbal has power, and that no "
                           "other program uses the ST-Link.\n" + messages)
            try:
                self.socket = socket.create_connection(("127.0.0.1", port), 1)
            except OSError:
                time.sleep(0.1)
        self.socket.settimeout(15)

    def messages(self):
        self.log.seek(0)
        return self.log.read().decode(errors="replace")[-1500:]

    def send(self, command):
        try:
            self.socket.sendall(checked(command).encode() + b"\x1a")
            answer = b""
            while not answer.endswith(b"\x1a"):
                part = self.socket.recv(65536)
                if not part:
                    raise OSError("closed")
                answer += part
        except OSError as error:
            raise Stop(f"The connection to OpenOCD was lost ({error})")
        return answer[:-1].decode(errors="replace")

    def read(self, address, size=4):
        data = b""
        while len(data) < size:
            words = min(CHUNK, (size - len(data)) // 4)
            for attempt in range(4):        # a read changes nothing, so it may be repeated
                answer = self.send(f"read_memory 0x{address + len(data):08x} 32 {words}").split()
                good = len(answer) == words and re.fullmatch("(?:0x[0-9a-fA-F]{1,8} )+", " ".join(answer) + " ")
                if good:
                    break
                time.sleep(0.05)
            if not good:
                raise Stop(f"The connection to the MCU was lost: a read failed, {words} words at "
                           f"{address + len(data):#x}: {' '.join(answer)[:200]}\n" + self.messages()[-700:])
            if attempt:
                print(f"(The read at {address + len(data):#x} worked at try {attempt + 1})")
            data += struct.pack(f"<{words}I", *(int(w, 16) for w in answer))
        return data

    def word(self, address):
        return struct.unpack("<I", self.read(address))[0]

    def close(self):
        if self.socket:
            try:
                self.send("shutdown")
            except Stop:
                pass
            self.socket.close()
        try:
            self.process.wait(3)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(3)
        self.log.close()


def identify(link, running=True):
    cpu, chip, options = link.word(CPUID), link.word(CHIP_ID), link.word(OPTIONS)
    model, kilobytes = (chip >> 8 & 0xFF) << 4 | chip >> 20 & 15, (chip >> 16 & 15) * 64
    if cpu >> 24 != 0x41 or cpu >> 4 & 0xFFF != 0xC24 or model != 0x45A or kilobytes != 512:
        raise Stop(f"This is not the A8's MCU: CPU {cpu:#x}, chip {chip:#x}. Nothing was written")
    if options & 1 << 31 or options & 2:
        raise Stop("Read protection is on. Stop here. NEVER remove it: that erases the whole chip. Nothing was written")
    if options == 0 or options & 1:
        raise Stop(f"The option status is not valid ({options:#x}). Nothing was written")
    if running and not options & 4:
        raise Stop("The option bytes start the watchdog by hardware. It would reset the MCU during the test, and "
                   "SIYI's motor code would start. Nothing was written")


def check_wire(options):
    """Raises unless a pulse on the reset wire restarts the MCU. Halts nothing: without the wire, a halt would
    freeze SIYI's motor code with the motors driven."""
    link = Link(options.openocd, PULSE)
    try:
        link.send(PULSE_STEPS[0])
        identify(link, running=False)
        link.word(DHCSR)
        before = link.word(DHCSR)
        link.send(PULSE_STEPS[1])
        time.sleep(0.05)
        link.send(PULSE_STEPS[2])
        after = link.word(DHCSR)
    finally:
        link.close()
    if before >> 25 & 1 or not after >> 25 & 1:
        raise Stop(NO_WIRE)
    print("The reset wire works: the MCU restarted")


def halt_at_reset(link, message):
    """The core stands before the first instruction of any firmware, or this raises.

    Without the reset wire, OpenOCD arms the core's reset catch and asks for a system reset (hl_assert_reset in
    its hla_target.c). It sends no halt, so a core that misses the catch runs on.
    """
    answer = link.send("reset halt")
    try:
        halted = link.word(DHCSR) >> 17 & 1
        pc = re.search(r"0x([0-9a-fA-F]{8})\s*$", link.send("reg pc"))
        first = link.word(FLASH + 4) & ~1
        untouched = link.word(APB1_CLOCKS) == 0 and link.word(APB2_CLOCKS) == 0
    except Stop as error:
        raise Stop(f"{message}\n({error}. {answer.strip()[:200]})")
    if not halted or not pc or int(pc[1], 16) != first or not untouched:
        raise Stop(message)


def load(link, image):
    for command in load_commands(image):
        link.send(command)
    if link.read(RAM, len(image)) != image:
        raise Stop("The program in RAM differs from the file. It was not started")


def show_causes(link, when):
    value = link.word(RESET_CAUSES)
    print(f"Causes of resets {when}: {', '.join(n for bit, n in CAUSES.items() if value >> bit & 1) or 'none'} ({value:#010x})")


def decode(raw):
    if len(raw) != BLOCK_SIZE:
        raise Stop("The result has the wrong size")
    result = dict(zip(NAMES, HEAD.unpack_from(raw)))
    words = struct.unpack(f"<{BLOCK_SIZE // 4}I", raw)
    check = words[0]
    for word in words[5:-1]:
        check = (check << 5 | check >> 27) & 0xFFFFFFFF ^ word
    if (result["magic"], result["version"], result["bytes"]) != (MAGIC, VERSION, BLOCK_SIZE) or check != words[-1]:
        raise Stop("The result is damaged: its checksum is wrong")
    at = HEAD.size
    result["encoder_registers"] = {j: list(raw[at + 32 * i:at + 32 * i + 32]) for i, j in enumerate(JOINTS)}
    result["sample"] = []
    for i in range(min(result["samples"], SAMPLES)):
        v = SAMPLE.unpack_from(raw, at + 96 + i * SAMPLE.size)
        result["sample"].append(dict(time_us=v[0], encoder=v[1:4], flags=v[4], temperature_degc=round(v[5] / 132.48 + 25, 2),
                                     accel_g=[round(x / 4096, 4) for x in v[6:9]], gyro_dps=[round(x / 65.536, 3) for x in v[9:12]],
                                     supply_v=round(v[12] * 3.3 / 4096 * 11, 2)))
    return result


def judge(result):
    """Rows of (name, value, good, what is expected)."""
    samples, rows = result["sample"], []
    fresh = [s for s in samples if s["flags"] & 16]

    def row(name, value, good, expected):
        rows.append((name, value, bool(good), expected))
    row("program", f"{len(samples)} samples", result["state"] == DONE and len(samples) == SAMPLES,
        f"{SAMPLES} samples")
    row("crystal", f"{result['core_hz'] // 1000000} MHz", result["core_hz"] == 144000000, "144 MHz")
    row("sensor bus", f"{result['frames']} of {result['rounds_started']} reads good", result["frames"] == result["rounds_started"] > 0,
        f"all. {result['timeouts']} hung, {result['rejected']} refused")
    for i, joint in enumerate(JOINTS):
        counts = [s["encoder"][i] for s in fresh if s["flags"] & 1 << i]
        # The shortest arc that holds all readings, as the count wraps at 4096.
        moved = min((max((c - start) % 4096 for c in counts) for start in counts), default=0)
        row(f"{joint} encoder", f"{counts[-1]} counts, moved {moved}" if counts else "no reading",
            counts and len(counts) == len(fresh), "0 to 4095")
        answers = result["registers_complete"] and result["same_" + joint] == 0xFFFFFFFF
        answers = answers and len(set(result["encoder_registers"][joint])) > 1
        row(f"{joint} registers", "read" if answers else "no answer", answers, "two equal reads")
    row("motion sensor", f"identity {result['imu_id']:#x}", result["imu_id"] == 0x3D and result["imu_ok"], "0x3d, set up")
    good = [s for s in fresh if s["flags"] & 8]

    def mean(key, axis=None):
        return statistics.fmean(s[key] if axis is None else s[key][axis] for s in good)
    row("motion readings", f"{len(good)} of {len(fresh)} valid", good and len(good) == len(fresh), "all")
    if good:
        accel, gyro = [mean("accel_g", i) for i in range(3)], [mean("gyro_dps", i) for i in range(3)]
        size = sum(a * a for a in accel) ** 0.5
        row("acceleration", "{:.3f} {:.3f} {:.3f}, total {:.3f} g".format(*accel, size), 0.9 < size < 1.1, "total 0.9 to 1.1 g at rest")
        row("rotation", "{:.2f} {:.2f} {:.2f} deg/s".format(*gyro), max(map(abs, gyro)) < 5, "under 5 deg/s at rest")
        row("its temperature", f"{mean('temperature_degc'):.1f} degC", -10 < mean("temperature_degc") < 70, "-10 to 70 degC")
    volts = [s["supply_v"] for s in samples if s["flags"] & 32]
    row("supply", f"{statistics.median(volts):.1f} V" if volts else "no reading", volts and 10 < statistics.median(volts) < 27,
        "10 to 27 V, as your supply shows")
    return rows


def show(rows):
    print(f"\n{'':8}{'What':18}{'Measured':42}Expected")
    for name, value, good, expected in rows:
        print(f"{'ok' if good else 'PROBLEM':8}{name:18}{value:42}{expected}")
    bad = sum(not good for _, _, good, _ in rows)
    print(f"\n{bad} problems" if bad else "\nAll checks passed")
    return bad == 0


def wait_for_result(link, seconds=25):
    begin = changed = time.monotonic()
    last = None
    while True:
        head = dict(zip(NAMES, HEAD.unpack(link.read(BLOCK, HEAD.size))))
        now = time.monotonic()
        if (head["magic"], head["version"]) != (MAGIC, VERSION):
            raise Stop("The test program vanished from RAM. The MCU was probably reset and SIYI's firmware runs")
        if head["state"] == DONE:
            return
        if head["state"] == LOADED and now - begin > 2:
            raise Stop("The test program did not start")
        if (head["state"], head["heartbeat"]) != last:
            last, changed = (head["state"], head["heartbeat"]), now
        if now - changed > 5 or now - begin > seconds:
            raise Stop(f"The test program stopped in state {head['state']} after {head['samples']} samples")
        print(f"\r{head['samples']:3} of {SAMPLES} samples", end="", flush=True)
        time.sleep(0.25)


def save(path, result, rows):
    checks = [dict(name=n, value=v, good=g, expected=e) for n, v, g, e in rows]
    with open(os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600), "w") as file:
        json.dump(dict(private="Do not publish. Holds this unit's encoder zeros", checks=checks, **result), file, indent=1)
    print(f"Saved {path}. Do not publish it: it holds this unit's encoder zeros")


def run(options, image):
    path = Path(options.out or time.strftime("ram-probe-PRIVATE-%Y%m%d-%H%M%S.json"))
    if "PRIVATE" not in path.name or path.exists():
        raise Stop("--out needs a new file with PRIVATE in its name")
    wire = not options.no_reset_wire
    if wire:
        check_wire(options)
    link, held, lost = Link(options.openocd, RESET_WIRE if wire else NO_RESET), False, True
    try:
        if not wire:
            identify(link)      # before the MCU is disturbed
        held = True
        halt_at_reset(link, NO_WIRE if wire else NO_CATCH)
        identify(link)
        load(link, image)
        show_causes(link, "before the start")
        link.send(f"resume 0x{entry(image):08x}")
        try:
            wait_for_result(link)
        except Stop:
            show_causes(link, "after the failure")
            raise
        result = decode(link.read(BLOCK, BLOCK_SIZE))
        lost = False
        rows = judge(result)
        good = show(rows)
        save(path, result, rows)
        return 0 if good else 1
    finally:
        try:
            if held:
                print("\nResetting the MCU. SIYI's firmware starts and THE MOTORS COME ON")
                link.send("reset run")
                if link.word(DHCSR) >> 17 & 1:
                    raise Stop("it is still halted")
        except Stop as error:
            print(f"The reset failed ({error}). Cut the gimbal's power. That brings SIYI's firmware back")
        finally:
            link.close()
            if lost:
                print("No result was saved")


def ranges(first, second, base=FLASH):
    """Where two equally long images differ, as (start, last) addresses. Gaps under 16 bytes are joined."""
    found = []
    for i, (a, b) in enumerate(zip(first, second)):
        if a != b:
            if found and base + i - found[-1][1] <= 16:
                found[-1][1] = base + i
            else:
                found.append([base + i, base + i])
    return [tuple(r) for r in found]


def compare(options, backup):
    link = Link(options.openocd, NO_RESET)
    try:
        identify(link, running=False)
        print("Reading 512 KiB")
        flash = link.read(FLASH, FLASH_SIZE)
    finally:
        link.close()
    different = ranges(flash, backup)
    for start, last in different:
        print(f"differs {start:#010x} to {last:#010x}")
    print("The flash differs from the backup" if different else "The flash matches the backup")
    return 1 if different else 0


def check(openocd, image):
    def line(reset):
        return " ".join(f"'{p}'" if " " in p else p for p in command_line(openocd, reset, 6666))
    print("Dry run. Nothing is opened. The port 6666 stands for a free one.\n\ncompare:\n  " + line(NO_RESET))
    for address in (CPUID, CHIP_ID, OPTIONS):
        print(f"  read_memory 0x{address:08x} 32 1")
    print(f"  read_memory 0x{FLASH:08x} 32 {CHUNK}    and so on to 0x{FLASH + FLASH_SIZE:08x}\n  shutdown\n\nwire, and the start of run:\n  {line(PULSE)}\n  {PULSE_STEPS[0]}")
    for address in (CPUID, CHIP_ID, OPTIONS, DHCSR, DHCSR):
        print(f"  read_memory 0x{address:08x} 32 1")
    print(f"  {PULSE_STEPS[1]}\n  {PULSE_STEPS[2]}\n  read_memory 0x{DHCSR:08x} 32 1\n  shutdown\n\n"
          f"run --no-reset-wire skips that, and has '{NO_RESET}' in the next line.\n\nrun:\n  {line(RESET_WIRE)}")
    print(f"  reset halt\n  read_memory 0x{DHCSR:08x} 32 1\n  reg pc")
    for address in (FLASH + 4, APB1_CLOCKS, APB2_CLOCKS, CPUID, CHIP_ID, OPTIONS):
        print(f"  read_memory 0x{address:08x} 32 1")
    for command in load_commands(image):
        print(f"  {command[:70]} ...    {command.count(' ') - 2} words of the program")
    print(f"  read_memory 0x{RAM:08x} 32 {CHUNK}    and so on, {len(image)} bytes\n  read_memory 0x{RESET_CAUSES:08x} 32 1\n  resume 0x{entry(image):08x}")
    print(f"  read_memory 0x{BLOCK:08x} 32 {len(NAMES)}    until the program has ended")
    print(f"  read_memory 0x{BLOCK:08x} 32 {CHUNK}    and so on, {BLOCK_SIZE} bytes\n  reset run\n"
          f"  read_memory 0x{DHCSR:08x} 32 1\n  shutdown")
    return 0


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", choices=("check", "compare", "wire", "run"))
    parser.add_argument("backup", nargs="?", help="for compare: the 512 KiB flash backup of this unit")
    parser.add_argument("--connect", action="store_true", help="really use the ST-Link")
    parser.add_argument("--no-reset-wire", action="store_true", help="for run: restart the MCU by command instead")
    parser.add_argument("--image", default=IMAGE, help="the program, ram_probe.bin")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--out", help="result file, with PRIVATE in its name")
    options = parser.parse_args(arguments)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        if (options.action == "compare") != (options.backup is not None):
            raise Stop("compare needs the backup file, the other actions take none")
        if options.action == "compare":
            try:
                backup = Path(options.backup).read_bytes()
            except OSError as error:
                raise Stop(f"The backup cannot be read: {error}")
            if len(backup) != FLASH_SIZE:
                raise Stop("The backup must have 524288 bytes")
            if options.connect:
                return compare(options, backup)
        if options.action == "wire" and options.connect:
            check_wire(options)
            return 0
        image = read_image(options.image)
        if options.action == "run" and options.connect:
            return run(options, image)
        return check(options.openocd, image)
    except Stop as error:
        print(f"STOPPED: {error}")
        return 2
    except KeyboardInterrupt:
        print("STOPPED by you")
        return 2


if __name__ == "__main__":
    sys.exit(main())
