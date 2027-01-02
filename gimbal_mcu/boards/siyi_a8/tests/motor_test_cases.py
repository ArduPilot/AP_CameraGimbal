"""The first motor test in the emulator, through its own USB tool. Cases of usb_suite.py."""
import json
import math
import os
import struct
import tempfile

from machine import APP, COMPARES
from suite import need, undefined
import suite
import a8_loader_protocol as proto
import a8_motor_test as tool
import a8_update as up

us = None  # usb_suite, which imports this module
V118, V9 = 1331, 600 * 2 / 1200  # the supply reading at 11.8 V
NUDGE = {axis: struct.pack("<BBHH", tool.NUDGE, i, 1000, 128) for i, axis in enumerate(tool.AXES)}


class Rotor:
    """Three motors that slowly follow their field. Watches every sample of the outputs."""

    def __init__(self, m, supply=11.8):
        self.m, self.supply = m, supply
        self.position, self.seen, self.push = [float(x) for x in m.encoders], [], None
        m.sense = self.sense

    def voltages(self):
        """alpha, beta of each axis in volts, from the compares alone."""
        c = [self.m.r32(a) & 0xFFFF for a in COMPARES]
        out = []
        for i in (0, 3, 6):
            a, b, d = ((600 - x) / 1200 * self.supply for x in c[i:i + 3])
            out.append(((a - (b + d) / 2) * 2 / 3, (b - d) / math.sqrt(3)))
        return out

    def sense(self, m):
        mode, level = m.pin("A", 9)
        awake = mode == 1 or mode == 3 or mode == 2
        awake = awake and m.r32(0x4001080C) >> 9 & 1
        fields = self.voltages()
        self.seen.append((m.time, bool(awake), tuple(math.hypot(*f) for f in fields), m.motors()))
        for i, (alpha, beta) in enumerate(fields):
            size = math.hypot(alpha, beta)
            if awake and size > 0.02:
                want = -(math.atan2(beta, alpha) - math.pi / 2) * 1024 / (2 * math.pi) - 256
                # the torque axis is the vector turned back by a quarter: count f, and rest at f - 256
                off = (want - self.position[i] + 512) % 1024 - 512
                self.position[i] += max(-4, min(4, off * 0.05)) * min(1, size)
        if self.push:
            self.push(self)
        m.encoders = [round(x) % 4096 for x in self.position]


class Bus:
    """The tool's serial port, straight into the emulated USB device."""

    def __init__(self, m):
        self.m, self.data = m, b""

    def now(self):
        return self.m.time / 1e6

    def sleep(self, seconds):
        self.m.run(seconds)

    def list(self):
        return [up.Port("/emulated", "1-1", *up.USB_ID, "N32G4FR Port")]

    def open(self, _port):
        return self

    def write(self, data):
        self.data += self.m.exchange(data, quiet=4)

    def read(self, timeout):
        if not self.data:
            self.m.run(min(timeout, 0.01))
        data, self.data = self.data, b""
        return data

    def close(self):
        pass


def ready(variant="motortest"):
    m = us.board(variant, loader=True)
    m.adc[2, 13] = V118
    rotor = Rotor(m)
    m.boot(power_loss=True)
    need(m.run(0.7) is None, f"reset {m.reset_cause}")
    m.host.enumerate()
    us.ask(m, us.IDENTIFY)
    need(m.run(5.2) is None, f"reset {m.reset_cause}")
    need(all(not awake and motors == "released" for _, awake, _, motors in rotor.seen), "pins moved without a request")
    return m, rotor


def use(m, *arguments):
    """Runs the tool. Its exit status, text and file."""
    lines = []
    out = os.path.join(tempfile.mkdtemp(), "out.json")
    args = tool.parser().parse_args([*arguments, *([] if arguments[0] == "stop" else ["--out", out])])
    status = tool.run(args, Bus(m), up.Console(out=lines.append))
    saved = json.load(open(out)) if os.path.exists(out) else None
    return status, "\n".join(map(str, lines)), saved


def check_outputs(rotor, chosen, limit):
    """Only the chosen axis ever has a voltage, never too much, and PA9 waits for equal phases."""
    risen = None
    for now, awake, volts, motors in rotor.seen:
        for i, size in enumerate(volts):
            need(size <= (limit + 0.02 if i == chosen else 0), f"{tool.AXES[i]} has {size:.3f} V at {now}")
        need(awake or max(volts) == 0, "a voltage while PA9 is low")
        need(not awake or motors in ("off", "driven"), "awake with open phases")
        if awake and risen is None:
            risen = now
            before = [motors for at, _, _, motors in rotor.seen if now - 40000 <= at < now]
            need(before and set(before) == {"off"}, "the phases were not equal before PA9 went high")
        need(not awake or now - risen <= 2e6, "awake for more than 2 s")
    need(risen is not None and not rotor.seen[-1][1] and rotor.seen[-1][3] == "off", "not off at the end")
    return max(max(v) for _, _, v, _ in rotor.seen)


def runs():
    m, rotor = ready()

    def wake(x):
        rotor.seen.clear()
        status, text, saved = use(x, "wake")
        need(status == up.OK and "COMPLETE" in text and len(saved["samples"]) > 50, text)
        need({s["stage"] for s in saved["samples"]} >= {"idle", "measure", "equal", "awake", "ended"}, "stages")
        check_outputs(rotor, None, 0)

    def nudge(i, volts):
        def run(x):
            rotor.seen.clear()
            status, text, _ = use(x, "nudge", tool.AXES[i], "--volts", str(volts))
            need(status == up.OK and "rose, as expected" in text, text)
            most = check_outputs(rotor, i, volts)
            need(most > volts - 0.05, f"only {most:.3f} of {volts} V")
        return run

    def refusals(x):
        for payload, answer in ((struct.pack("<BBHH", tool.NUDGE, 0, 4001, 128), 3), (struct.pack("<BBHH", tool.NUDGE, 3, 300, 128), 2),
                                (struct.pack("<BBHH", tool.NUDGE, 0, 300, 129), 2), (struct.pack("<BBHH", tool.WAKE, 0, 300, 0), 2)):
            need(send(x, payload)["answer"] == answer, f"{payload.hex()} not refused")
        x.run(0.5)
        need(x.motors() == "released", "moved after a refusal")
        need(send(x, NUDGE["yaw"])["answer"] == 0 and send(x, NUDGE["yaw"])["answer"] == 1, "two at once")
    return us.forked(m, [("wake", wake), *((f"{a} {v}", nudge(i, v)) for i, a in enumerate(tool.AXES) for v in (0.3, 2.0)),
                         ("refusals", refusals)])


def send(m, payload):
    found = [p for c, p in us.replies(us.ask(m, tool.COMMAND, payload)) if c == tool.COMMAND]
    need(len(found) == 1 and len(found[0]) == tool.REPORT.size, f"reply {found}")
    return tool.decode(found[0])


def stops():
    m, rotor = ready()

    def injected(reason, change, before=None, axis="yaw", at=0.9, within=0.02, stopped_ms=None, trip=0):
        def run(x):
            if before:
                before(x)
            rotor.seen.clear()
            started = send(x, NUDGE[axis])
            need(started["answer"] == 0, started)
            alive = struct.pack("<BH", tool.KEEP_ALIVE, started["id"])
            began = x.time
            while x.time < began + at * 1e6:
                x.run(0.02)
                live = send(x, alive)
            if before is None:
                need(live["stage"] == "awake" and x.motors() == "driven", f"not driven: {live}")
            changed = x.time
            if change:
                change(x)
            while x.time < changed + within * 1e6:
                x.run(0.005)
                if reason != 4:
                    send(x, alive)
            x.sense, kept = rotor.sense, rotor.seen[-1]
            need(x.reset_cause is None, f"reset {x.reset_cause}")
            need(not kept[1] and kept[3] in ("off", "released") and max(kept[2]) == 0, f"still on: {kept}")
            after = send(x, alive)
            need(after["stage"] == "ended" and after["reasons"] & reason, f"reason {after['reasons']:#x}, trips {after['drive_trips']:#x}")
            need(not trip or after["drive_trips"] & trip, f"trips {after['drive_trips']:#x}")
            x.run(0.4)
            need(all(not s[1] for s in rotor.seen if s[0] > changed + within * 1e6), "came back without a request")
        return run

    def no_encoders(x):
        rotor.push = lambda r: None
        original = rotor.sense

        def sense(y):
            original(y)
            y.encoders = None
        x.sense = sense

    cases = [
        ("usb stop", injected(2, lambda x: send(x, bytes([tool.STOP])), within=0.005)),
        ("usb stop before PA9", injected(2, lambda x: send(x, bytes([tool.STOP])), before=lambda x: None, at=0.33)),
        ("silent host", injected(4, None, within=0.32)),
        ("encoders lost", injected(512 | 1024, no_encoders, within=0.05)),
    ]
    return us.forked(m, cases)


def each_current():
    """Every one of the nine inputs is reported, and none stops the test."""
    m, rotor = ready()
    channels = [(1, 6), (1, 7), (1, 8), (1, 9), (1, 1), (2, 1), (2, 2), (1, 3), (2, 4)]  # adc.cpp
    send(m, NUDGE["yaw"])

    def one(key):
        def run(x):
            x.adc[key] = 2048 - 110
            for _ in range(12):
                x.run(0.05)
                report = send(x, struct.pack("<BH", tool.KEEP_ALIVE, 1))
            # the rest values were learned with this input at its first value
            need(report["reasons"] in (0, 1), report)
            changed = [i for i, peak in enumerate(report["current_peak"]) if peak > 100]
            need(len(changed) == 1, report)
            os.write(write, bytes(changed))
        return run
    for _ in range(10):
        m.run(0.05)
        send(m, struct.pack("<BH", tool.KEEP_ALIVE, 1))
    read, write = os.pipe()
    us.forked(m, [(str(k), one(k)) for k in channels])
    found = os.read(read, 100)
    need(sorted(found) == list(range(9)), f"reported {sorted(found)}")


def boot_and_crash():
    """Every compare that is ever written while the motor should be off is an equal one."""
    m, rotor = ready()
    need(m.compare_log and all(value == 600 for _, _, value, *_ in map(tuple, m.compare_log)), f"{m.compare_log[:3]}")

    def crash(how):
        def run(x):
            started = send(x, NUDGE["pitch"])
            for _ in range(18):
                x.run(0.05)
                send(x, struct.pack("<BH", tool.KEEP_ALIVE, started["id"]))
            need(x.motors() == "driven", "not driven")
            how(x)
            x.run(0.3)
            need(x.reset_cause is not None, "no reset")
            need([x.r32(a) & 0xFFFF for a in COMPARES] == [600] * 9, "unequal at the reset")
            need(not x.r32(0x4001080C) >> 9 & 1, "PA9 high at the reset")
            rotor.seen.clear()
            x.boot()
            need(x.run(1.2) is None, f"reset {x.reset_cause}")
            need(x.motors() == "released" and x.pin("A", 9)[0] == 4, "pins after the reset")
            need(rotor.seen and all(not s[1] and s[3] == "released" for s in rotor.seen), "not off after the reset")
        return run
    return us.forked(m, [("undefined instruction", crash(undefined)), ("hang", crash(suite.hang)),
                         ("exception", crash(lambda x: x.raise_exception(5)))])


def not_in_the_default_image():
    """The locked image has no motor test, and the tool refuses it and stock."""
    app, names = suite.files("locked")
    need(not [n for n in names if "Motor_Test" in n or "motor_write" in n], "motor code in the locked image")
    block = up.BLOCK.unpack_from(app, app.index(up.BLOCK_MAGIC))
    need(block[2:4] == (up.KINDS["diagnostic"], 0), block)
    m = us.connected("locked")
    status, text, _ = use(m, "nudge", "yaw")
    need(status == up.REFUSED and "not the motor-test image" in text, text)
    need(us.replies(us.ask(m, tool.COMMAND, NUDGE["yaw"])) == [(tool.COMMAND, b"\xee\0")], "request not refused")
    m.run(0.5)
    need(m.motors() == "released", m.motors())
    for version in ("stock",):
        unit = us.sim.Unit()
        bus = us.sim.Bus(unit)
        lines = []
        args = tool.parser().parse_args(["nudge", "yaw", "--out", "/nonexistent/x"])
        need(tool.run(args, bus, up.Console(out=lines.append)) == up.REFUSED and "not the motor-test" in "\n".join(lines), version)


def package():
    """Installs only with its own flag."""
    import a8_package
    app = suite.files("motortest")[0]
    folder = a8_package.make(app, tempfile.mkdtemp())
    for allowed in ([], ["bench"], ["diagnostic"]):
        try:
            up.load_package(folder, allowed)
        except up.Refused as error:
            need("--allow-motor-test" in str(error), error)
        else:
            raise AssertionError(f"accepted with {allowed}")
    need(up.load_package(folder, ["motor-test"]).motors, "motors")
    need(app[0x200:0x202] == proto.MARKER, "the loader would refuse it")


def jogs():
    """Live control: one joint turns far, the others get nothing, and silence or a stop ends it."""
    import a8_jog
    m, rotor = ready()

    def far(x):
        rotor.seen.clear()
        bus, lines, samples = Bus(x), [], []
        updater = a8_jog.open_gimbal(bus, up.Console(out=lines.append))
        at = a8_jog.turn(updater.link, bus, 0, 60, 2.0, 4.0, 90, samples, lines.append)
        need(60 <= at < 66, f"reached {at}, {lines}")
        need(a8_jog.turn(updater.link, bus, 0, -30, 2.0, 4.0, 90, samples, lines.append) <= -30, "did not turn back")
        need(all(s[2][1] == s[2][2] == 0 for s in rotor.seen), "another axis got a voltage")
        need(1.9 < max(s[2][0] for s in rotor.seen) < 2.03, "voltage")
        need(x.motors() == "driven", "not driven")
        x.run(0.35)
        need(x.motors() != "driven" and not rotor.seen[-1][1] and max(rotor.seen[-1][2]) == 0, "on without the computer")

    def halt(x):
        bus = Bus(x)
        updater = a8_jog.open_gimbal(bus, up.Console(out=lambda *_: None))
        for _ in range(40):
            a8_jog.jog(updater.link, [1.0] * 3, [30.0] * 3)
            bus.sleep(0.02)
        need(min(rotor.seen[-1][2]) > 0.95, f"all three are driven: {rotor.seen[-1]}")
        send(x, bytes([tool.STOP]))
        x.run(0.005)
        need(not rotor.seen[-1][1] and max(rotor.seen[-1][2]) == 0, "on after the stop")
    return us.forked(m, [("far", far), ("halt", halt)])


CASES = dict(jogs=jogs, runs=runs, stops=stops, each_current=each_current, boot_and_crash=boot_and_crash,
             default_image=not_in_the_default_image, package=package)
