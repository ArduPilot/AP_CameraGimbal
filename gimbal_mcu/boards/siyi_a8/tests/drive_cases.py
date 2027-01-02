"""What a debugger's fixed demand may do, and what wrong encoder counts may do. suite.py runs these cases."""
import math
import struct

from trials import forked

S = None  # the running suite, set by it
FIXED = 1
DEMAND, EXPIRED, CONTROLLER = 64, 128, 2048  # trip reasons
FAULT = 4


def need(condition, message):
    S.need(condition, message)


def state(m):
    return m.uc.mem_read(m.names["output"] + S.OUTPUT_STATE, 1)[0]


def ready(records=None, **options):
    m = S.machine("unlocked", records=records, **options)
    m.encoders = [round(x) for x in S.whole_path.PLANT_NEUTRAL]  # where the plant's calibration has level
    need(m.boot(power_loss=True) == "application" and m.run(1.3) is None, "no start")
    m.put("motor_bench_permits", 15)
    return m


def ask(m, volts, axis=0, seconds=60):
    """A new request, whatever came before."""
    m.put("motor_bench_request", 0)
    need(m.run(0.002) is None, "reset")
    for i in range(3):
        m.put("motor_bench_demand_v", volts if i == axis else 0.0, i)
    m.put("motor_bench_after", m.get("motor_bench_stops"))
    m.put("motor_bench_deadline", m.get("ticks") + round(seconds * 4000))
    m.put("motor_bench_request", FIXED)
    need(m.run(0.005) is None, "reset")


def refused(m, volts, reason, axis=0):
    ask(m, volts, axis)
    got = m.get("motor_trip_reasons")
    need(m.motors() != "driven" and got & reason, f"{volts} V: {m.motors()}, trips {got:#x}, state {state(m)}")


def granted(m, volts, axis=0):
    ask(m, volts, axis)
    need(m.motors() == "driven", f"{volts} V: {m.motors()}, trips {m.get('motor_trip_reasons'):#x}, state {state(m)}")


def fixed_limits():
    """1 V without calibration and 2 V with it, for 10 s, and nothing while a sensor, the timing or the program is in
    fault. The same for a fault that comes while it drives."""
    def levels(m, most):
        for axis in range(3):
            for sign in (1, -1):
                granted(m, sign * most, axis)
                refused(m, sign * (most + 0.01), DEMAND, axis)
        for value in (float("nan"), float("inf")):
            refused(m, value, DEMAND)

    def no_calibration(m):
        levels(m, 1.0)

    def one_page_missing(m):
        levels(m, 1.0)

    def calibrated(m):
        levels(m, 2.0)

    def time_limit(m):
        granted(m, 1.0)
        began = m.time
        need(m.run(11, until=lambda x: x.get("motor_trip_reasons")) is None and m.motors() != "driven", "no time limit")
        took = (m.time - began) / 1e6
        need(9.9 < took < 10.1 and m.get("motor_trip_reasons") & EXPIRED, f"{took} s")
        refused_at = m.get("fixed_ticks")
        need(refused_at > 39000, "no count")
        m.put("motor_bench_request", 0)
        m.run(0.05)
        granted(m, 1.0)  # a little rest gives a little time
        m.run(0.2, until=lambda x: x.motors() != "driven")
        need(m.motors() != "driven", "a second request starts the time again")
        need(m.run(2) is None, "reset")
        granted(m, 1.0)

    def frozen(x):
        x.imu_raw, x.imu_noise = (0, 4096, 0, 0, 0, 0), False

    def rail(x):
        x.imu_raw = (*x.imu_raw[:4], 32767, x.imu_raw[5])

    def no_encoders(x):
        x.encoders = None

    def control_late(x):
        x.at("integration_tick", S.hang)

    def fault(change):
        """Before the request at every phase of the idle fault's clearing, and during the drive."""
        def run(m):
            good = m.imu_raw, m.imu_noise, m.encoders

            def sense(x):
                change(x)
            granted(m, 1.0)
            m.sense = sense
            need(m.run(0.3, until=lambda x: x.motors() != "driven") is None and m.motors() != "driven", "goes on in the fault")
            for _ in range(27):
                need(m.run(0.055) is None, "reset")
                ask(m, 1.0)
                need(m.motors() != "driven", f"driven in the fault, state {state(m)}")
            m.sense = None
            m.imu_raw, m.imu_noise, m.encoders = good
            m.put("motor_bench_request", 0)
            need(m.run(2.7) is None, "reset")
            granted(m, 1.0)
        return run

    def adc(m):
        granted(m, 1.0)
        m.adc_hang = True
        need(m.run(0.3) is None and m.motors() != "driven", "goes on without supply readings")
        refused(m, 1.0, 16)
    blank = b"\xff" * 8192
    for page in S.trials.share((0, 1, 2)):  # all, joints, IMU
        records = bytearray(S.whole_path.records())
        records[2048 * page:2048 * (page + 1)] = b"\xff" * 2048
        S.each_forked(ready(bytes(records) if page else blank), [(f"page {page} missing", one_page_missing if page else no_calibration)])
    return S.each_forked(ready(S.whole_path.records()), [
        ("levels", calibrated), ("time", time_limit), ("IMU frozen", fault(frozen)), ("gyro at its rail", fault(rail)),
        ("encoders gone", fault(no_encoders)), ("no supply readings", adc)])


def torque_angle(compares, count):
    """Degrees between the field that the phases make and the one for the true count, or None without voltage."""
    a, b, c = (600 - x for x in compares)
    alpha, beta = (2 * a - b - c) / 3, (b - c) / math.sqrt(3)
    if math.hypot(alpha, beta) < 20:
        return None
    rotor = (4095 - count) * 4 % 4096 * 2 * math.pi / 4096
    q = -alpha * math.sin(rotor) + beta * math.cos(rotor)
    d = alpha * math.cos(rotor) + beta * math.sin(rotor)
    return math.degrees(math.atan2(d, q))


PATTERNS = {"seven of eight": lambda i: i % 8 != 0, "every second": lambda i: i % 2 == 1, "one of eight": lambda i: i % 8 == 1,
            "stays": lambda i: True, "bursts of four": lambda i: i % 40 < 4}


def rare(i):
    return i % 40 == 1


def encoder_jumps():
    """A count that no joint can reach never turns the field, and too many of them stop the motor, also with good ones in
    between. Each bit, pattern and axis, with joints at rest and up to 45 rad/s, under a demand of the controller."""
    def trial(axis, bit, speed, wrong, stops_ms):
        def run(m):
            true = float(m.encoders[axis])
            worst, used, samples = [0.0], [], [0]
            volts = [0.5, 0.5, 0.5]
            volts[axis] = 2.0

            def sense(x):
                nonlocal true
                if used and x.motors() == "driven":  # what the last update made of the last sample
                    off = torque_angle([x.r32(a) & 0xFFFF for a in S.COMPARES[3 * axis:3 * axis + 3]], used[-1])
                    worst[0] = max(worst[0], abs(off or 0.0))
                samples[0] += 1
                true += speed * min(samples[0], 400) / 400
                real = int(true) % 4096
                used.append(real)
                i = samples[0] - 600
                x.encoders[axis] = real ^ (1 << bit) if i >= 0 and wrong(i) else real
            S.drive(m, *volts)
            need(m.run(0.05) is None and m.motors() == "driven", f"no drive: {m.motors()}")
            m.sense = sense
            need(m.run(0.149) is None and m.motors() == "driven",
                 f"stopped without a wrong count, trips {m.get('motor_trip_reasons'):#x}")
            began = m.time
            m.run(0.1, until=lambda x: x.motors() != "driven")
            took = (m.time - began) / 1000
            need(worst[0] < 12, f"the field was {worst[0]:.0f} degrees off")
            if stops_ms is None:
                need(m.motors() == "driven", f"stopped after {took:.1f} ms, trips {m.get('motor_trip_reasons'):#x}")
            else:
                need(m.motors() == "off" and took < stops_ms, f"{m.motors()} after {took:.1f} ms")
                need(m.get("motor_trip_reasons") & 8, f"trips {m.get('motor_trip_reasons'):#x}")
                m.run(0.1, until=lambda x: need(x.motors() != "driven", "driven again"))
        return run
    trials = []
    for bit in (5, 8, 9, 10):  # test_drivers.cpp tries all of them with every speed
        for k, (name, wrong) in enumerate(PATTERNS.items()):
            speed = (0, 1.7, -7.3)[(bit + k) % 3]
            trials.append((f"bit {bit}, {name}, {speed} counts", trial(k % 3, bit, speed, wrong, 40)))
    for axis, speed in enumerate((0, 7.3, -7.3)):
        trials.append((f"rare, {speed} counts", trial(axis, 9, speed, rare, None)))
    found = forked(ready(S.whole_path.records()), trials)
    bad = {k: v for k, v in found.items() if v}
    need(not bad, f"{len(bad)} of {len(found)}: {bad}")
    return f"{len(found)} patterns"


def member(path):
    """Where a part of the controller lies in RAM, from the debug information of the image."""
    elf = S.BUILD / (S.PREFIX + "unlocked") / "app.elf"
    text = S.subprocess.run([S.ARM + "objdump", "--dwarf=info", "-C", str(elf)], capture_output=True, text=True, check=True).stdout
    entries, open_at = {}, {}  # offset: (tag, attributes, children)
    for block in S.re.split(r"\n(?= <[0-9a-f]+><[0-9a-f]+>: Abbrev)", text)[1:]:
        depth, at, tag = S.re.match(r" <([0-9a-f]+)><([0-9a-f]+)>: Abbrev Number: \d+(?: \((\w+)\))?", block).groups()
        fields = {k: v.split("): ")[-1].strip() for k, v in S.re.findall(r"DW_AT_(\w+)\s*: (.*)", block)}
        entries[int(at, 16)] = open_at[int(depth)] = tag, fields, []
        if int(depth):
            open_at[int(depth) - 1][2].append(int(at, 16))
    kind = next(at for at, (tag, fields, children) in entries.items()
                if tag == "DW_TAG_class_type" and fields.get("name") == "Pointing" and children)
    address = S.symbols(elf)["pointing_memory"]
    for name in path.split("."):
        found = [entries[c][1] for c in entries[kind][2] if entries[c][0] == "DW_TAG_member" and entries[c][1].get("name") == name]
        need(len(found) == 1, f"no {name} of {path} in the debug information")
        address += int(found[0]["data_member_location"])
        kind = int(found[0]["type"].strip("<>"), 16)
        while entries[kind][0] in ("DW_TAG_typedef", "DW_TAG_const_type"):
            kind = int(entries[kind][1]["type"].strip("<>"), 16)
    return address


def still(neutral=None, **moved):
    """A machine whose joints do not move, so that the motors work as hard as they are asked to."""
    neutral = neutral or S.whole_path.PLANT_NEUTRAL
    m = S.whole_path.board(records=S.calibration(aims=neutral))
    flight = S.whole_path.Flight(m)
    m.sense, m.encoders = None, [round(x) + moved.get(k, 0) for k, x in zip(("yaw", "roll", "pitch"), neutral)]
    return m, flight


def load_kept():
    """How long a motor worked hard is known after a new arm and a saved setting, and ends the drive in time."""
    m, flight = still(yaw=100)
    at = member("controller_.load_.state_.hot_us") + 2 * 4  # yaw

    def hot():
        return m.r32(at) / 1e6

    def drive():
        m.put("motor_bench_request", 2)
        flight.until(lambda: m.motors() == "driven", 1.0, "drive")

    def rest(seconds):
        m.put("motor_bench_request", 0)
        need(m.run(seconds) is None and m.motors() != "driven" and state(m) == S.whole_path.READY, f"state {state(m)}")
    S.whole_path.start(m, flight)
    m.run(0.3)
    before = hot()
    m.run(1.0)
    need(0.99 < hot() - before < 1.01, f"{hot() - before} s of load counted in 1 s")
    m.w32(at, 80000000)
    rest(0.2)
    need(79.7 < hot() < 79.9, f"{hot()} s left of 80 after a rest of 0.2")
    drive()
    need(hot() > 79.0, f"{hot()} s left of 80 after a new arm")
    rest(0.1)
    need(S.whole_path.write_parameter(flight, "yaw_rate_max", 60.0) == (0, 60.0), "not saved")
    need(hot() > 78.0, f"{hot()} s left of 80 after a saved setting")
    need(m.run(1.0) is None and state(m) == S.whole_path.READY, f"state {state(m)}")
    drive()
    m.run(0.6)
    m.w32(at, 86900000)
    began = m.time
    m.run(0.5, until=lambda x: x.motors() != "driven")
    need(m.motors() != "driven" and m.time - began < 200000, f"{m.motors()} with {hot()} s of load")
    need(hot() > 86.9, f"{hot()} s")
    return f"off at {hot():.2f} s"


def acceleration_setting():
    """A lowered acceleration slows the target of a pointing command in the same proportion."""
    moved = {}
    for setting in (75.0, 10.0):
        m, flight = still()
        flight.until(lambda: state(m) == S.whole_path.READY, 2.5, "READY")
        if setting != 75.0:
            reply = S.whole_path.write_parameter(flight, "pitch_accel_max", setting)
            need(reply == (0, setting), f"not saved: {reply}")
        S.whole_path.start(m, flight)
        at = member("stabiliser_.target_pitch_")

        def target():
            return math.degrees(struct.unpack("<f", m.uc.mem_read(at, 4))[0])
        m.run(1.0)
        began = target()
        flight.siyi(0x0E, struct.pack("<2h", 0, -200))
        need(m.run(0.1) is None and m.motors() == "driven", m.motors())
        moved[setting] = began - target()
    for setting, angle in moved.items():
        need(0.7 < angle / (setting * 0.1 ** 2 / 2) < 1.15, f"{setting} deg/s2 moved the target {angle:.3f} deg in 0.1 s")
    return ", ".join(f"{k:.0f} deg/s2: {v:.3f} deg" for k, v in moved.items())


def dead_encoder():
    """A count of 0 or 4095 from power-up on is a dead line, also where the joint could be there. It must not
    arm. The same joint with any other count does. A line that dies later stops the motors."""
    for neutral, dead, count in S.trials.share(((40, 0, 0), (40, 0, 40), (4055, 4095, 4095), (4055, 4095, 4055), (None, None, None))):
        if neutral:
            m, flight = still((3500, neutral, 2900))
            m.encoders[1] = count
            flight.until(lambda: m.next_tick is not None, 1.5, "start")
            flight.answer()
            m.put("motor_bench_permits", 15)
            m.put("motor_bench_request", 2)
            driven = []
            for _ in range(25):
                need(m.run(0.1) is None, "reset")
                driven.append(m.motors() == "driven")
                if driven[-1]:
                    break
            if count == dead:
                status = flight.status(0.6)
                need(not any(driven) and state(m) == S.whole_path.CHECKS, f"armed with a dead line at {dead}, state {state(m)}")
                need(status["uncalibrated"] == 1, f"roll not named: {status}")
            else:
                need(driven[-1], f"{count}: state {state(m)}, faults {S.whole_path.faults(m):#x}")
        else:
            m, flight = still()
            S.whole_path.start(m, flight)
            m.encoders[1] = 0
            m.run(0.05, until=lambda x: x.motors() != "driven")
            need(m.motors() != "driven", "drives on with a line that died")


CASES = {"fixed-limits": fixed_limits, "encoder-jumps": encoder_jumps, "load-kept": load_kept,
         "acceleration-setting": acceleration_setting, "dead-encoder": dead_encoder}
