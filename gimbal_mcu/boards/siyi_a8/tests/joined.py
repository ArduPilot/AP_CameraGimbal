"""The gaps that the second review named: USB traffic during control and saves, interrupts at every
instruction of the stop path, and stops that begin with the controller really driving the motors.

    python3 -B gimbal_mcu/boards/siyi_a8/tests/joined.py [name ...]
"""
import os
import struct
import sys
import traceback

import usb_suite as us
import suite
import whole_path as path
import bus_cases
from machine import COMPARES, SPI
from suite import need
import trials
from trials import different, forked, more_than
from unicorn.arm_const import UC_ARM_REG_PRIMASK
from whole_path import ACTIVE, DISARM, FAULT, PARAM_WRITE, READY, Flight, state

FLIGHT = "-DSIYI_A8_MOTOR_UNLOCK=1 -DSIYI_A8_FLIGHT_RULES=1"
us.suite.VARIANTS = dict(us.suite.VARIANTS, flightrules=FLIGHT)


def spread(m):
    """Largest difference between the phases of one motor, in counts of 1200."""
    c = [m.r32(a) & 0xFFFF for a in COMPARES]
    return max(max(c[i:i + 3]) - min(c[i:i + 3]) for i in (0, 3, 6))


def flying(host=False, moving=True, answer=True):
    """Controller drives under load: the base turns and the gimbal works against it."""
    m = us.board("flightrules", records=path.records())
    m.bench = False
    m.boot(power_loss=True)
    flight = m.flight = Flight(m)
    flight.until(lambda: m.next_tick is not None, 1.5, "start")
    flight.until(lambda: state(m) == READY, 2.5, "READY")
    if answer:
        flight.answer()
    m.put("motor_bench_permits", 15)
    if host:
        m.host.enumerate()
    if not moving:
        return m
    need(m.run(0.35) is None, "reset")
    command(m)
    flight.until(lambda: m.motors() == "driven", 0.9, "drive")
    for _ in range(6):
        command(m)
        m.run(0.15)
    need(state(m) == ACTIVE and m.motors() == "driven" and spread(m) > 20, f"hardly driven: {spread(m)} counts")
    return m


def command(m, tilt=-200):
    m.flight.siyi(0x0E, struct.pack("<2h", 0, tilt))


def usb_during_control():
    """A host that asks without pause changes nothing for the control loop."""
    m = flying(host=True)
    missed, asked, spreads = m.get("overruns"), 0, []
    for i in range(60):
        command(m)
        for request in (us.IDENTIFY, us.STATUS, us.MEASURE):
            us.ask(m, request, quiet=1)
            asked += 1
        need(m.reset_cause is None and m.motors() == "driven" and state(m) == ACTIVE,
             f"{m.motors()}, state {state(m)}, reset {m.reset_cause}")
        spreads.append(spread(m))
    got = us.replies(us.ask(m, us.IDENTIFY))
    need(got and got[0][0] == us.IDENTIFY, f"no answer while driven: {got}")
    need(m.get("overruns") == missed and max(spreads) > 20, "control late")
    need(abs(m.flight.degrees()[1] + 20) < 3, f"pitch {m.flight.degrees()[1]:.1f}")
    suite.clean(m)
    return f"{asked} requests"


def usb_during_saves():
    """Saves and USB requests together: all answered, all values kept over a restart."""
    m = flying(host=True, moving=False)
    values = []
    for i in range(12):
        value = 30.0 + i
        m.flight.private(PARAM_WRITE, path.parameter(i + 1, "pitch_rate_max", value))
        for request in (us.IDENTIFY, us.STATUS) * 2:
            got = us.replies(us.ask(m, request, quiet=2))
            need(got and got[0][0] == request, f"USB answer {got} at save {i}")
        answers = [p for _, c, p in m.flight.read() if c == PARAM_WRITE]
        need(len(answers) == 1, f"save {i}: {answers}")
        values.append(value)
    need(m.flash_log.count("program") >= 9 * 12, f"saves did not reach flash: {m.flash_log.count('program')}")
    need(path.read_parameter(m.flight, "pitch_rate_max") == values[-1], "value lost")
    m.reset()
    m.boot()
    again = Flight(m)
    again.until(lambda: m.next_tick is not None, 1.5, "start")
    m.run(0.3)
    need(path.read_parameter(again, "pitch_rate_max") == values[-1], "value lost over a restart")
    suite.clean(m)
    return f"{len(values)} saves"


def stop_path_at_every_instruction():
    """A motor update, or the tick, at any instruction of the way from DISARM to the switched-off drives
    neither loses the stop nor drives after it. They take turns, and the stop's own code gets both."""
    m = flying()
    m.chunk = 100

    def disarm(x):
        x.flight.private(DISARM, struct.pack("<2I", 7, x.flight.boot_id))
    places = bus_cases.code_of(("control_disarm", "integration_tick", "motor_demand", "motor_off", "motor_tick",
                                "motor_commit", "motor_stop"), "flightrules")

    def strike(place, update):
        def run(x):
            hit = []

            def now(y):
                if hit and hit[-1] is None or y.r32(y.names["retained"] + 4 * LATCH_WORD) != LATCH_KEY and place not in EARLY:
                    return
                if not hit:
                    hit.append(y.get("accepted"))
                if update and y.get("accepted") == hit[0] and not any(s[0] == SPI for s in y.stack) and len(hit) < 400:
                    hit.append(1)
                    y.time += 2       # wait here until one motor update has run
                    y.uc.emu_stop()
                    return
                hit.append(None)
                if not update:
                    y.next_tick = y.time
                    if not y.uc.reg_read(UC_ARM_REG_PRIMASK) & 1:
                        y.uc.emu_stop()
            disarm(x)
            x.at(place, now)
            began, on = x.time, []
            x.run(0.003, until=lambda y: on.append(y.time) if y.motors() == "driven" else None)
            need(x.reset_cause is None, f"reset {x.reset_cause}")
            need(x.motors() == "off" and on and on[-1] - began < 1500, f"{x.motors()}, {on[-1] - began} us after the disarm")
            x.run(0.004, until=lambda y: need(y.motors() != "driven", "driven again"))
            return (f"HIT {int(bool(hit))} {on[-1] - began:.0f}")
        return run
    EARLY = set(bus_cases.code_of(("control_disarm",), "flightrules"))
    STOP = EARLY | set(bus_cases.code_of(("motor_off", "motor_stop"), "flightrules"))
    found = forked(m, [((hex(p), u), strike(p, u)) for i, p in enumerate(places) for u in (False, True) if p in STOP or u == i % 2])
    bad = {k: v for k, v in found.items() if not v.startswith("HIT")}
    need(not bad, f"{len(bad)} of {len(found)}: {next(iter(bad.items()), None)}")
    reached = [v for v in found.values() if v.startswith("HIT 1")]
    worst = max(float(v.split()[2]) for v in found.values())
    more_than(300, len(reached), "instants")
    return f"{len(reached)} instants, off at most {worst:.0f} us after the last byte of DISARM"


def stops_from_real_drive():
    """Each failure begins with the controller driving, and ends with the motors off in time."""
    m = flying()

    def until_off(x, limit_ms):
        need(x.motors() == "driven" and spread(x) > 20, "not driven before the fault")
        began = x.time
        x.run(0.6, until=lambda y: y.motors() != "driven")
        need(x.motors() != "driven" and x.time - began < limit_ms * 1000, f"{x.motors()} after {(x.time - began) / 1000:.1f} ms")
        return (x.time - began) / 1000

    def stays_off(x):
        x.run(0.3, until=lambda y: need(y.reset_cause or y.motors() != "driven", "driven again"))

    def hard(x):
        x.at("uarts_poll", suite.wild_read)
        until_off(x, 1)
        suite.faulted(x, 3)

    def watchdog(x):
        suite.hang(x)
        x.uc.reg_write(UC_ARM_REG_PRIMASK, 1)
        need(x.motors() == "driven" and spread(x) > 20, "not driven before the fault")
        began = x.time
        need(x.run(3) == "watchdog", f"reset {x.reset_cause}")
        need(x.time - began < 130000, f"{(x.time - began) / 1000:.0f} ms")
        x.boot()
        need(x.motors() == "released", "pins on after the reset")
        need(x.run(0.5) is None and x.motors() == "released", "driven without a command")

    def sensor(change, limit_ms):
        def run(x):
            plain = x.sense

            def sense(y):
                plain(y)
                change(y)
            x.sense = sense
            need(x.motors() == "driven" and spread(x) > 20, "not driven before the fault")
            x.flight.until(lambda: state(x) == FAULT and x.motors() != "driven", limit_ms / 1000, "off and in fault")
            stays_off(x)
            need(x.reset_cause is None and state(x) == FAULT, f"reset {x.reset_cause}, state {state(x)}")
        return run

    def no_encoders(y):
        y.encoders = None

    def frozen(y):
        y.imu_raw, y.imu_noise = (0, 4096, 0, 0, 0, 0), False

    def rail(y):
        y.imu_raw = (*y.imu_raw[:4], 32767, y.imu_raw[5])

    def railed(x):
        """In flight this makes only the horizon doubtful. A dropped camera would be worse."""
        sense = x.sense
        x.sense = lambda y: (sense(y), rail(y))
        status = x.flight.status(0.27)
        need(status["health"] == 2 and status["horizon"] & 1 and status["faults"] == 1 << 7, f"not reported in time: {status}")  # AXIS_INVALID
        x.run(0.6, until=lambda y: need(y.motors() != "released", "released for a gyro at its rail"))  # 0 V for 2 ms at the change
        need(x.motors() == "driven", f"{x.motors()} for a gyro at its rail")
        status = x.flight.status()
        need(x.reset_cause is None and status["health"] == 2 and status["horizon"] & 1, f"not reported: {status}")
        x.sense = sense
        x.run(3.0, until=lambda y: need(y.motors() == "driven", f"{y.motors()} after the rail"))
        status = x.flight.status()
        need(x.reset_cause is None and status["horizon"] == 0, f"still doubtful: {status}")

    return suite.each_forked(m, [
        ("hard fault", hard), ("watchdog", watchdog), ("encoders gone", sensor(no_encoders, 10)),
        ("IMU frozen", sensor(frozen, 60)), ("gyro at its rail", railed)])


# "Motors off" lasts until the power is cycled

LATCHED = 2  # bit in the flags of 6B/64


def mavlink(m, message, extra, payload):
    """From the autopilot, system 1."""
    m.flight.sequence += 1
    body = bytes((len(payload), 0, 0, m.flight.sequence & 0xFF, 1, 1)) + message.to_bytes(3, "little") + payload
    crc = 0xFFFF
    for byte in body + bytes((extra,)):
        byte ^= crc & 0xFF
        byte = (byte ^ byte << 4) & 0xFF
        crc = crc >> 8 ^ byte << 8 ^ byte << 3 ^ byte >> 4
    m.receive(path.EXTERNAL, b"\xfd" + body + struct.pack("<H", crc & 0xFFFF))


def by_mavlink(m, i):
    if i % 50 == 0:
        mavlink(m, 0, 50, bytes((0, 0, 0, 0, 2, 3, 0, 4, 3)))
        m.run(0.003)
    mavlink(m, 284, 99, struct.pack("<7fH2B", 1, 0, 0, 0, *[float("nan")] * 3, 0, 1, 0))


def by_siyi(m, i):
    command(m, -200 - i % 7)


def by_camera(m, i):
    m.flight.private(0x16, path.siyi_frame(1, m.flight.sequence & 0xFFFF, 0x0E, struct.pack("<2h", 0, -200 - i % 7)))


def stream(m, send, seconds, moves=False):
    """50 requests per second. Nothing may be driven unless moves is set, and then it must be."""
    seen, began = [], m.time
    for i in range(int(seconds * 50)):
        send(m, i)
        m.run(0.02, until=lambda y: seen.append((y.time - began) / 1e6) if y.motors() == "driven" else None)
        need(m.reset_cause is None, f"reset {m.reset_cause}")
        if seen and not moves:
            need(False, f"motors driven again {seen[0]:.2f} s after the stream began, state {state(m)}")
        if seen:
            return seen[0]
    need(not moves, f"{send.__name__} never starts the motors, state {state(m)}")


def disarm(m):
    m.flight.read()
    m.flight.private(DISARM, struct.pack("<2I", 7, m.flight.boot_id))
    m.flight.until(lambda: m.motors() != "driven", 0.01, "off")
    m.run(0.01)
    got = [p for _, c, p in m.flight.read() if c == DISARM]
    need(len(got) == 1 and got[0][8] == 0, f"disarm not confirmed: {got}")


def again(m, power_loss=False):
    """A new start, up to READY with an answering camera."""
    m.reset_cause = m.reset_cause or "software"
    if power_loss:
        m.boot(power_loss=True)
    else:
        m.reset()
        m.boot()
    flight = m.flight = Flight(m)
    flight.until(lambda: m.next_tick is not None, 1.5, "start")
    flight.until(lambda: state(m) == READY, 3, "READY")
    flight.answer()
    m.put("motor_bench_permits", 15)
    need(m.run(0.35) is None, "reset")


def reported(m, latched=True):
    m.run(0.3)
    status = m.flight.status()
    need(bool(status["horizon"] & LATCHED) == latched, f"reported as {status}")


def all_good(m, trials):
    """Run the trials side by side. Returns what they returned."""
    found = forked(m, trials)
    bad = {k: v for k, v in found.items() if v.startswith("!")}
    need(not bad, f"{len(bad)} of {len(found)}: {next(iter(bad.items()), None)}")
    return list(found.values())


def disarm_lasts():
    """One DISARM, then requests from each link, for longer than the same requests need to start the motors."""
    m = flying()

    def run(send):
        def action(x):
            disarm(x)
            stream(x, send, 4 if send is by_mavlink else 1.2)
            reported(x)
            need(path.write_parameter(x.flight, "pitch_rate_max", 31.0) == (0, 31.0), "no save while latched")
        return action

    def works(send):
        """Without the DISARM the same stream does start the motors."""
        def action(x):
            again(x, power_loss=True)
            took = stream(x, send, 7, moves=True)  # a vehicle is listened to for a while first
            need(took < (3.8 if send is by_mavlink else 1.0), f"started after {took:.1f} s")
            return f"{send.__name__} {took:.1f} s"
        return action
    links = (by_mavlink, by_siyi, by_camera)
    return ", ".join(x for x in all_good(m, [(f"{f.__name__} starts", works(f)) for f in links] + [(f.__name__, run(f)) for f in links]) if x)


def disarm_outlives_resets():
    """Watchdog, fault, loader entry and damage keep it. Only a power cycle clears it."""
    m = flying(host=True)
    disarm(m)

    def check(x, latched):
        reported(x, latched)
        stream(x, lambda y, i: (by_siyi, by_camera)[i % 2](y, i), 1.2, moves=not latched)

    def watchdog(x):
        suite.hang(x)
        x.uc.reg_write(UC_ARM_REG_PRIMASK, 1)
        need(x.run(3) == "watchdog", f"reset {x.reset_cause}")
        again(x)
        check(x, True)
        again(x)  # and once more
        reported(x)

    def fault(x):
        x.at("uarts_poll", suite.wild_read)
        suite.faulted(x, 3)
        x.at("uarts_poll", lambda _: None)
        again(x)
        check(x, True)

    def loader(x):
        need(us.replies(us.ask(x, us.IDENTIFY)), "no USB answer while latched")
        x.host.send(us.proto.begin_frame(us.OK_SIZE))
        need(x.run(1.5) == "software", "no loader entry while latched")
        x.flash = bytes(x.uc.mem_read(0x08000000, 0x80000))
        x.uc.mem_write(0x0807F800, struct.pack("<I", us.READY))  # the loader has finished and starts the image
        again(x)
        check(x, True)

    def damaged(word):
        def action(x):
            at = x.names["retained"] + 4 * word
            x.w32(at, x.r32(at) ^ 0x100)
            again(x)
            check(x, True)
        return action

    def power(x):
        for seed in range(3):
            x.random.seed(seed)
            again(x, power_loss=True)
            reported(x, False)
        check(x, False)
    return f"{len(all_good(m, [('watchdog', watchdog), ('power', power), ('fault', fault), ('loader', loader), ('damaged first word', damaged(LATCH_WORD)), ('damaged second word', damaged(LATCH_WORD + 1))]))} resets"


LATCH_WORD, LATCH_KEY = 20, 0xC5D2094B  # in Retained


def disarm_at_any_time():
    """Before READY and in a fault it lasts as well."""
    m = us.board("flightrules", records=path.records())
    m.bench = False
    m.boot(power_loss=True)
    m.flight = Flight(m)
    m.flight.until(lambda: m.next_tick is not None, 1.5, "start")
    # READY comes 1.5 ms after the first tick, before any STATUS. A copy finds out the boot_id.
    m.flight.boot_id = int(forked(m, [("id", lambda x: x.flight.status()["boot_id"])])["id"])
    need(state(m) < READY, f"already {state(m)}")
    disarm(m)
    m.flight.until(lambda: state(m) == READY, 3, "READY")
    m.flight.answer()
    m.put("motor_bench_permits", 15)
    reported(m)
    stream(m, by_siyi, 2)
    m = flying()
    plain = m.sense

    def dead(y):
        plain(y)
        y.encoders = None
    m.sense = dead
    m.flight.until(lambda: state(m) == FAULT, 0.3, "FAULT")
    disarm(m)
    m.sense = plain
    m.flight.until(lambda: state(m) == READY, 3, "READY")
    reported(m)
    stream(m, by_siyi, 3)


def request_before_a_stop():
    """A DISARM wins over every request made before it. A bench request counts only if it names the count of stops
    that the DISARM left. Both are tried with the request, and with a motor update, at every instruction between."""
    places = bus_cases.code_of(("motor_disarm", "motor_permit", "motor_stop"), "unlocked")
    places += bus_cases.code_of(("motor_tick", "motor_commit", "integration_poll"), "unlocked")[::5]
    m = us.board("unlocked", records=path.records())
    m.boot(power_loss=True)
    flight = m.flight = Flight(m)
    flight.until(lambda: state(m) == READY, 2.5, "READY")
    flight.answer()
    m.put("motor_bench_permits", 15)
    need(m.run(0.35) is None, "reset")
    for axis in range(3):
        m.put("motor_bench_demand_v", 1.0, axis)
    drives = {1: 0.02, path.CONTROLLER: 1.1}  # s from a good request to the drives

    def ask(x, mode, count):
        x.put("motor_bench_deadline", x.get("ticks") + 8000)
        x.put("motor_bench_after", count)
        x.put("motor_bench_request", mode)

    def trial(place, mode, fresh):
        """fresh: the request names the count of the moment, or else the one from before the DISARM."""
        def run(x):
            before, hit, named = x.get("motor_bench_stops"), [], []
            if not fresh:
                ask(x, mode, before)
            disarm_ = struct.pack("<2I", 7, x.flight.boot_id)
            x.flight.private(DISARM, disarm_)

            def now(y):
                if hit or y.get("motor_bench_stops") == before and y.time < began + 300 and place not in EARLY:
                    return
                hit.append(1)
                if fresh:
                    named.append(y.get("motor_bench_stops"))
                    ask(y, mode, named[0])
                y.next_tick = y.time
            began = x.time
            x.at(place, now)
            x.run(0.01)
            need(x.get("motor_bench_stops") == before + 1, "no DISARM")
            counts = bool(named) and named[0] == before + 1
            # A void one leaves the latch, which is checked below, so it needs no long wait.
            x.run(drives[mode] if counts else 0.02, until=lambda y: counts and y.motors() == "driven")
            need((x.motors() == "driven") == counts, f"{x.motors()}, request names {named} after stop {before + 1}")
            latched = x.r32(x.names["retained"] + 4 * LATCH_WORD) == LATCH_KEY
            need(latched != counts, f"latch {latched}")
            return f"{int(bool(hit))}{int(counts)}"
        return run
    EARLY = set(bus_cases.code_of(("motor_disarm", "integration_poll"), "unlocked"))
    found = {}
    for mode in (1, path.CONTROLLER):
        some = places if mode == 1 else places[::12]
        found.update(forked(m, [((hex(p), mode, f), trial(p, mode, f)) for p in some for f in (False, True)]))
    bad = {k: v for k, v in found.items() if len(v) != 2}
    need(not bad, f"{len(bad)} of {len(found)}: {next(iter(bad.items()), None)}")
    old, new = (sum(v[0] == "1" and v[1] == n for v in found.values()) for n in "01")
    more_than(100, old, "requests before the stop")
    more_than(30, new, "requests after the stop")

    # Flight rules: no request ends it, also one that the DISARM overtakes or that is still in the buffer.
    m = flying()

    def motion(place):
        def run(x):
            hit = []

            def now(y):
                if not hit:
                    hit.append(1)
                    y.flight.siyi(0x0E, struct.pack("<2h", 0, -200))
                    y.next_tick = y.time
            command(x)
            x.flight.private(DISARM, struct.pack("<2I", 7, x.flight.boot_id))
            command(x)
            x.at(place, now)
            x.run(0.01)
            for _ in range(2):
                command(x)
                need(x.run(0.05) is None and x.motors() == "off", f"{x.motors()} after the DISARM")
            return f"{int(bool(hit))}0"
        return run
    places = bus_cases.code_of(("motor_disarm", "motor_permit", "motor_stop", "integration_poll"), "flightrules")
    found = forked(m, [(hex(p), motion(p)) for p in places[::4]])
    bad = {k: v for k, v in found.items() if len(v) != 2}
    need(not bad, f"flight, {len(bad)} of {len(found)}: {next(iter(bad.items()), None)}")
    return f"bench: {old} requests before the stop void, {new} after it good. Flight: {len(found)} void"


def ready(answer=True):
    """READY for long enough that an accepted request starts the motors."""
    m = flying(moving=False, answer=answer)
    need(m.run(0.35) is None and state(m) == READY and m.motors() == "released", f"state {state(m)}, {m.motors()}")
    return m


def answers(m, at, opcode):
    """The payloads of the SIYI replies to the vehicle since that place, also of the very last one."""
    data, found = bytes(m.transmitted[path.EXTERNAL][at:]), []
    while (begin := data.find(b"\x55\x66")) >= 0:
        data = data[begin:]
        try:
            fields = path.parse_siyi(data[:struct.unpack_from("<H", data, 3)[0] + 10])
            found += [fields[3]] if fields[2] == opcode else []
        except (ValueError, struct.error):
            pass
        data = data[2:]
    return found


def refused_start():
    """A centre request in the last millisecond of the checks is refused, and starts nothing afterwards."""
    m = ready()
    flight = m.flight
    need(path.write_parameter(flight, "pitch_rate_max", 31.0) == (0, 31.0), "not saved")
    flight.until(lambda: m.get("ready_ms") < 299, 0.1, "new checks")
    flight.until(lambda: m.get("ready_ms") == 299, 0.5, "299 ms")
    at = len(m.transmitted[path.EXTERNAL])
    flight.siyi(0x08, b"\x01")
    flight.until(lambda: m.uc.mem_read(m.names["has_command"], 1)[0], 0.001, "request")
    need(m.get("ready_ms") == 299, "the request came too late")
    m.run(0.01)
    need(answers(m, at, 0x08) == [b"\0"], "not refused")
    m.run(0.7)
    need(state(m) == READY and m.motors() == "released", f"refused, and then {m.motors()}")


def vehicle_stop():
    """A stop from the vehicle keeps the camera from the motors for 5 s, without any lease."""
    m = ready()
    m.flight.siyi(0x07, bytes(2))
    m.run(0.02)
    stream(m, by_camera, 4.8)
    return f"the camera starts them {stream(m, by_camera, 0.8, moves=True):.2f} s after that"


def dead_zone():
    """(3, -4) is no speed on both stock curves, so it starts nothing. (50, 0) does."""
    m = ready()
    for payload, wanted in ((bytes(2), READY), (struct.pack("<2b", 3, -4), READY), (b"\x32\0", ACTIVE)):
        m.flight.siyi(0x07, payload)
        m.run(0.7 if wanted == READY else 0.05)
        need(state(m) == wanted, f"state {state(m)} after the rates {payload.hex()}")


def idle_reset():
    """A reset of the IMU after the lease has ended leaves no fault behind."""
    m = flying()
    m.flight.until(lambda: state(m) == READY and m.motors() == "off", 5.2, "end of the lease")
    m.run(0.35)
    m.imu = {0x75: 0x3D}
    m.flight.until(lambda: state(m) == FAULT, 0.012, "FAULT")
    m.flight.until(lambda: state(m) == READY, 2, "READY after the IMU was set up again")
    need(m.motors() == "off", m.motors())


def breaking(m, kind):
    """Starts a fault. Returns what removes its cause. The joints stay where they are from now on: a limp camera
    sinks past a stop, and that fault would hide that the first one went away."""
    if not hasattr(m, "sound"):
        m.sound = m.sense, list(m.encoders)
    plain, encoders = m.sound  # also if another fault is there already

    def sense(change):
        def run(y):
            plain(y)
            y.encoders = list(encoders)
            change(y)
        return run

    def frozen(y):
        y.imu_raw, y.imu_noise = (0, 4096, 0, 0, 0, 0), False

    def lost(y):
        y.encoders = None
    m.imu_noise = True
    m.sense = sense({"IMU frozen": frozen, "encoders gone": lost}.get(kind, lambda y: None))
    if kind == "IMU reset":
        m.imu = {0x75: 0x3D}  # the board sets it up again by itself
    m.spi_hang = kind == "bus late"

    def remove():
        m.sense, m.imu_noise, m.spi_hang = sense(lambda y: None), True, False
    return remove


def stays(m, seconds, send=lambda m, i: None, what=""):
    """In the fault with the motors off, whatever is sent 20 times per second."""
    for i in range(round(seconds * 20)):
        send(m, i)
        need(m.run(0.05) is None, f"reset {m.reset_cause}")
        need(state(m) == FAULT and m.motors() == "off", f"{what}, {i / 20:.2f} s: state {state(m)}, {m.motors()}")


def clears(m, what=""):
    """Out of the fault by itself, still off, and then a request counts again."""
    m.flight.until(lambda: state(m) == READY, 2.5, f"{what}: READY once the cause is gone")
    need(m.run(0.35) is None and state(m) == READY and m.motors() != "driven", f"{what}: {m.motors()} without a request")
    m.flight.siyi(0x08, b"\x01")
    m.flight.until(lambda: state(m) == ACTIVE, 0.05, f"{what}: a new start")


def by_both_polls(m, i):
    """Keep-alives: signs of life from the vehicle and the camera that ask for no motion."""
    m.flight.siyi(0x0D, b"")
    m.flight.private(0x16, path.siyi_frame(1, m.flight.sequence & 0xFFFF, 0x0D, b""))


FAULTS = {"IMU reset": 0.1, "IMU frozen": 0.3, "encoders gone": 0.1, "bus late": 0.02}  # s that the cause lasts


def driven_fault_stays():
    """A fault that stopped driven motors outlasts its cause, every timeout and every request, until the power is
    switched off. The same fault with the motors idle goes away with its cause."""
    def driven(kind):
        def run(x):
            remove = breaking(x, kind)
            need(x.run(FAULTS[kind]) is None, f"reset {x.reset_cause}")
            remove()
            # The vehicle asked last while it was driving. The camera may have control 5 s after that.
            for send, seconds in ((by_camera, 7), (by_siyi, 1.5), (by_mavlink, 1.5), (by_both_polls, 6)):
                stays(x, seconds, send, f"{kind}, {send.__name__}")
            status = x.flight.status()
            need(status["state"] == FAULT and status["faults"] and status["stop"] == 3 and status["health"] == 3, f"shown as {status}")
            again(x, power_loss=True)
            stream(x, by_siyi, 1, moves=True)
        return run

    def idle(kind):
        def run(x):
            remove = breaking(x, kind)
            need(x.run(FAULTS[kind]) is None and state(x) == FAULT, f"{kind}: state {state(x)} while idle")
            remove()
            clears(x, kind)
        return run
    done = all_good(flying(), [(f"{k}, driven", driven(k)) for k in FAULTS])
    done += all_good(ready(), [(f"{k}, idle", idle(k)) for k in FAULTS])
    return f"{len(done)} faults"


def fault_at_the_end():
    """Faults around the end of the lease, and a second one as the first ends. What counts is whether the motors were
    still driven when the fault came: then it stays, or else it goes away with its cause."""
    m = flying()
    end = float(forked(m, [("end", lambda x: x.flight.until(lambda: state(x) == READY, 5.5, "end of the lease") or x.time)])["end"])
    need(m.run((end - m.time) / 1e6 - 0.06) is None and state(m) == ACTIVE and m.motors() == "driven", "not driven before the end")

    def before(us):
        def run(x):
            x.run((end - us - x.time) / 1e6)
            remove = breaking(x, "IMU reset")
            last = [state(x)]

            def faulted(y):
                now = state(y)
                last[0] = last[0] if now == FAULT else now
                return now == FAULT
            x.run(0.03, until=faulted)
            need(state(x) == FAULT and last[0] in (ACTIVE, READY), f"state {state(x)} after {last[0]}")
            x.run(0.1)
            remove()
            if last[0] == ACTIVE:
                stays(x, 2.5, by_siyi, f"{us} us before the end")
                return "driven"
            clears(x, f"{us} us before the end")
            return "idle"
        return run

    def second(first, other, ms, driven):
        def run(x):
            remove = breaking(x, first)
            x.run(0.3)
            need(state(x) == FAULT, f"state {state(x)}")
            if ms >= 0:
                remove()
                x.run(ms / 1000)
            remove = breaking(x, other)  # without a pause in between if ms is negative
            x.run(0.3)
            remove()
            what = f"{first}, then {other} at {ms} ms"
            stays(x, 3, by_siyi, what) if driven else clears(x, what)
        return run
    # The fault comes about 5.5 ms after the reset of the IMU.
    found = all_good(m, [(f"{us} us", before(us)) for us in (50000, 30000, 15000, *range(8000, 2999, -500), 0)])
    pairs = (("IMU frozen", "IMU reset"), ("IMU reset", "IMU frozen"))
    trials = [(a, b, ms) for a, b in pairs for ms in (-1, 0, 2, 50)]
    all_good(m, [(f"driven {t}", second(*t, True)) for t in trials])
    all_good(ready(), [(f"idle {t}", second(*t, False)) for t in trials[::2]])
    different(2, found, "sides of the end")
    return f"{found.count('driven')} driven and {found.count('idle')} idle around the end of the lease, {len(trials)} pairs"


def mav_disarm():
    """A DISARM between two reports shows in the next heartbeat and in every attitude status."""
    m = ready()
    stream(m, by_mavlink, 4, moves=True)
    for i in range(6):
        by_mavlink(m, 50 * i)
        m.run(0.8)

    def frames(data):
        while len(data) >= 12 and len(data) >= 12 + data[1]:
            need(data[0] == 0xFD, data[:12])
            yield int.from_bytes(data[7:10], "little"), data[10:10 + data[1]].ljust(44, b"\0")
            data = data[12 + data[1]:]
    def sent(at=0):
        return bytes(m.transmitted[path.EXTERNAL][at:])
    at = len(sent())
    m.flight.until(lambda: len(m.transmitted[path.EXTERNAL]) > at + 40, 0.15, "report")
    m.run(0.02)
    need(state(m) == ACTIVE and any(n == 285 for n, _ in frames(sent())), "no attitude status while driving")
    at = len(sent())
    disarm(m)
    m.run(1.6)
    after = list(frames(sent(at)))
    beats = [p[7] for n, p in after if n == 0]
    errors = [struct.unpack_from("<I", p, 32)[0] & 32 for n, p in after if n == 285]
    need(beats and set(beats) == {5}, f"heartbeat states {beats}")
    need(len(errors) > 10 and all(errors), f"motor errors {errors}")


KINDS = {"centre": (0x08, b"\x01"), "rate": (0x07, b"\x32\0"), "angle": (0x0E, struct.pack("<2h", 0, -200)),
         "dead zone": (0x07, struct.pack("<2b", 3, -4)), "stop": (0x07, bytes(2))}
VEHICLE_OWNS, CAMERA_OWNS = 2, 1


def requests():
    """{(sender, kind): send}. Each sender has its own way in."""
    nan = float("nan")
    found = {("vehicle", k): lambda x, r=r: x.flight.siyi(*r) for k, r in KINDS.items()}
    found.update({("camera", k): lambda x, r=r: x.flight.private(0x16, path.siyi_frame(1, x.flight.sequence & 0xFFFF, *r))
                  for k, r in KINDS.items()})
    found.update({("camera, private", k): lambda x, c=c, p=KINDS[k][1]: x.flight.private(c, p, 8)
                  for k, c in (("centre", 7), ("rate", 6), ("dead zone", 6), ("stop", 6))})
    found["vehicle, MAVLink", "angle"] = lambda x: by_mavlink(x, 1)
    found["vehicle, MAVLink", "stop"] = lambda x: mavlink(x, 284, 99, struct.pack("<7fH2B", *[nan] * 4, 0, 0, 0, 0, 1, 0))
    return found


def one_decision():
    """Every sender, state, reservation, latch and kind of request, with and without an answer of the camera. The
    reply and the motors must agree with one rule, written down here a second time."""
    def prepare(x, wanted, reserved, latched):
        if wanted == ACTIVE:
            (send["vehicle", "centre"] if reserved else send["camera", "centre"])(x)
            x.flight.until(lambda: x.motors() == "driven", 0.9, "drive")
        elif reserved:
            send["vehicle", "stop"](x)
            x.run(0.02)
        if wanted == path.CHECKS:
            need(path.write_parameter(x.flight, "pitch_rate_max", 31.0) == (0, 31.0), "not saved")
        elif wanted == FAULT:
            plain = x.sense

            def dead(y):
                plain(y)
                y.encoders = None
            x.sense = dead
            x.flight.until(lambda: state(x) == FAULT, 0.3, "FAULT")
            x.run(0.005)  # the links hear of it up to 2 ms later
        if latched:
            disarm(x)

    def ask(wanted, answered, reserved, latched, sender, kind):
        def run(x):
            by_vehicle = sender.startswith("vehicle")
            accepted = answered and not latched and wanted in (READY, ACTIVE) and (by_vehicle or not reserved)
            # The core is READY again at once, but the board judges the sensors for 300 ms.
            before = x.get("ready_ms") < 300 if wanted == path.CHECKS else state(x) == wanted
            need(before, f"state {state(x)} before the request")
            x.flight.read()
            at = len(x.transmitted[path.EXTERNAL])
            send[sender, kind](x)
            x.run(0.04)
            inner = [path.parse_siyi(p) for port, c, p in x.flight.read() if port == path.CAMERA and c == 0x16]
            replies = answers(x, at, KINDS[kind][0]) + [f[3] for f in inner if f[2] == KINDS[kind][0]]
            told = sender in ("vehicle", "camera") and kind != "angle"  # an angle is answered with the pose
            replies = [] if kind == "angle" else replies
            need(replies == ([bytes((accepted,))] if told else []), f"replies {replies}, accepted {accepted}")
            if wanted == ACTIVE:
                owner = x.flight.status()["owner"]
                need(owner == (VEHICLE_OWNS if by_vehicle or reserved else CAMERA_OWNS), f"owner {owner}")
                return
            starts = accepted and kind in ("centre", "rate", "angle")
            x.run(0.45 if wanted == path.CHECKS else 0.02)
            need((state(x) == ACTIVE) == starts and (starts or x.motors() != "driven"), f"state {state(x)}, {x.motors()}, accepted {accepted}")
        return run

    def table(wanted, answered, reserved, latched):
        def run(x):
            trials.PARTS = 1  # the parts share the situations, not the requests
            os.environ["A8_JOBS"] = "1"
            prepare(x, wanted, reserved, latched)
            all_good(x, [(f"{s} {k}", ask(wanted, answered, reserved, latched, s, k)) for s, k in send])
        return run
    send = requests()
    done = 0
    for answered in (True, False):
        m = ready(answered)
        for _ in range(8):  # until the vehicle's system ID is known
            mavlink(m, 0, 50, bytes((0, 0, 0, 0, 2, 3, 0, 4, 3)))
            m.run(0.5)
        need(state(m) == READY, "a heartbeat started the motors")
        m.flight.status()
        situations = [(s, answered, r, l) for s in (path.CHECKS, READY, ACTIVE, FAULT) for r in (False, True) for l in (False, True)
                      if s != ACTIVE or (answered and not l)]
        done += len(all_good(m, [(f"state {s} answered {a} reserved {r} latched {l}", table(s, a, r, l)) for s, a, r, l in situations]))
    return f"{done} situations of {len(send)} requests"


CASES = {f.__name__.replace("_", "-"): f for f in (usb_during_control, usb_during_saves, stops_from_real_drive, disarm_lasts,
                                                   disarm_outlives_resets, disarm_at_any_time, request_before_a_stop,
                                                   stop_path_at_every_instruction, refused_start, vehicle_stop, dead_zone,
                                                   idle_reset, driven_fault_stays, fault_at_the_end, mav_disarm, one_decision)}


ARMS_ALL = ("control.cpp", "command.takeover &&\n        command.mode != Mode::HOLD", "command.mode != Mode::KEEP_ALIVE &&\n        command.mode != Mode::HOLD")
NO_LATCH = ("motor.cpp", "    motor_bench_stops = motor_bench_stops + 1;\n    motors_record(MOTORS_LATCHED);\n", "")
MUTANTS = {"no-latch-after-disarm": (("disarm-lasts",), *NO_LATCH),
           "no-latch-at-any-time": (("disarm-at-any-time",), *NO_LATCH),
           "no-latch-over-resets": (("disarm-outlives-resets",), *NO_LATCH),
           "request-outlives-stop": (("request-before-a-stop",), "motor.cpp", "motor_bench_after == motor_bench_stops ? motor_bench_request : STOP", "motor_bench_request"),
           "stop-not-counted-first": (("request-before-a-stop",), "motor.cpp", "    motor_bench_stops = motor_bench_stops + 1;\n    motors_record(MOTORS_LATCHED);\n    motor_stop();",
                                      "    motors_record(MOTORS_LATCHED);\n    motor_stop();\n    motor_bench_stops = motor_bench_stops + 1;"),
           "forgotten-by-reset": (("disarm-outlives-resets",), "startup.cpp", "    motors_latch_start();\n",
                                  "    motors_record(MOTORS_ALLOWED);\n"),
           "random-words-latch": (("disarm-outlives-resets",), "retained.h", "retained.warm_boot != 0 && motors_latched()", "motors_latched()"),
           "refused-arms": (("refused-start",), *ARMS_ALL),
           "refused-and-moving": (("one-decision",), *ARMS_ALL),
           "reservation-ignored": (("vehicle-stop",), "protocols/link.cpp", "(source == Link_Source::VEHICLE || control_free(now_us))", "(source == Link_Source::VEHICLE || now_us != 0)"),
           "dead-zone-moves": (("dead-zone",), "protocols/link.cpp", "    if (command.rate_rads[PITCH_AXIS] == 0.0f &&", "    if (status_.mounting != Mounting::UNKNOWN && command.rate_rads[PITCH_AXIS] == 0.0f &&"),
           "idle-fault-lasts": (("idle-reset",), "control.cpp", "worked = output.state == State::ACTIVE || (worked && output.state == State::FAULT);", "worked = worked || output.state == State::ACTIVE;"),
           "driven-fault-clears": (("driven-fault-stays", "fault-at-the-end"), "control.cpp", "worked = output.state == State::ACTIVE || (worked && output.state == State::FAULT);", "worked = false;"),
           "silent-after-disarm": (("mav-disarm",), "protocols/link.h", "return status_.motors_latched || pose_fresh(now_us);", "return pose_fresh(now_us);")}


def mutant(name):
    cases, file, old, new = MUTANTS[name]
    source = suite.mutate(suite.BUILD / f"mutant-{name}", file if "/" in file else f"boards/siyi_a8/{file}", old, new)
    for variant in ("flightrules", "unlocked"):
        result = suite.build(f"mutant-{name}/{variant}", source, variant)
        need(result.returncode == 0, result.stderr)
    suite.PREFIX = f"mutant-{name}/"
    try:
        for case in cases:
            try:
                CASES[case]()
            except AssertionError:
                continue
            raise RuntimeError(f"{case} did not notice")
    finally:
        suite.PREFIX = ""
    return f"noticed by {', '.join(cases)}"


CASES.update({f"not-{n}": (lambda n=n: mutant(n)) for n in MUTANTS})


def main():
    chosen = sys.argv[1:] or list(CASES)
    unknown = [n for n in chosen if n not in CASES]
    if unknown:
        print("unknown case", unknown)
        return 2
    suite.VARIANTS.setdefault("unlocked", "-DSIYI_A8_MOTOR_UNLOCK=1")
    suite.BUILD.mkdir(parents=True, exist_ok=True)
    for variant in ("flightrules", "unlocked"):
        result = suite.build(variant)
        need(result.returncode == 0, result.stderr)
    path.plant_library()
    skipped = 0
    failed = 0
    for name in chosen:
        try:
            print("passed", name, CASES[name]() or "", flush=True)
        except path.mujoco_build.Missing as reason:
            skipped += 1
            print("SKIPPED", name, reason, flush=True)
        except Exception:
            failed += 1
            print("FAILED", name, traceback.format_exc(limit=-3)[-1500:], flush=True)
    print(f"{len(chosen) - failed - skipped} passed, {failed} failed, {skipped} skipped")
    return 1 if failed else 2 if skipped else 0


if __name__ == "__main__":
    sys.exit(main())
