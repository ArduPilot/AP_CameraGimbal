#!/usr/bin/env python3
"""The first motor test of the A8 gimbal: one motor, weak and brief, over USB.

    a8_motor_test.py wake --out FILE                       wakes the drivers. No motor gets a voltage
    a8_motor_test.py nudge yaw --volts 0.3 --out FILE      turns one motor 11 degrees out and back
    a8_motor_test.py stop                                  turns everything off

Needs the motor-test image. Ctrl-C stops a running test. If this program dies, the gimbal stops by
itself after 0.3 s. Tried on one real gimbal. The file is private: it holds readings of this unit.
"""
import argparse
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import a8_loader_protocol as proto  # noqa: E402
import a8_status  # noqa: E402
import a8_update as up  # noqa: E402

COMMAND = 0x74
STOP, WAKE, NUDGE, KEEP_ALIVE = range(4)
AXES = ("yaw", "roll", "pitch")
STAGES = ("idle", "measure", "equal", "awake", "ended")
ANSWERS = ("done", "a test is already running", "the gimbal did not understand the request",
           "more than 4.0 V is never allowed", "the gimbal is not ready. Wait ten seconds after power-up")
REASONS = ("complete", "stopped by request", "the computer went silent for 0.3 s", "time limit",
           "an axis moved that should stay still", "the motor moved further than expected",
           "the joint is near its travel limit", "a current input left its rest value by about 300 mA",
           "the supply is outside 10 to 13 V or dropped by 1 V", "a sensor failed",
           "the motor driver code refused", "a current input is not near 1.65 V at rest",
           "this joint has no calibration")
TRIPS = {1: "permit", 2: "clock", 4: "switched off", 8: "encoder", 16: "supply", 64: "demand", 128: "expired",
         256: "control late", 512: "stopped", 1024: "sensor frame lost", 2048: "sensor, timing or program fault"}
REPORT = struct.Struct("<4BH2BIIHI4Hh H3H3H9H9H9H".replace(" ", ""))
SWEEP = 128
DEGREES = 360 / 4096


def decode(payload):
    v = REPORT.unpack(payload)
    if v[0] != 1:
        raise up.Stop("This tool and the firmware do not match.")
    return dict(answer=v[1], stage=STAGES[v[2]], operation=v[3], id=v[4], axis=AXES[v[5]], pa9_level=v[6] & 1,
                pa9_setup=v[6] >> 4, reasons=v[7], drive_trips=v[8], elapsed_ms=v[9], uptime_ms=v[10], asked_mv=v[11],
                applied_mv=v[12], supply_v=round(v[13] * 36.3 / 4096, 3), supply_rest_v=round(v[14] * 36.3 / 4096, 3),
                temperature_c=round(v[15] / 132.48 + 25, 2), field=v[16], encoders=v[17:20], start=v[20:23],
                current_raw=v[23:32], current_rest=v[32:41], current_peak=v[41:50])


def milliamps(codes):
    return round(codes * 3.3 / 4096 * 4000)


def moved(sample, axis):
    """Degrees of the encoder since the start."""
    return ((sample["encoders"][axis] - sample["start"][axis] + 6144 & 4095) - 2048) * DEGREES


def why(sample):
    text = [name for bit, name in enumerate(REASONS) if sample["reasons"] >> bit & 1]
    trips = [name for bit, name in TRIPS.items() if sample["drive_trips"] & bit]
    return ", ".join(text) + (f" ({', '.join(trips)})" if trips else "")


def verdict(samples, axis=None):
    last, active = samples[-1], [s for s in samples if s["stage"] in ("equal", "awake", "ended")]
    lines = []
    if last["stage"] != "ended":
        return ["NO RESULT: the test did not end normally."], False
    complete = last["reasons"] == 1
    lines.append("COMPLETE." if complete else f"STOPPED after {last['elapsed_ms']} ms: {why(last)}.")
    for i, name in enumerate(AXES):
        way = [moved(s, i) for s in active]
        most = max(way, key=abs, default=0.0)
        lines.append(f"  {name} encoder: most {most:+.2f} degrees, {way[-1] if way else 0:+.2f} at the end")
    peaks = last["current_peak"]
    lines.append("  largest change of each current input, mA if stock's scale is right: " + " ".join(str(milliamps(x)) for x in peaks))
    awake = [s["supply_v"] for s in samples if s["stage"] == "awake"]
    lines.append(f"  supply {last['supply_rest_v']:.2f} V before" + (f", {min(awake):.2f} V lowest" if awake else ""))
    lines.append(f"  PA9 read {'high' if any(s['pa9_level'] for s in samples if s['stage'] == 'awake') else 'low'} during the test, "
                 f"{'high' if last['pa9_level'] else 'low'} after it")
    if axis is not None:
        most = max((moved(s, axis) for s in active), key=abs, default=0.0)
        if abs(most) < 1:
            lines.append(f"The {AXES[axis]} motor did not clearly move.")
        else:
            lines.append(f"The {AXES[axis]} encoder moved, and its count {'rose, as' if most > 0 else 'FELL, NOT as'} expected.")
    return lines, complete


def request(link, payload, attempts=1):
    reply = link.ask(proto.build_frame(COMMAND, payload), COMMAND, lambda p: len(p) in (2, REPORT.size), 0.25, attempts)
    if reply is None:
        raise up.Stop("The gimbal did not answer.")
    if len(reply) == 2:
        raise up.Stop("This firmware has no motor test.")
    return decode(reply)


def run_test(link, bus, ui, start):
    """Every report from before the start until half a second after the end."""
    samples, stopping, until = [request(link, bytes([KEEP_ALIVE, 0, 0]), 3)], False, None
    first = request(link, start)
    if first["answer"]:
        raise up.Stop(f"The gimbal refused: {ANSWERS[first['answer']]}.")
    alive = struct.pack("<BH", KEEP_ALIVE, first["id"])
    samples.append(first)
    try:
        while until is None or bus.now() < until:
            try:
                bus.sleep(0.005)
                sample = request(link, bytes([STOP]) if stopping else alive, 2)
                stopping = False
            except KeyboardInterrupt:
                ui.say("Stopping.")
                stopping = True
                continue
            if sample["id"] != first["id"]:
                raise up.Stop("The gimbal restarted during the test. Run a8_status.py status to see why.")
            samples.append(sample)
            if sample["stage"] == "ended" and until is None:
                until = bus.now() + 0.5
    except (up.Stop, up.LinkLost, up.PortUnavailable) as error:
        ui.say(f"The test lost the gimbal: {error}")
        try:
            link.handle.write(proto.build_frame(COMMAND, bytes([STOP])))
        except (up.LinkLost, OSError):
            pass
    return samples


def run(args, bus, ui):
    updater = up.Updater(bus, ui)
    try:
        info = updater.identify()
        ui.hide(info.unit_id)
        if info.mode != "replacement" or info.build[1] != up.KINDS["motor-test"]:
            ui.say(f"REFUSED: found {info.describe()}. It is not the motor-test image. Nothing was asked of its motors.")
            return up.REFUSED
        if args.command == "stop":
            ui.say("Everything is off." if request(updater.link, bytes([STOP]), 3)["stage"] in ("idle", "ended") else "NOT STOPPED. CUT THE POWER.")
            return up.OK
        nudge = args.command == "nudge"
        axis = AXES.index(args.axis) if nudge else None
        start = struct.pack("<BBHH", NUDGE, axis, round(args.volts * 1000), SWEEP) if nudge else struct.pack("<BBHH", WAKE, 0, 0, 0)
        samples = run_test(updater.link, bus, ui, start)
        lines, complete = verdict(samples, axis)
        a8_status.write_private(args.out, dict(
            warning=a8_status.WARNING, taken=time.strftime("%Y-%m-%d %H:%M:%S"), command=args.command,
            axis=AXES[axis] if nudge else None, volts=args.volts if nudge else 0, build=info.build[5].hex(),
            verdict=lines, samples=samples))
        for line in lines:
            ui.say(line)
        ui.say(f"Saved {len(samples)} samples to {args.out}")
        return up.OK if complete else up.NOT_CONFIRMED
    except (up.Stop, up.LinkLost, up.PortUnavailable) as error:
        ui.say(f"STOPPED: {str(error) or 'the USB connection was lost'}")
        return up.REFUSED
    finally:
        updater.close()


def volts(text):
    value = float(text)
    if not 0.05 <= value <= 4.0:
        raise argparse.ArgumentTypeError("0.05 to 4.0")
    return value


def parser():
    top = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = top.add_subparsers(dest="command", required=True)
    wake, nudge = commands.add_parser("wake"), commands.add_parser("nudge")
    commands.add_parser("stop")
    nudge.add_argument("axis", choices=AXES)
    nudge.add_argument("--volts", type=volts, default=0.3, help="amplitude of a phase, 0.05 to 4.0")
    for command in (wake, nudge):
        command.add_argument("--out", required=True, help="new private file for all readings")
    return top


def main(argv=None):
    args = parser().parse_args(argv)
    if args.command != "stop" and os.path.lexists(args.out):
        print(f"STOPPED: {args.out} exists. No gimbal was contacted.")
        return up.REFUSED
    from a8_usb_serial import SystemBus
    try:
        bus = SystemBus()
    except up.PortUnavailable as error:
        print(f"STOPPED: {error}")
        return up.REFUSED
    return run(args, bus, up.Console())


if __name__ == "__main__":
    sys.exit(main())
