"""The simulated gimbal behind a8_ui.py --simulate. No real port is touched.

The built firmware runs in the board emulator of the tests, with the simulated mechanics, and its USB
port appears as a pseudo-terminal. Prints one JSON line per second: the port, and how fast it runs.
It is much slower than a real gimbal. Needs the Python with Unicorn, the Arm compiler and MuJoCo.
"""
import argparse
import json
import os
import pty
import select
import sys
import time
import tty
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STEP_S = 0.002


def say(**fields):
    try:
        print(json.dumps(fields), flush=True)
    except BrokenPipeError:     # a8_ui.py has ended
        os._exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", choices=("locked", "motors"), default="locked")
    options = parser.parse_args()
    variant = {"locked": "locked", "motors": "flightrules"}[options.image]
    os.environ.setdefault("GIMBAL_MUJOCO", str(ROOT / "build/mujoco"))
    if "A8_MCU_IMAGE" in os.environ:
        os.environ.setdefault("A8_DUMP", os.environ["A8_MCU_IMAGE"])
    sys.path.insert(0, str(ROOT / "gimbal_mcu/boards/siyi_a8/tests"))
    try:
        import joined                       # the suites keep their builds in folders of their own
        import suite
        import whole_path as path
        say(progress="Building the firmware.")
        result = suite.build(variant)
        if result.returncode:
            return say(error="The firmware did not build: " + result.stderr[-400:]) or 1
        path.plant_library()
        m = joined.us.board(variant, records=path.records())
        m.bench = False
        m.boot(power_loss=True)
        m.flight = path.Flight(m)
    except (Exception, SystemExit) as error:
        return say(error=f"The simulation cannot run here: {error}") or 1
    say(progress="The simulated gimbal is starting.")
    while m.next_tick is None or not m.usb.attached():
        if m.run(0.02) is not None or m.time > 5e6:
            return say(error=f"The simulated gimbal did not start: {m.reset_cause}") or 1
    m.host.enumerate()
    master, slave = pty.openpty()
    tty.setraw(slave)
    if options.image == "motors":
        m.put("motor_bench_permits", 15)        # what a debugger does on the bench
    say(port=os.ttyname(slave), image=options.image)
    shown, shown_sim = time.monotonic(), m.time
    parent = os.getppid()
    while os.getppid() == parent and m.reset_cause is None:
        began, sim = time.monotonic(), m.time
        data = os.read(master, 4096) if select.select([master], [], [], 0)[0] else b""
        reply = m.exchange(data, quiet=6) if data else b""
        if reply:
            os.write(master, reply)
        else:
            m.run(STEP_S)
        ahead = (m.time - sim) / 1e6 - (time.monotonic() - began)
        if ahead > 0:
            time.sleep(ahead)                   # never faster than a real gimbal
        if began - shown >= 1:
            say(speed=round((m.time - shown_sim) / 1e6 / (began - shown), 3), state=path.state(m))
            shown, shown_sim = began, m.time
    say(error=f"The simulated gimbal stopped: {m.reset_cause}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
