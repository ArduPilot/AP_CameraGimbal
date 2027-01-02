#!/usr/bin/env python3
"""The replacement gimbal firmware with real ArduPilot SITL and the real SITL camera application.

gimbal_mcu/sim/sitl_gimbal.cpp runs the firmware's links, controller and stabiliser on a SYNTHETIC
gimbal, and says where its camera truly looks. ArduPilot drives it through its MAVLink and SIYI
drivers, upright and upside down. Usage: test_ardupilot_gimbal_mcu.py ARDUCOPTER GIMBAL CAMERA_BUILD
OUTPUT [CASE...]. A case that could not run is an error, never a pass.
"""
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import threading
import time

os.environ.setdefault("MAVLINK20", "1")
os.environ.setdefault("MAVLINK_DIALECT", "all")
from pymavlink import mavutil  # noqa: E402

M = mavutil.mavlink
LOCK = 16  # GIMBAL_MANAGER_FLAGS_YAW_LOCK
NO_HEADING = 14


def free_port(kind):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def direction(pitch, yaw):
    """North, east, down of a camera at this pitch and heading, in degrees."""
    p, y = math.radians(pitch), math.radians(yaw)
    return (math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p))


def right(yaw):
    return (-math.sin(math.radians(yaw)), math.cos(math.radians(yaw)), 0.0)


def apart(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))))


def rotate(q, v):
    w, x, y, z = q
    t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])]
    return (v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2], v[2] + w * t[2] + x * t[1] - y * t[0])


class Flight:
    def __init__(self, options, output, driver, orientation, camera, attitude_hz=50):
        self.failures, self.processes, self.texts = [], [], []
        self.state, self.yaw, self.device, self.ack, self.powered = {}, 0.0, None, None, False
        try:
            self.open(options, output, driver, orientation, camera, attitude_hz)
        except BaseException:
            self.close()
            raise

    def open(self, options, output, driver, orientation, camera, attitude_hz):
        self.work = output
        shutil.rmtree(output, ignore_errors=True)
        for name in ("capture", "record", "logs"):
            (output / name).mkdir(parents=True)
        arducopter, gimbal, build = options
        link, control = free_port(socket.SOCK_STREAM), free_port(socket.SOCK_STREAM)
        camera_port = free_port(socket.SOCK_DGRAM) if camera else 0
        self.gimbal = self.start("gimbal", [gimbal, link, camera_port, orientation], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        threading.Thread(target=self.listen, daemon=True).start()
        if camera:
            config = output / "camera.ini"
            shutil.copy(Path(__file__).resolve().parents[1] / "camera_app/camera.ini", config)
            self.start("camera", [build / "camera-app", "--backend", "a8"], env={
                **os.environ, "CAMERA_APP_BACKEND": "a8", "CAMERA_APP_UART": f"udp://127.0.0.1:{camera_port}",
                "CAMERA_APP_PORT": str(free_port(socket.SOCK_STREAM)), "CAMERA_APP_RTSP_PORT": str(free_port(socket.SOCK_STREAM)),
                "CAMERA_APP_MAVLINK_TCP_PORT": "0", "CAMERA_APP_MAVLINK_UDP_PORT": "0", "CAMERA_APP_CONFIG": str(config),
                "CAMERA_APP_READY_PATH": str(output / "ready"), "CAMERA_APP_RECORD_STATE": str(output / "recording.state"),
                "CAMERA_APP_RECORD_ROOT": str(output / "record"), "CAMERA_APP_CAPTURE_ROOT": str(output / "capture"),
                "CAMERA_APP_LOG_ROOT": str(output / "logs"),
                "CAMERA_APP_SITL_VIDEO1": str(build / "main.h264"), "CAMERA_APP_SITL_VIDEO2": str(build / "sub.h264"),
                "CAMERA_APP_SITL_PHOTO": str(build / "photo.jpg")})
        mavlink = driver == "mavlink"
        self.siyi = not mavlink
        (output / "test.parm").write_text("\n".join((
            f"SERIAL5_PROTOCOL {2 if mavlink else 8}", f"MNT1_TYPE {6 if mavlink else 8}", "SERIAL5_BAUD 115",
            "MNT1_DEFLT_MODE 2", "ARMING_CHECK 0", *((f"MNT1_ATT_RATE {attitude_hz}",) if mavlink else ()),
            # The SIYI driver does not learn the travel from the gimbal. Its defaults are those of an upright one.
            *(("MNT1_PITCH_MIN -25", "MNT1_PITCH_MAX 90") if not mavlink and orientation == "inverted" else ()))) + "\n")
        defaults = Path(arducopter).with_name("copter.parm")
        self.start("arducopter", [arducopter, "--wipe", "--model", "quad", "--speedup", "1", "--instance", str(os.getpid() % 100 + 10),
                                  "--home", "-35.363261,149.165230,584,120", "--serial0", f"tcp:{control}", "--serial1", "none", "--serial2", "none",
                                  "--serial5", f"tcpclient:127.0.0.1:{link}", "--defaults", f"{defaults},{output / 'test.parm'}"])
        deadline = time.monotonic() + 30
        while True:
            try:
                self.link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{control}", source_system=255, autoreconnect=False)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.2)
        self.link.wait_heartbeat(timeout=30)
        self.link.target_system, self.link.target_component = 1, 1
        for message, hz in ((M.MAVLINK_MSG_ID_ATTITUDE, 20), (M.MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS, 5)):
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1e6 / hz)

    def start(self, name, command, **options):
        log = open(self.work / f"{name}.log", "w", encoding="utf-8")
        options.setdefault("stdout", log)
        process = subprocess.Popen([str(c) for c in command], cwd=self.work, stderr=subprocess.STDOUT if options["stdout"] is log else log, **options)
        self.processes.append((name, process))
        return process

    def listen(self):
        for line in self.gimbal.stdout:
            self.state = json.loads(line)

    def close(self):
        for _name, process in self.processes[::-1]:
            process.terminate()
        for _name, process in self.processes:
            try:
                process.wait(5)
            except subprocess.TimeoutExpired:
                process.kill()

    def run(self, seconds):
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            for name, process in self.processes:
                if process.poll() is not None:
                    raise RuntimeError(f"{name} ended with {process.returncode}, see {self.work}")
            message = self.link.recv_match(blocking=True, timeout=min(left, 0.5))
            kind = message.get_type() if message else ""
            if kind == "ATTITUDE" and message.get_srcComponent() == 1:
                self.yaw = math.degrees(message.yaw)
                if not self.powered:
                    continue
                self.gimbal.stdin.write(f"{math.degrees(message.roll)} {math.degrees(message.pitch)} {self.yaw}\n".encode())
                self.gimbal.stdin.flush()
            elif kind == "GIMBAL_DEVICE_ATTITUDE_STATUS":
                self.device = message
            elif kind == "STATUSTEXT":
                self.texts.append(message.text)
            elif kind == "COMMAND_ACK":
                self.ack = (message.command, message.result)

    def command(self, number, *values):
        self.link.mav.command_long_send(1, 1, number, 0, *(list(values) + [0] * 7)[:7])

    def point(self, pitch, yaw, lock):
        self.ack = None
        self.command(M.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, pitch, yaw, math.nan, math.nan, LOCK if lock else 0, 0, 0)

    def check(self, name, passed, observed=""):
        print(f"  {'PASS' if passed else 'FAIL'} {name} {observed}", flush=True)
        if not passed:
            self.failures.append(name)

    def truth(self):
        return tuple(self.state["forward"])

    def published(self):
        """The camera's direction as ArduPilot tells it to everybody."""
        view = rotate(self.device.q, (1.0, 0.0, 0.0))
        if self.device.flags & 64:  # yaw in the earth frame
            return view
        yaw = math.radians(self.yaw)
        return (view[0] * math.cos(yaw) - view[1] * math.sin(yaw), view[0] * math.sin(yaw) + view[1] * math.cos(yaw), view[2])

    def ready(self, seconds=60):
        # The gimbal is switched on once the vehicle knows its own heading, which jumps before that.
        end = time.monotonic() + 60
        while not any("is using GPS" in text for text in self.texts) and time.monotonic() < end:
            self.run(1)
        self.run(3)
        self.powered = True
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.run(1)
            # Nothing is known of the mounting until a first request has started the gimbal.
            if self.siyi and not self.state.get("aligned"):
                # AP_Mount_Siyi sends only stops until it has an attitude, and a stop starts no motors. A rate does.
                self.command(M.MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, math.nan, math.nan, 10, 0)
                continue
            self.point(0, 0, False)
            if self.state.get("aligned") and self.device and time.monotonic() > end - seconds + 8:
                break
        self.check("gimbal found and level", bool(self.state.get("aligned") and self.device), f"{self.texts[-3:]} {self.state}")
        self.run(4)

    def restart(self):
        self.gimbal.stdin.write(b"off\n")
        self.gimbal.stdin.flush()
        self.run(3)
        self.check("gimbal restarted", self.state["t"] < 3, self.state["t"])

    def healthy(self):
        self.check("no faults", not self.state["faults"] and not self.state["sensor"] and self.state["late_ms"] < 200, self.state)


def pointing(f, driver, orientation):
    f.ready()
    inverted = orientation == "inverted"
    tolerance = 1.0 if driver == "mavlink" else 5.2  # the SIYI driver's rate loop stops up to 3.6 degrees short on each axis
    for pitch, yaw, lock in ((-20, 30, False), (20, -60, False), (90 if inverted else -90, 60, False), (-15, 45, True), (10, 100, True)):
        f.point(pitch, yaw, lock)
        f.run(7)
        heading = yaw if lock else f.yaw + yaw
        name = f"pitch {pitch} yaw {yaw} {'from north' if lock else 'from the nose'}"
        f.check(name, apart(f.truth(), direction(pitch, heading)) < tolerance, f"{apart(f.truth(), direction(pitch, heading)):.2f} deg")
        if abs(pitch) == 90:  # all that is left of the yaw is which way the picture is up
            side = tuple(f.state["right"])
            f.check(name + ", picture", apart(side, right(heading)) < tolerance + 1, f"{apart(side, right(heading)):.2f} deg")
        error = apart(f.published(), f.truth())
        if driver == "siyi" and inverted:
            # AP_Mount_Siyi::get_attitude_quaternion leaves out the turn that send_target_angles makes.
            # Stock sends the same reply, so this is ArduPilot's to mend. See gimbal_mcu/README.md.
            print(f"  KNOWN ArduPilot publishes a direction {error:.1f} deg off", flush=True)
        else:
            f.check(name + ", as published", error < 1.5, f"{error:.2f} deg")
    f.healthy()


def restarted(f, driver, orientation):
    """The same pointing before and after the gimbal alone loses its power for a moment."""
    f.ready()
    f.restart()
    pointing(f, driver, orientation)


def beyond(f, orientation):
    f.ready()
    wanted, end = (-60, -25) if orientation == "inverted" else (60, 25)
    f.point(wanted, 0, False)
    f.run(6)
    reached = -math.degrees(math.asin(max(-1, min(1, f.truth()[2]))))
    # ArduPilot limits the target itself, to whole degrees, with the travel that the gimbal told it.
    f.check("goes to the end of the travel on the side that was asked for", abs(reached - end) < 1.5, f"pitch {reached:.1f} of {end}")
    f.healthy()


def stream(f, hz, camera):
    f.ready()
    f.run(8)
    f.point(-10, 45, True)
    f.run(6)
    error, got = apart(f.truth(), direction(-10, 45)), f.state["attitude_hz"]
    if camera or hz >= 25:
        f.check("vehicle state arrives", got >= (40 if camera else hz * 0.8), f"{got} Hz")
        f.check("heading reached", error < 1, f"{error:.2f} deg")
    else:
        f.check("vehicle state at the rate that was set", got <= hz + 5, f"{got} Hz")
        f.check("heading refused, and said so", error < 1 or f.state["refusal"] == NO_HEADING, f"{error:.1f} deg, refusal {f.state['refusal']}")
    f.healthy()


CASES = {f"{driver}-{side}": (driver, side, True, 50, lambda f, d=driver, s=side: pointing(f, d, s))
         for driver in ("mavlink", "siyi") for side in ("upright", "inverted")}
CASES.update({f"{driver}-{side}-restart": (driver, side, True, 50, lambda f, d=driver, s=side: restarted(f, d, s))
              for driver in ("mavlink", "siyi") for side in ("upright", "inverted")})
# Without a camera that has started, ArduPilot's SIYI driver never asks for the mounting.
CASES.update({f"siyi-{side}-alone": ("siyi", side, False, 50, lambda f, s=side: pointing(f, "siyi", s)) for side in ("upright", "inverted")})
CASES.update({f"beyond-{side}": ("mavlink", side, True, 50, lambda f, s=side: beyond(f, s)) for side in ("upright", "inverted")})
CASES.update({f"stream-{hz}-{'camera' if camera else 'alone'}": ("mavlink", "upright", camera, hz, lambda f, h=hz, c=camera: stream(f, h, c))
              for hz in (4, 10, 25, 50) for camera in (False, True)})


def main():
    options, output, names = [Path(p).resolve() for p in sys.argv[1:4]], Path(sys.argv[4]).resolve(), sys.argv[5:] or list(CASES)
    failed = []
    for name in names:
        driver, orientation, camera, hz, run = CASES[name]
        print(name, flush=True)
        flight = None
        try:
            flight = Flight(options, output / name, driver, orientation, camera, hz)
            run(flight)
            problems = flight.failures
        except Exception as error:  # noqa: BLE001
            problems = [repr(error)]
            print(f"  ERROR {error!r}", flush=True)
        finally:
            if flight:
                flight.close()
        if problems:
            failed.append(name)
    print(f"{len(names) - len(failed)} of {len(names)} cases passed" + (f", failed: {' '.join(failed)}" if failed else ""))
    return bool(failed)


if __name__ == "__main__":
    sys.exit(main())
