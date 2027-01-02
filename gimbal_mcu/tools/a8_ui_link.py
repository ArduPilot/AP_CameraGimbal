"""What a8_ui.py knows about the gimbal: find it, identify it, read it, explain it, record it.

NEVER RUN ON HARDWARE. The page and the commands use this one module. Until the firmware has said
that it is ours, nothing but the identification is sent. Stock firmware gets one question, which it
answers itself.
"""
import json
import os
import struct
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import a8_loader_protocol as proto  # noqa: E402
import a8_status  # noqa: E402
import a8_update as up  # noqa: E402

STATUS_S, MEASURE_S = 0.25, 0.05        # time between questions
STALE_S = 1.0
LOST_AFTER = 4                          # questions in a row without an answer
ADC_STALE_MS = 500
STOCK_VERSIONS = {version for version, _ in up.STOCK_IMAGES.values()}
KINDS = {number: name for name, number in up.KINDS.items()}
NO_CONTROL = "This firmware cannot be controlled over USB yet. The page only shows readings."
NOTE = ("KEEP THIS FILE PRIVATE. It holds readings of one unit, which identify that unit and belong to no "
        "other. Do not add it to a repository.")
FOLDER = os.path.expanduser("~/a8-recordings")

STATES = ("starting", "checking", "ready", "active", "fault", "waiting for an update")
STATE_TEXT = (
    "Starting. Wait a moment.",
    "Checking its sensors and calibration. This normally takes a few seconds with the gimbal held still.",
    "Ready. All checks passed.",
    "Active. The controller is running.",
    "Stopped by a fault. The list below says which.",
    "Waiting for an update.")

LOOK = "Look at the readings on this page for the sensor that is missing or jumps."
RESTART = "Cycle the power. If it comes back, save a recording and do not run the motors."
# One entry per bit of Gimbal::Fault, in its order: name, meaning, what to do
FAULTS = (
    ("CONFIG", "The controller rejected its settings or never started.", "Install a correctly built image."),
    ("TIME_REVERSED", "The clock inside the gimbal went backwards.", RESTART),
    ("TIME_EARLY", "A control step came too soon.", RESTART),
    ("DEADLINE_MISSED", "A control step came too late.", RESTART),
    ("SAMPLE_FUTURE", "A sensor reading carried a time in the future.", RESTART),
    ("SAMPLE_REVERSED", "Sensor readings arrived in the wrong order.", RESTART),
    ("SAMPLE_STALE", "No fresh sensor reading arrived.", LOOK),
    ("AXIS_INVALID", "A sensor that is needed gives no valid reading.", LOOK),
    ("NON_FINITE", "A calculation gave no usable number.", RESTART),
    ("OUT_OF_TRAVEL", "A joint is beyond its allowed travel.", "With the power off, turn it back by hand to the middle."),
    ("OVERSPEED", "A joint turned faster than allowed.", "Check that nothing pushed the camera, then cycle the power."),
    ("DRIVE", "The motor drive reported a failure.", "Check the supply voltage and the motor cables."),
    ("CONTROL", "The control calculation rejected its inputs.", RESTART),
    ("OPPOSED", "A motor pushed the joint the wrong way.", "Do not run it again before the motor direction is checked."),
    ("STALLED", "A joint was held in place.", "Remove what blocks it, or the transport lock."),
    ("TRACKING", "A joint stayed far from its target.", "Check for something in the way, and the camera's balance."),
    ("SENSOR_MISMATCH", "The measured speed and the measured angle contradict each other.", LOOK),
    ("OVERLOAD", "A motor had to push hard for too long.", "Check for something in the way, and the camera's balance."),
    ("UNCALIBRATED", "A joint lost its calibration after the checks.", RESTART))
# One entry per name of a8_status.HEALTH that must be there: meaning if it is not, what to do
PARTS = {
    "crystal": ("The crystal clock does not run.", "The board is damaged or too cold. Do not run the motors."),
    "imu_found": ("The motion sensor (IMU) does not answer.", RESTART),
    "imu_valid": ("The motion sensor (IMU) gives no valid reading.", RESTART),
    "encoder_yaw": ("The yaw angle sensor gives no valid reading.", "Check the cable to the yaw motor."),
    "encoder_roll": ("The roll angle sensor gives no valid reading.", "Check the cable to the roll motor."),
    "encoder_pitch": ("The pitch angle sensor gives no valid reading.", "Check the cable to the pitch motor.")}
CONFIG_ERRORS = ("none", "no axes", "timing", "algorithm period", "settings for an absent axis", "wrong kind of drive",
                 "missing input", "travel", "axis limits", "gains for another controller", "gain value", "protection")


class Identity(dict):
    ours = property(lambda self: self["mode"] == "replacement")


def identify(link):
    """Ask what runs, with as few questions as possible. Stock and the loader get only the first."""
    def result(mode, message, next_step="", **more):
        return Identity(mode=mode, message=message, next_step=next_step, **more)
    reply = link.ask_plain(proto.CMD_VERSION, lambda p: len(p) == 20)
    if reply is None:
        return result("unknown", "The device does not answer the version question, so nothing else was sent.",
                      "Check that it is the gimbal and that it has power.")
    application, loader = struct.unpack_from("<II", reply)
    if {word >> 24 for word in (application, loader) if word} != {up.PRODUCT_CODE}:
        return result("unknown", "This is not an A8 mini, so nothing else was sent.", "Connect the right device.")
    version = up.version_text(application)
    if not application:
        return result("loader", "The gimbal waits in its factory loader. No firmware is running.",
                      "Run: a8_update.py identify", version=up.version_text(loader))
    if version in STOCK_VERSIONS:
        return result("stock", f"This gimbal runs SIYI's original firmware {version}. This page is only for our own "
                      "firmware, so nothing else was sent.", "Install our firmware first: gimbal_mcu/docs/install.md",
                      version=version)
    build = link.ask_plain(up.CMD_BUILD, lambda p: len(p) == up.BUILD_REPLY.size and p[0] == 1)
    if build is None:
        return result("unknown", f"The gimbal runs version {version} and did not say that it is our firmware. "
                      "Nothing else was sent.", "Run: a8_update.py identify", version=version)
    _, kind, motors, _, _, build_id, _ = up.BUILD_REPLY.unpack(build)
    return result("replacement", "Our firmware.", version=version, kind=KINDS.get(kind, f"kind {kind}"),
                  motors_locked=not motors, build_id=build_id.hex(),
                  unit_id=reply[8:20].rstrip(b"\0").decode("ascii", "replace"))


class Link(up.Link):
    def ask_plain(self, command, accept, attempts=3):
        """As ask(), but sends nothing but the question."""
        for _ in range(attempts):
            self.handle.write(proto.build_frame(command))
            reply = self.wait(command, accept, 0.5)
            if reply is not None:
                return reply
        return None


class OnePort:
    """A bus with one named port, which the owner chose or the simulation made."""

    def __init__(self, path, bus):
        self.path, self.bus = path, bus
        self.now, self.sleep, self.open = bus.now, bus.sleep, bus.open

    def list(self):
        return [up.Port(self.path, self.path, *up.USB_ID, up.USB_PRODUCT)] if os.path.exists(self.path) else []


def real_bus(path=None, lock=True):
    """The serial code. A simulation takes no lock, because no gimbal is involved."""
    from a8_usb_serial import SerialHandle, SystemBus
    if lock:
        bus = SystemBus()
    else:
        bus = object.__new__(SystemBus)
        assert path and path.startswith("/dev/pts/"), "a simulation is always a pseudo-terminal"
        bus.open = lambda port: SerialHandle(port.path)
    return OnePort(path, bus) if path else bus


def readings(raw, age_s):
    """Plain numbers, with None for everything that is missing or old."""
    if raw is None:
        return None
    flags, fresh = set(raw["flags"]), age_s < STALE_S
    imu = fresh and "imu_valid" in flags
    power = fresh and "adc_running" in flags and raw["adc_age_ms"] < ADC_STALE_MS
    return dict(
        fresh=fresh, uptime_s=raw["uptime_ms"] / 1000,
        encoder_deg={axis: round(raw["encoder_counts"][axis] * 360 / 16384, 2)
                     if fresh and "encoder_" + axis in flags else None for axis in a8_status.AXES},
        accel_g=raw["accel_g"] if imu else None, gyro_dps=raw["gyro_dps"] if imu else None,
        temperature_c=raw["temperature_c"] if imu else None, supply_v=raw["supply_v"] if power else None,
        current_sense_v=raw["current_sense_v"] if power else None)


def explain(status):
    """State, faults and missing parts of one status reply, in plain words."""
    number = status["controller_state"]
    known = number < len(STATES)
    faults = [dict(name=name, meaning=meaning, todo=todo) for bit, (name, meaning, todo) in enumerate(FAULTS)
              if status["controller_faults"] >> bit & 1]
    faults += [dict(name=f"BIT_{bit}", meaning="A fault that this tool does not know.", todo="Update this tool.")
               for bit in range(len(FAULTS), 32) if status["controller_faults"] >> bit & 1]
    if status["config_error"]:
        number_of = status["config_error"]
        text = CONFIG_ERRORS[number_of] if number_of < len(CONFIG_ERRORS) else f"number {number_of}"
        faults.append(dict(name="SETTINGS", meaning=f"The controller rejected its settings: {text}.",
                           todo="Install a correctly built image."))
    settled = status["uptime_ms"] > 2000
    parts = [dict(name=name.upper(), meaning=meaning, todo=todo) for name, (meaning, todo) in PARTS.items()
             if settled and name not in status["health"]]
    if status["fault_count"]:
        parts.append(dict(name="CRASH", meaning=f"The firmware has crashed {status['fault_count']} times since power-up.",
                          todo="Save the output of: a8_ui.py status"))
    if number == 1 and status["uptime_ms"] > 15000:
        parts.append(dict(name="CHECKS", meaning="The start checks have not passed for a while.",
                          todo="Keep the gimbal still. If that does not help, its calibration may be missing."))
    return dict(state=dict(number=number, name=STATES[number] if known else f"state {number}",
                           text=STATE_TEXT[number] if known else "This tool does not know this state."),
                faults=faults + parts, healthy="healthy" in status["health"] and not faults and not parts,
                motors_active="motors_active" in status["health"],
                links={name: status[name] for name in a8_status.LINKS})


class Recorder:
    """Every sample as one JSON line, in a new file that only this user can read."""

    def __init__(self, path=None):
        path = os.path.abspath(os.path.expanduser(path or os.path.join(FOLDER, time.strftime("a8-%Y%m%d-%H%M%S.jsonl"))))
        folder = os.path.dirname(path)
        if not os.path.isdir(folder):
            os.makedirs(folder, mode=0o700)
        inside = subprocess.run(["git", "-C", folder, "rev-parse", "--is-inside-work-tree"], capture_output=True, text=True) \
            if any(os.access(os.path.join(p, "git"), os.X_OK) for p in os.get_exec_path()) else None
        if inside and inside.stdout.strip() == "true":
            raise OSError(f"{folder} is in a git repository. Choose a folder outside it.")
        self.file = os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w", encoding="utf-8")
        self.path, self.count, self.lock = path, 0, threading.Lock()

    def write(self, kind, **data):
        with self.lock:
            if not self.file.closed:
                self.file.write(json.dumps(dict(type=kind, time=round(time.time(), 4), **data)) + "\n")
                self.count += kind == "sample"

    def close(self):
        with self.lock:
            self.file.close()


class Gimbal:
    """Keeps one connection, in a thread of its own. snapshot() and since() may be called from any other."""

    HISTORY = 1200

    def __init__(self, bus, simulated=None):
        self.bus, self.simulated = bus, simulated
        self.lock, self.news = threading.RLock(), threading.Condition()
        self.phase, self.message, self.next_step, self.port = "searching", "Looking for the gimbal.", "", None
        self.identity, self.status, self.raw, self.raw_at, self.count = None, None, None, 0.0, 0
        self.samples, self.recorder, self.link = [], None, None
        self.ending = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def close(self):
        self.ending.set()
        self.thread.join(5)
        self.record(False)

    # For other threads
    def snapshot(self):
        with self.lock:
            age = time.monotonic() - self.raw_at if self.raw else None
            live = self.phase == "live"
            info = explain(self.status) if live and self.status else None
            return dict(phase=self.phase, message=self.message, next_step=self.next_step, port=self.port,
                        firmware=self.identity, info=info,
                        readings=readings(self.raw, age) if live else None,
                        age_s=None if age is None else round(age, 2),
                        control=dict(available=False, reason=NO_CONTROL if live else self.message),
                        recording=dict(path=self.recorder.path, samples=self.recorder.count) if self.recorder else None,
                        simulated=self.simulated() if self.simulated else None)

    def since(self, number):
        """Samples after that number, for the graphs."""
        with self.lock:
            return [s for s in self.samples if s["n"] > number]

    def wait_settled(self, timeout):
        """Until there are readings or a refusal. Returns the phase."""
        with self.news:
            self.news.wait_for(lambda: self.phase == "refused" or self.phase == "live" and self.raw and self.status, timeout)
        return self.phase

    def record(self, on, path=None):
        with self.lock:
            if on and not self.recorder:
                recorder = Recorder(path)
                recorder.write("header", note=NOTE, firmware=self.identity, simulated=bool(self.simulated))
                self.recorder = recorder
            elif not on and self.recorder:
                self.recorder.close()
                self.recorder = None

    # The thread
    def _say(self, phase, message, next_step=""):
        with self.lock:
            if self.recorder and phase != self.phase:
                self.recorder.write("event", phase=phase, message=message)
            self.phase, self.message, self.next_step = phase, message, next_step
            if phase != "live":
                self.raw = self.status = None
                self.samples = []
        with self.news:
            self.news.notify_all()

    def _run(self):
        seen = False
        while not self.ending.is_set():
            handle = None
            try:
                ports = [p for p in self.bus.list() if up.is_candidate(p)]
                if len(ports) != 1:
                    self._say("lost" if seen else "searching", f"{len(ports)} gimbals are connected." if ports else
                              "The connection to the gimbal was lost." if seen else "No gimbal was found on USB.",
                              "Start again with --port and one of: " + ", ".join(p.path for p in ports) if ports else
                              "Check the cable and the gimbal's power. This page connects again by itself.")
                    self.ending.wait(0.5)
                    continue
                with self.lock:
                    self.port = ports[0].path
                handle = self.bus.open(ports[0])
                link = Link(self.bus, handle)
                self._say("identifying", "Asking the gimbal what it runs.")
                identity = identify(link)
                with self.lock:
                    self.identity = identity
                if not identity.ours:
                    self._say("refused", identity["message"], identity["next_step"])
                    while not self.ending.is_set():     # only listens, so that a new device is noticed
                        handle.read(0.25)
                    continue
                seen = True
                self._say("live", identity["message"])
                self._poll(link)
            except up.PortUnavailable as error:
                self._say("searching", str(error), "This page tries again by itself.")
            except up.LinkLost:
                self._say("lost", "The connection to the gimbal was lost.",
                          "Check the cable and the gimbal's power. This page connects again by itself.")
            except Exception as error:      # a thread that ends silently would leave old readings on the page
                self._say("lost", f"This tool failed: {type(error).__name__}: {error}", "Start it again.")
            finally:
                if handle:
                    handle.close()
            self.ending.wait(0.5)

    def _poll(self, link):
        next_status, missed = 0.0, 0
        while not self.ending.is_set():
            began = time.monotonic()
            if began >= next_status:
                next_status = began + STATUS_S
                reply = link.ask(proto.build_frame(a8_status.COMMAND), a8_status.COMMAND,
                                 lambda p: len(p) == a8_status.LAYOUT.size and p[0] == 2, attempts=1)
                missed = missed + 1 if reply is None else 0
                if reply is not None:
                    status = a8_status.unpack(reply)
                    with self.lock:
                        changed = self.status is None or status["controller_state"] != self.status["controller_state"]
                        self.status = status
                        if self.recorder:
                            self.recorder.write("status", **status)
                    if changed:
                        with self.news:
                            self.news.notify_all()
            reply = link.ask(proto.build_frame(a8_status.MEASURE), a8_status.MEASURE,
                             lambda p: len(p) == a8_status.SAMPLE.size and p[0] == 1, attempts=1)
            missed = missed + 1 if reply is None else 0
            if missed >= LOST_AFTER:
                raise up.LinkLost("no answers")
            if reply is not None:
                raw = a8_status.sample(reply)
                with self.lock:
                    # the same sensor count again is an old reading, whatever the time of the answer
                    if self.raw is None or raw["sensor_reads"] != self.raw["sensor_reads"]:
                        self.raw_at = time.monotonic()
                    self.raw, self.count = raw, self.count + 1
                    values = readings(raw, time.monotonic() - self.raw_at)
                    self.samples = self.samples[-self.HISTORY:] + [dict(n=self.count, **values)]
                    if self.recorder:
                        self.recorder.write("sample", **raw)
                with self.news:
                    self.news.notify_all()
            self.ending.wait(max(0.0, MEASURE_S - (time.monotonic() - began)))
