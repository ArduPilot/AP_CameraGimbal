"""Tests of a8_ui.py without a browser: who is refused and what is sent, missing and old readings, recording,
and the web server's own rules. No port is opened. The stock firmware is the original code in Unicorn."""
import http.client
import json
import os
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

TOOLS = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))

import a8_loader_protocol as proto  # noqa: E402
import a8_status  # noqa: E402
import a8_ui  # noqa: E402
import a8_ui_link as ui  # noqa: E402
import a8_update as up  # noqa: E402

VERSION, BUILD = proto.build_frame(proto.CMD_VERSION), proto.build_frame(up.CMD_BUILD)


def reply(command, body):
    return proto.build_frame(command, body, device=0xD0, src=0x2E)


def version(application, loader=up.LOADER_VERSION):
    return reply(proto.CMD_VERSION, struct.pack("<II", application, loader) + b"7302212345\0\0")


OURS = {proto.CMD_VERSION: version(0x73000001),
        up.CMD_BUILD: reply(up.CMD_BUILD, up.BUILD_REPLY.pack(1, 2, 0, 1, 0x73000001, b"\x5a" * 16, 0))}


def status_reply(**changes):
    values = dict.fromkeys(a8_status.FIELDS, 0)
    values.update(layout=2, build_id=b"\x5a" * 20, uptime_ms=5000, health=0x7F, controller_state=2)
    values.update(changes)
    return reply(a8_status.COMMAND, a8_status.LAYOUT.pack(*values.values()))


def measure_reply(reads, flags=0x7F, age=3):
    return reply(a8_status.MEASURE, a8_status.SAMPLE.pack(
        1, flags, 0x3D, 4, 5000 + reads, reads, 250, 144, 4096, 8192, 1, 0, 0, 4096, 0, 65, 0, 0, *[2048] * 9,
        1400, 12400, age, reads, 0, 1, 2, 3))


class Device:
    """A scripted device, as bus and as open port. Remembers every byte that it was sent."""

    def __init__(self, answers):
        self.answers, self.sent, self.waiting, self.present, self.opened = dict(answers), b"", b"", True, 0
        self.now, self.sleep = time.monotonic, time.sleep

    def list(self):
        return [up.Port("/sim/0", "1-2", *up.USB_ID, "N32G4FR Port")] if self.present else []

    def open(self, _port):
        self.opened += 1
        return self

    def write(self, data):
        if not self.present:
            raise up.LinkLost("gone")
        self.sent += data
        if data[0] == 0xAA and len(data) > 11:
            answer = self.answers.get(data[10], b"")
            self.waiting += answer() if callable(answer) else answer

    def read(self, timeout):
        if not self.present:
            raise up.LinkLost("gone")
        if not self.waiting:
            time.sleep(min(timeout, 0.01))
        data, self.waiting = self.waiting, b""
        return data

    def close(self):
        pass


def live(**changes):
    reads = iter(range(1, 1 << 30))
    return Device({**OURS, a8_status.COMMAND: status_reply(), a8_status.MEASURE: lambda: measure_reply(next(reads)), **changes})


class Refusals(unittest.TestCase):
    def refused(self, device, mode, sent):
        gimbal = ui.Gimbal(device).start()
        try:
            self.assertEqual(gimbal.wait_settled(8), "refused")
            time.sleep(0.5)
            shown = gimbal.snapshot()
            self.assertEqual((shown["firmware"]["mode"], device.sent), (mode, sent))
            self.assertFalse(shown["control"]["available"])
            self.assertIsNone(shown["readings"])
        finally:
            gimbal.close()

    def test_stock_versions_get_one_question(self):
        for word in (0x73000409, 0x7300040C):
            self.refused(Device({**OURS, proto.CMD_VERSION: version(word)}), "stock", VERSION)

    def test_original_stock_code_is_refused(self):
        try:
            import a8_sim_unit as sim
        except ImportError as error:
            self.skipTest(str(error))
        for image in (None, sim.vendor_image()):
            unit = sim.Unit() if image is None else sim.Unit(
                sim.patch(sim.patch(sim.load_image(), sim.APP, image), sim.READY, sim.READY_WORD.to_bytes(4, "little")))
            bus, sent = sim.Bus(unit), []
            bus.on_write = lambda data: sent.append(data) or data
            found = ui.identify(ui.Link(bus, bus.open(bus.list()[0])))
            self.assertEqual((found["mode"], found.ours, sent), ("stock", False, [VERSION]))

    def test_unknown_devices(self):
        self.refused(Device({}), "unknown", VERSION * 3)
        self.refused(Device({**OURS, proto.CMD_VERSION: version(0x72000001)}), "unknown", VERSION)
        self.refused(Device({proto.CMD_VERSION: version(0x73000500)}), "unknown", VERSION + BUILD * 3)
        self.refused(Device({proto.CMD_VERSION: version(0)}), "loader", VERSION)

    def test_several_gimbals_are_never_opened(self):
        device = live()
        one = device.list()[0]
        device.list = lambda: [one, up.Port("/sim/1", "1-3", *up.USB_ID, "N32G4FR Port")]
        gimbal = ui.Gimbal(device).start()
        time.sleep(0.3)
        self.assertEqual((device.opened, gimbal.snapshot()["phase"]), (0, "searching"))
        self.assertIn("/sim/1", gimbal.snapshot()["next_step"])
        gimbal.close()


class Readings(unittest.TestCase):
    def snapshot(self, device, wait=0.4):
        gimbal = ui.Gimbal(device).start()
        self.addCleanup(gimbal.close)
        self.assertEqual(gimbal.wait_settled(5), "live")
        time.sleep(wait)
        return gimbal, gimbal.snapshot()

    def test_good_readings(self):
        gimbal, shown = self.snapshot(live())
        r = shown["readings"]
        self.assertEqual((r["fresh"], r["encoder_deg"]["yaw"], r["accel_g"][1], r["supply_v"]), (True, 90.0, 1.0, 12.4))
        self.assertEqual(shown["info"]["state"]["name"], "ready")
        numbers = [s["n"] for s in gimbal.since(2)]
        self.assertEqual(numbers[0], 3)
        self.assertEqual(numbers, sorted(set(numbers)))

    def test_missing_is_never_a_number(self):
        reads = iter(range(1, 1 << 30))
        _, shown = self.snapshot(Device({
            **OURS, a8_status.COMMAND: status_reply(health=0x01, controller_state=4, controller_faults=1 << 7 | 1 << 25),
            a8_status.MEASURE: lambda: measure_reply(next(reads), flags=0x01 | 1 << 3)}))
        r = shown["readings"]
        self.assertEqual(r["encoder_deg"], dict(yaw=90.0, roll=None, pitch=None))
        self.assertEqual([r[n] for n in ("accel_g", "gyro_dps", "temperature_c", "supply_v", "current_sense_v")], [None] * 5)
        names = [f["name"] for f in shown["info"]["faults"]]
        for name in ("AXIS_INVALID", "BIT_25", "IMU_FOUND", "ENCODER_ROLL"):
            self.assertIn(name, names)
        self.assertTrue(all(f["meaning"] and f["todo"] for f in shown["info"]["faults"]))

    def test_old_readings_are_shown_as_old(self):
        """The firmware answers, but its sensor count stands still."""
        _, shown = self.snapshot(Device({
            **OURS, a8_status.COMMAND: status_reply(), a8_status.MEASURE: lambda: measure_reply(7)}), ui.STALE_S + 0.3)
        self.assertFalse(shown["readings"]["fresh"])
        self.assertIsNone(shown["readings"]["encoder_deg"]["yaw"])

    def test_cable_gone_and_back(self):
        device = live()
        gimbal, _ = self.snapshot(device)
        device.present = False
        time.sleep(0.8)
        shown = gimbal.snapshot()
        self.assertEqual((shown["phase"], shown["readings"], shown["info"], gimbal.since(0)), ("lost", None, None, []))
        device.present, device.sent = True, b""
        self.assertEqual(gimbal.wait_settled(5), "live")
        self.assertTrue(device.sent.startswith(VERSION + BUILD), "it must be identified again")

    def test_every_fault_has_a_text(self):
        text = (TOOLS.parent / "core/types.h").read_text()
        names = [line.split(",")[0].strip() for line in
                 text.split("enum class Fault : uint8_t {")[1].split("LAST")[0].splitlines() if line.strip()]
        self.assertEqual([f[0] for f in ui.FAULTS], names)

    def test_recording(self):
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "new", "a.jsonl")
            gimbal, _ = self.snapshot(live(), 0)
            gimbal.record(True, path)
            time.sleep(0.5)
            gimbal.record(False)
            lines = [json.loads(line) for line in Path(path).read_text().splitlines()]
            self.assertIn("PRIVATE", lines[0]["note"])
            self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)
            samples = [x for x in lines if x["type"] == "sample"]
            self.assertGreater(len(samples), 3)
            self.assertTrue(all(x["time"] and x["uptime_ms"] for x in samples))
            with self.assertRaises(OSError):
                ui.Recorder(path)
        with self.assertRaises(OSError):
            ui.Recorder(str(TOOLS / "never.jsonl"))


class WebServer(unittest.TestCase):
    def setUp(self):
        self.gimbal = ui.Gimbal(live()).start()
        self.server = a8_ui.Server(self.gimbal)
        threading.Thread(target=self.server.serve_forever, args=(0.01,), daemon=True).start()
        self.host = self.server.origin[7:]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.gimbal.close()

    def ask(self, method, path, body=None, **headers):
        link = http.client.HTTPConnection("127.0.0.1", self.server.server_address[1], timeout=5)
        names = {"Host": self.host, **{k.replace("_", "-"): v for k, v in headers.items()}}
        link.request(method, path, body, names)
        answer = link.getresponse()
        data = answer.read()
        link.close()
        return answer.status, data, answer.headers

    def test_only_our_page(self):
        base, origin = f"/{self.server.token}/", self.server.origin
        self.assertEqual(self.server.server_address[0], "127.0.0.1")
        self.assertEqual(self.ask("GET", base)[0], 200)
        self.assertEqual(self.ask("GET", base + "live/0")[0], 200)
        for path, headers in (("/", {}), ("/wrong/", {}), ("/wrong/live/0", {}), ("/%ff/", {}),
                              (base, dict(Host="evil.example")), (base, dict(Host=self.host.replace("127.0.0.1", "localhost"))),
                              (base + "live/0", dict(Origin="http://evil.example")), (base + "live/0", dict(Origin="null")),
                              (base + "live/0", dict(Sec_Fetch_Site="cross-site"))):
            self.assertEqual(self.ask("GET", path, **headers)[0], 403, (path, headers))
        body, kind = b'{"on": false}', dict(Content_Type="application/json")
        self.assertEqual(self.ask("POST", base + "record", body, Origin=origin, **kind)[0], 200)
        for headers in (kind, dict(kind, Origin="http://evil.example"), dict(kind, Origin="null"),
                        dict(kind, Origin=origin, Host="evil.example")):
            self.assertEqual(self.ask("POST", base + "record", body, **headers)[0], 403, headers)
        self.assertEqual(self.ask("POST", "/wrong/record", body, Origin=origin, **kind)[0], 403)
        self.assertEqual(self.ask("POST", base + "record", body, Origin=origin, Content_Type="text/plain")[0], 400)
        self.assertEqual(self.ask("POST", base + "record", b"[" * 999, Origin=origin, **kind)[0], 400)

    def test_page_needs_no_network(self):
        _, page, headers = self.ask("GET", f"/{self.server.token}/")
        self.assertNotIn(b"http", page)
        self.assertIn("default-src 'none'", headers["Content-Security-Policy"])
        self.assertNotIn("unsafe", headers["Content-Security-Policy"])
        self.assertEqual(headers["X-Frame-Options"], "DENY")


class Commands(unittest.TestCase):
    def test_refusal_is_json_and_status_2(self):
        device = Device({**OURS, proto.CMD_VERSION: version(0x73000409)})
        with mock.patch.object(ui, "real_bus", lambda port: device), mock.patch("builtins.print") as shown:
            self.assertEqual(a8_ui.main(["status"]), 2)
        self.assertEqual(json.loads(shown.call_args[0][0])["firmware"]["mode"], "stock")
        self.assertEqual(device.sent, VERSION)

    def test_status(self):
        with mock.patch.object(ui, "real_bus", lambda port: live()), mock.patch("builtins.print") as shown:
            self.assertEqual(a8_ui.main(["status"]), 0)
        self.assertTrue(json.loads(shown.call_args[0][0])["ok"])


if __name__ == "__main__":
    unittest.main()
