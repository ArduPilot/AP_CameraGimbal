#!/usr/bin/env python3
"""See what our A8 gimbal firmware does, in the browser or as JSON, over USB.

    a8_ui.py                          opens the page
    a8_ui.py --simulate               the same with a simulated gimbal. No hardware is touched
    a8_ui.py status                   one JSON object: firmware, state, faults, readings
    a8_ui.py watch [--seconds N]      one JSON line per sample
    a8_ui.py record [--seconds N] [--out FILE]

NEVER RUN ON HARDWARE. SIYI's original firmware and anything unknown is refused: it is sent the version
question and nothing that could change it. Options such as --port and --simulate go before or after the command.
Exit status: 0 done, 2 refused or not found.
"""
import argparse
import http.server
import json
import os
import secrets
import signal
import subprocess
import sys
import threading
import time
import webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import a8_ui_link as gimbal_link  # noqa: E402
import a8_update as up  # noqa: E402

START_S = 600       # a simulation may have to build the firmware first


class Simulation:
    """Runs a8_ui_sim.py in the Python that has the emulator, for as long as this program lives."""

    def __init__(self, image):
        python = os.environ.get("GIMBAL_MCU_PYTHON", sys.executable)
        self.last, self.port, self.ready = {}, None, threading.Event()
        try:
            self.process = subprocess.Popen([python, "-B", os.path.join(HERE, "a8_ui_sim.py"), "--image", image],
                                            stdout=subprocess.PIPE, text=True)
        except OSError as error:
            raise up.PortUnavailable(f"Cannot run {python}: {error.strerror}. Set GIMBAL_MCU_PYTHON.") from None
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            try:
                news = json.loads(line)
            except ValueError:
                continue
            self.last.update(news)
            if "port" in news or "error" in news:
                self.port = news.get("port", self.port)
                self.ready.set()
            elif "progress" in news:
                print(news["progress"], file=sys.stderr, flush=True)
        self.last.setdefault("error", "The simulated gimbal has ended.")
        self.ready.set()

    def wait(self):
        if not self.ready.wait(START_S) or not self.port:
            self.close()
            raise up.PortUnavailable(self.last.get("error", "The simulation did not start in time."))
        return self.port

    def state(self):
        return dict(speed=self.last.get("speed"), image=self.last.get("image"), error=self.last.get("error"))

    def close(self):
        self.process.terminate()
        try:
            self.process.wait(5)
        except subprocess.TimeoutExpired:
            self.process.kill()


# --- the page --------------------------------------------------------------------------
class Server(http.server.ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, gimbal, port=0):
        self.gimbal, self.token = gimbal, secrets.token_urlsafe(24)
        with open(os.path.join(HERE, "a8_ui.html"), encoding="utf-8") as handle:
            self.page = handle.read()
        super().__init__(("127.0.0.1", port), Handler)
        self.origin = f"http://127.0.0.1:{self.server_address[1]}"
        self.url = f"{self.origin}/{self.token}/"


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = 30

    def log_message(self, *_):
        pass        # the address holds the token

    def send(self, code, body, kind="application/json", policy="default-src 'none'"):
        data = body.encode() if isinstance(body, str) else json.dumps(body).encode()
        self.send_response(code)
        for name, value in (("Content-Type", kind + "; charset=utf-8"), ("Content-Length", str(len(data))),
                            ("Cache-Control", "no-store"), ("Content-Security-Policy", policy + "; frame-ancestors 'none'"),
                            ("X-Frame-Options", "DENY"), ("X-Content-Type-Options", "nosniff"),
                            ("Referrer-Policy", "no-referrer"), ("Cross-Origin-Resource-Policy", "same-origin")):
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(data)

    def allowed(self, write):
        """Only our own page: the exact host, the token, and no other origin. Returns the path after the token."""
        server = self.server
        origins = self.headers.get_all("Origin") or []
        good = self.headers.get_all("Host") == [server.origin[7:]] and \
            (origins == [server.origin] or not origins and not write) and \
            self.headers.get("Sec-Fetch-Site", "same-origin") in ("same-origin", "none")
        first, _, rest = self.path[1:].partition("/")
        if good and secrets.compare_digest(first.encode(), server.token.encode()):
            return rest
        self.close_connection = True
        self.send(403, dict(error="refused"))
        return None

    def do_GET(self):
        rest = self.allowed(write=False)
        if rest is None:
            return
        if rest == "":
            nonce = secrets.token_urlsafe(16)
            self.send(200, self.server.page.replace("NONCE", nonce), "text/html",
                      f"default-src 'none'; script-src 'nonce-{nonce}'; style-src 'nonce-{nonce}'; connect-src 'self'; "
                      "base-uri 'none'; form-action 'none'")
        elif rest.startswith("live/") and rest[5:].isdigit():
            gimbal = self.server.gimbal
            self.send(200, dict(gimbal.snapshot(), samples=gimbal.since(int(rest[5:]))))
        else:
            self.send(404, dict(error="not found"))

    def do_POST(self):
        size = self.headers.get("Content-Length", "")
        rest = self.allowed(write=True)
        if rest is None:
            return
        if not size.isdigit() or int(size) > 1000 or self.headers.get("Content-Type") != "application/json":
            self.close_connection = True
            return self.send(400, dict(error="bad request"))
        try:
            data = json.loads(self.rfile.read(int(size)))
            if rest == "record" and isinstance(data, dict) and isinstance(data.get("on"), bool):
                self.server.gimbal.record(data["on"])
                return self.send(200, self.server.gimbal.snapshot())
            self.send(400, dict(error="bad request"))
        except ValueError:
            self.send(400, dict(error="bad request"))
        except OSError as error:
            self.send(500, dict(error=f"Cannot record: {error}"))


def serve(gimbal, options):
    server = Server(gimbal, options.http_port)
    print(json.dumps(dict(url=server.url)) if options.no_browser else
          f"The page is at {server.url}\nKeep this window open. Press Ctrl+C to end.", flush=True)
    if not options.no_browser:
        webbrowser.open(server.url)
    try:
        server.serve_forever(0.1)
    finally:
        server.server_close()
    return 0


# --- commands --------------------------------------------------------------------------
def command(gimbal, options):
    phase = gimbal.wait_settled(60 if options.simulate else 12)
    if phase != "live" or not gimbal.raw:
        shown = gimbal.snapshot()
        print(json.dumps(dict(ok=False, phase=phase, error=shown["message"], next_step=shown["next_step"],
                              firmware=shown["firmware"])))
        return 2
    if options.command == "status":
        print(json.dumps(dict(ok=True, **gimbal.snapshot())))
        return 0
    if options.command == "record":
        try:
            gimbal.record(True, options.out)
        except OSError as error:
            print(json.dumps(dict(ok=False, error=f"Cannot record: {error}")))
            return 2
        print(f"Recording to {gimbal.recorder.path}. {gimbal_link.NOTE}", file=sys.stderr)
    recorder, last, lost = gimbal.recorder, 0, False
    end = time.monotonic() + options.seconds if options.seconds else float("inf")
    try:
        while time.monotonic() < end and not lost:
            shown = gimbal.snapshot()
            lost = shown["phase"] != "live"
            for sample in gimbal.since(last) if options.command == "watch" else ():
                last = sample["n"]
                print(json.dumps(dict(sample, state=shown["info"] and shown["info"]["state"]["name"])), flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    if recorder:
        print(json.dumps(dict(ok=not lost, path=recorder.path, samples=recorder.count)))
    elif lost:
        print(json.dumps(dict(ok=False, error=gimbal.snapshot()["message"])))
    return 2 if lost else 0


def choose(options):
    """A bus for the one gimbal. Looks at the list of ports, and opens none."""
    bus = gimbal_link.real_bus(options.port)
    found = [p for p in bus.list() if up.is_candidate(p)]
    if len(found) < 2:
        return bus
    if options.command or not sys.stdin.isatty():
        raise up.PortUnavailable("Several gimbals are connected. Choose one with --port: " + ", ".join(p.path for p in found))
    for number, port in enumerate(found, 1):
        print(f"  {number}  {port.path}")
    answer = input("Several gimbals are connected. Number of the one to use: ").strip()
    if not answer.isdigit() or not 1 <= int(answer) <= len(found):
        raise up.PortUnavailable("No gimbal was chosen.")
    return gimbal_link.OnePort(found[int(answer) - 1].path, bus)


def parser():
    shared = argparse.ArgumentParser(add_help=False, argument_default=argparse.SUPPRESS)
    shared.add_argument("--port", help="serial port of the gimbal. Default: find it")
    shared.add_argument("--simulate", nargs="?", const="locked", choices=("locked", "motors"),
                        help="a simulated gimbal: the default image, or the one that may drive its motors")
    top = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter, parents=[shared])
    top.add_argument("--no-browser", action="store_true", help="only print the address of the page, as JSON")
    top.add_argument("--http-port", type=int, default=0, help="port of the page on this computer. Default: any free one")
    top.set_defaults(port=None, simulate=None, seconds=None, out=None)
    commands = top.add_subparsers(dest="command")
    commands.add_parser("status", parents=[shared], help="print one JSON object")
    watch = commands.add_parser("watch", parents=[shared], help="print one JSON line per sample")
    record = commands.add_parser("record", parents=[shared], help="save every sample to a private file")
    record.add_argument("--out", default=argparse.SUPPRESS, help=f"new file outside any repository. Default: in {gimbal_link.FOLDER}")
    for one in (watch, record):
        one.add_argument("--seconds", type=float, default=argparse.SUPPRESS)
    return top


def main(argv=None):
    top = parser()
    options = top.parse_args(argv)
    if options.port and options.simulate:
        top.error("--simulate has its own port")
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    simulation = gimbal = None
    try:
        if options.simulate:
            simulation = Simulation(options.simulate)
            bus = gimbal_link.real_bus(simulation.wait(), lock=False)
        else:
            bus = choose(options)
        gimbal = gimbal_link.Gimbal(bus, simulation and simulation.state).start()
        return command(gimbal, options) if options.command else serve(gimbal, options)
    except up.PortUnavailable as error:
        print(json.dumps(dict(ok=False, error=str(error))) if options.command else f"STOPPED: {error}")
        return 2
    except KeyboardInterrupt:
        return 0
    finally:
        if gimbal:
            gimbal.close()
        if simulation:
            simulation.close()


if __name__ == "__main__":
    sys.exit(main())
