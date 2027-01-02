#!/usr/bin/env python3
"""Turn the joints of the A8 gimbal by hand from a web page, over USB. For the motor-test image on a bench.

    a8_jog.py page                                   arrows and a stop button, on this computer only
    a8_jog.py turn yaw --to 160 --out FILE           turns one joint by itself, with more voltage if it gets stuck

Each joint follows a magnetic field like a stepper motor: no stabilisation, no travel limits. The bench supply
must limit the current. The motors go off 0.3 s after this program or the USB link stops.
"""
import argparse
import json
import os
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import a8_motor_test as mt  # noqa: E402
import a8_status  # noqa: E402
import a8_update as up  # noqa: E402

JOG = 4
RELEASE_S = 60  # the page lets go this long after the last press, so that no motor stays warm unnoticed


def jog(link, volts, rates):
    fields = [x for v, r in zip(volts, rates) for x in (round(v * 50), round(r))]
    return mt.request(link, struct.pack("<BBbBbBb", JOG, *fields), 2)


def open_gimbal(bus, ui):
    updater = up.Updater(bus, ui)
    info = updater.identify()
    ui.hide(info.unit_id)
    if info.mode != "replacement" or info.build[1] != up.KINDS["motor-test"]:
        updater.close()
        raise up.Stop("It is not the motor-test image.")
    return updater


class Angle:
    """Degrees since the start, over more than one turn."""

    def __init__(self):
        self.last, self.total = None, 0

    def add(self, report, axis):
        if any(report["encoders"]):  # all zero in the first report of a run: nothing was read yet
            count = report["encoders"][axis]
            if self.last is not None:
                self.total += (count - self.last + 6144 & 4095) - 2048
            self.last = count
        return self.total * mt.DEGREES


def turn(link, bus, axis, goal, volts, most, rate, samples, say):
    """Turns until the goal. Stuck for 1.5 s: 0.5 V more. Returns the degrees reached."""
    angle, at, best, since = Angle(), 0.0, 0.0, bus.now()
    way = 1 if goal > 0 else -1
    while True:
        v, r = [0.0] * 3, [0.0] * 3
        v[axis], r[axis] = volts, way * rate
        report = jog(link, v, r)
        if report["answer"]:
            raise up.Stop(f"The gimbal refused: {mt.ANSWERS[report['answer']]}.")
        if report["stage"] == "ended":
            raise up.Stop(f"The gimbal stopped: {mt.why(report)}.")
        at = angle.add(report, axis)
        samples.append(dict(report, degrees=at, time=bus.now()))
        if at * way > best + 1:
            best, since = at * way, bus.now()
        if at * way >= abs(goal):
            return at
        if bus.now() > since + 1.5:
            if volts >= most:
                return at
            volts, since = min(most, volts + 0.5), bus.now()
            say(f"  stuck at {at:+.1f} degrees, now {volts:.1f} V")
        bus.sleep(0.02)


PAGE = """<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width"><title>Gimbal control</title>
<style>body{font:18px system-ui;background:#14181d;color:#e8ecf0;max-width:640px;margin:24px auto;padding:0 16px}
button{font:inherit;font-size:24px;padding:18px 0;border:0;border-radius:10px;background:#2c3a49;color:inherit;touch-action:none;user-select:none}
button:active,button.on{background:#2f7de1}.row{display:grid;grid-template-columns:80px 1fr 130px 1fr;gap:10px;align-items:center;margin:12px 0}
.row b{text-align:center;font-variant-numeric:tabular-nums}#stop{width:100%;background:#c62f2f;font-weight:700;margin:12px 0}
label{display:block;margin:14px 0}input{width:100%}#state{min-height:3em}</style>
<h1>Gimbal control</h1><div id=rows></div><button id=stop>STOP (space)</button>
<label>Strength <output id=vo></output><input id=volts type=range min=0.5 max=4 step=0.1 value=2></label>
<label>Speed <output id=ro></output><input id=rate type=range min=5 max=90 step=5 value=30></label>
<p id=state></p><p>Hold a button to turn. Keys: left/right yaw, up/down pitch, A/D roll. A joint holds its place when you let go,
and all motors switch off after 60 seconds without a press.</p>
<script>const names=['yaw','roll','pitch'],held=[0,0,0],$=i=>document.getElementById(i);let stopped=false,busy=false;
names.forEach((n,i)=>{const r=document.createElement('div');r.className='row';r.innerHTML=`<span>${n}</span><button>&#9664;</button><b id=a${i}>-</b><button>&#9654;</button>`;
r.querySelectorAll('button').forEach((b,k)=>{const d=k?1:-1;b.onpointerdown=e=>{b.setPointerCapture(e.pointerId);held[i]=d;stopped=false;send()};
b.onpointerup=b.onpointercancel=b.onlostpointercapture=()=>{held[i]=0;send()}});$('rows').append(r)});
const keys={ArrowLeft:[0,-1],ArrowRight:[0,1],ArrowDown:[2,-1],ArrowUp:[2,1],a:[1,-1],d:[1,1]};
onkeydown=e=>{if(e.key==' '){e.preventDefault();halt();return}const k=keys[e.key];if(k){e.preventDefault();if(!e.repeat){held[k[0]]=k[1];stopped=false;send()}}};
onkeyup=e=>{const k=keys[e.key];if(k){held[k[0]]=0;send()}};onblur=()=>{held.fill(0);send()};
function halt(){held.fill(0);stopped=true;send()}$('stop').onclick=halt;
async function send(){$('vo').value=$('volts').value+' V';$('ro').value=$('rate').value+' degrees/s';
try{const r=await fetch('/jog',{method:'POST',headers:{'X-Gimbal':'1'},body:JSON.stringify({held,volts:+$('volts').value,rate:+$('rate').value,stop:stopped})});
const s=await r.json();stopped=false;s.angles.forEach((x,i)=>$('a'+i).textContent=x.toFixed(1)+'\\u00b0');$('state').textContent=s.text}catch(e){$('state').textContent='This page lost the program. The motors are off.'}}
setInterval(async()=>{if(!busy){busy=true;await send();busy=false}},100);</script>"""


class Control:
    def __init__(self, bus, ui):
        self.bus, self.ui = bus, ui
        self.lock = threading.Lock()
        self.held, self.volts, self.rate, self.stop = [0, 0, 0], 2.0, 30.0, True
        self.used, self.heard, self.pressed = [False] * 3, 0.0, 0.0
        self.angles, self.text, self.quit = [0.0] * 3, "connecting", False

    def order(self, body):
        held = [max(-1, min(1, int(x))) for x in body["held"]]
        volts, rate = float(body["volts"]), float(body["rate"])
        if len(held) != 3 or not 0.5 <= volts <= 4 or not 5 <= rate <= 90:
            raise ValueError
        with self.lock:
            self.held, self.volts, self.rate, self.heard = held, volts, rate, self.bus.now()
            if body.get("stop"):
                self.stop, self.used = True, [False] * 3
            elif any(held):
                self.stop, self.pressed = False, self.bus.now()
                self.used = [u or h != 0 for u, h in zip(self.used, held)]
            return dict(angles=self.angles, text=self.text)

    def serve(self, link, angles):
        """One step: what the page wants, to the gimbal."""
        with self.lock:
            now = self.bus.now()
            held = self.held if now < self.heard + 0.4 else [0, 0, 0]
            if now > self.pressed + RELEASE_S:
                self.stop, self.used = True, [False] * 3
            stop, used, volts, rate = self.stop, list(self.used), self.volts, self.rate
        if stop:
            report = mt.request(link, bytes([mt.STOP]), 2)
        else:
            report = jog(link, [volts if u else 0.0 for u in used], [h * rate for h in held])
        new = [a.add(report, i) for i, a in enumerate(angles)]
        on = report["stage"] in ("measure", "equal", "awake")
        text = f"Motors {'ON' if on else 'off'}. Supply {report['supply_v']:.1f} V. Board sensor {report['temperature_c']:.0f} degrees C."
        if not stop and report["answer"]:
            text += f" Refused: {mt.ANSWERS[report['answer']]}."
        elif not on and report["reasons"] & ~(1 | 2):
            text += f" The gimbal stopped: {mt.why(report)}."
            with self.lock:
                self.stop, self.used = True, [False] * 3
        with self.lock:
            self.angles, self.text = new, text

    def loop(self):
        while not self.quit:
            updater = None
            try:
                updater = open_gimbal(self.bus, self.ui)
                angles = [Angle() for _ in range(3)]
                while not self.quit:
                    self.serve(updater.link, angles)
                    self.bus.sleep(0.02)
                mt.request(updater.link, bytes([mt.STOP]), 3)
            except (up.Stop, up.LinkLost, up.PortUnavailable, OSError) as error:
                with self.lock:
                    self.stop, self.used = True, [False] * 3
                    self.text = f"No gimbal: {error}. Trying again."
                self.bus.sleep(1)
            finally:
                if updater:
                    updater.close()


def page(control, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def answer(self, code, kind, data):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def local(self):  # no other web site may steer the gimbal
            return self.headers.get("Host", "") in (f"127.0.0.1:{port}", f"localhost:{port}")

        def do_GET(self):
            ok = self.local() and self.path == "/"
            self.answer(200 if ok else 404, "text/html; charset=utf-8", PAGE.encode() if ok else b"")

        def do_POST(self):
            size = int(self.headers.get("Content-Length") or 0)
            if not self.local() or self.path != "/jog" or self.headers.get("X-Gimbal") != "1" or not 0 < size < 1000:
                return self.answer(403, "text/plain", b"")
            try:
                reply = control.order(json.loads(self.rfile.read(size)))
            except (ValueError, KeyError, TypeError):
                return self.answer(400, "text/plain", b"")
            self.answer(200, "application/json", json.dumps(reply).encode())

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def parser():
    top = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = top.add_subparsers(dest="command", required=True)
    commands.add_parser("page").add_argument("--port", type=int, default=8767)
    one = commands.add_parser("turn")
    one.add_argument("axis", choices=mt.AXES)
    one.add_argument("--to", type=float, nargs="+", required=True, help="degrees from the start, one after the other")
    one.add_argument("--volts", type=mt.volts, default=2.0)
    one.add_argument("--most", type=mt.volts, default=4.0, help="highest voltage when stuck")
    one.add_argument("--rate", type=float, default=30.0, help="degrees per second")
    one.add_argument("--out", required=True, help="new private file for all readings")
    return top


def run_turn(args, bus, ui):
    samples, reached = [], []
    updater = None
    try:
        updater = open_gimbal(bus, ui)
        at = 0.0
        for goal in args.to:
            leg = []
            try:
                if abs(goal - at) > 1:
                    at += turn(updater.link, bus, mt.AXES.index(args.axis), goal - at, args.volts, args.most, args.rate, leg, ui.say)
            finally:
                samples += leg
            reached.append(round(at, 1))
            ui.say(f"{args.axis}: asked {goal:+.0f}, reached {at:+.1f} degrees. Lowest supply {min([s['supply_v'] for s in leg], default=0):.2f} V")
        return up.OK
    except (up.Stop, up.LinkLost, up.PortUnavailable) as error:
        ui.say(f"STOPPED: {error}")
        return up.REFUSED
    finally:
        if updater:
            try:
                mt.request(updater.link, bytes([mt.STOP]), 3)
                ui.say("Motors off.")
            except (up.Stop, up.LinkLost):
                ui.say("No answer to the stop. The motors go off by themselves after 0.3 s.")
            updater.close()
        if samples:
            a8_status.write_private(args.out, dict(warning=a8_status.WARNING, axis=args.axis, reached=reached, samples=samples))


def main(argv=None):
    args = parser().parse_args(argv)
    if args.command == "turn" and os.path.lexists(args.out):
        print(f"STOPPED: {args.out} exists.")
        return up.REFUSED
    from a8_usb_serial import SystemBus
    bus, ui = SystemBus(), up.Console()
    if args.command == "turn":
        return run_turn(args, bus, ui)
    control = Control(bus, ui)
    server = page(control, args.port)
    worker = threading.Thread(target=control.loop)
    worker.start()
    print(f"Open http://127.0.0.1:{args.port}  Ctrl-C ends it and switches the motors off.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        control.quit = True
        worker.join(3)
    return up.OK


if __name__ == "__main__":
    sys.exit(main())
