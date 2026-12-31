#!/usr/bin/env python3
"""Radar mode sweeps the yaw limit to limit and back, pitch level, and releases the gimbal when stopped."""
import argparse
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

from test_mavlink_parameters import connect, port, receive, stop, survey_status_path, wait_ready
from gimbal_sim import parse_mt11_private, parse_siyi
from test_sitl import request as siyi_request
from pymavlink import mavutil

M = mavutil.mavlink
ROOT = Path(__file__).resolve().parents[1]
MODE_RADAR = 2  # Survey mode with the radar pattern


class RateTap(threading.Thread):
    """Relays the camera's gimbal link and keeps every yaw/pitch rate command sent on it."""

    def __init__(self, listen, target):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', listen))
        self.target = ('127.0.0.1', target)
        self.rates = []

    def run(self):
        camera = None
        while True:
            try:
                data, peer = self.sock.recvfrom(8192)
            except ConnectionResetError:
                continue
            except OSError:
                return
            if peer == self.target:
                if camera:
                    self.sock.sendto(data, camera)
                continue
            camera = peer
            try:
                _, _, opcode, payload = parse_siyi(parse_mt11_private(data)[-1])
                if opcode == 0x07:
                    self.rates.append(struct.unpack('<2b', payload))
            except ValueError:
                pass
            self.sock.sendto(data, self.target)


def run(binary):
    with tempfile.TemporaryDirectory(prefix='radar-') as directory:
        root = Path(directory)
        cfg = root/'camera.ini'
        cfg.write_text('[mavlink]\nsystem_id=42\n[survey]\npattern=radar\nautostart=true\n')
        gp, cp, sp, up, tp = (port() for _ in range(5))
        tap = RateTap(tp, gp)
        tap.start()
        env = dict(os.environ, CAMERA_APP_BACKEND='mt11', CAMERA_APP_CONFIG=str(cfg),
                   CAMERA_APP_UART=f'udp://127.0.0.1:{tp}', CAMERA_APP_PORT=str(sp),
                   CAMERA_APP_UNIGCS_PORT=str(up), CAMERA_APP_DISCOVERY_PORT=str(port()),
                   CAMERA_APP_MAVLINK_TCP_PORT=str(cp), CAMERA_APP_MAVLINK_UDP_PORT='0',
                   CAMERA_APP_RTSP_PORT=str(port()), CAMERA_APP_RAW_THERMAL_PORT=str(port()),
                   CAMERA_APP_CAPTURE_ROOT=str(root/'capture'), CAMERA_APP_RECORD_ROOT=str(root/'record'),
                   CAMERA_APP_LOG_ROOT=str(root/'logs'), CAMERA_APP_READY_PATH=str(root/'camera.ready'))
        for key in ('CAMERA_APP_SITL_VIDEO1', 'CAMERA_APP_SITL_VIDEO2', 'CAMERA_APP_SITL_TERRAIN'):
            env.pop(key, None)
        processes = []
        link = fc = None
        status_path = survey_status_path(cfg)
        with (root/'test.log').open('w+') as log:
            try:
                processes.append(subprocess.Popen([sys.executable, str(ROOT/'sitl/gimbal_sim.py'),
                    '--port', str(gp), '--ready-file', str(root/'gimbal.ready')], stdout=log, stderr=log))
                wait_ready(root/'gimbal.ready', processes[-1])
                processes.append(subprocess.Popen([str(binary)], env=env, stdout=log, stderr=log))
                wait_ready(root/'camera.ready', processes[-1])
                link = connect(f'tcp:127.0.0.1:{cp}')
                receive(link, 'HEARTBEAT')
                fc = connect(f'tcp:127.0.0.1:{cp}')
                fc.mav.srcSystem, fc.mav.srcComponent = 42, 1

                armed = [False]

                def owner(ours=True):
                    fc.mav.heartbeat_send(M.MAV_TYPE_FIXED_WING, M.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                          M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                                          (M.MAV_MODE_FLAG_SAFETY_ARMED if armed[0] else 0), 10, M.MAV_STATE_ACTIVE)
                    fc.mav.gimbal_manager_status_send(1000, 0, 154, 42, 154 if ours else 1, 0, 0)
                    while fc.recv_match(blocking=False):
                        pass

                def command(command_id, params, expected=M.MAV_RESULT_ACCEPTED):
                    link.mav.command_long_send(42, 100, command_id, 0, *(params + [0]*(7-len(params))))
                    ack = receive(link, 'COMMAND_ACK', lambda m: m.command == command_id)
                    assert ack.result == expected, ack

                def status():
                    return json.loads(status_path.read_text()) if status_path.exists() else {}

                def state(predicate, timeout=3):
                    deadline = time.monotonic()+timeout
                    last = None
                    while time.monotonic() < deadline:
                        owner()
                        last = status()
                        if predicate(last):
                            return last
                        time.sleep(.05)
                    raise AssertionError(last)

                def attitude():
                    with socket.create_connection(('127.0.0.1', sp), 2) as sock:
                        yaw, pitch, roll = struct.unpack('<3h', siyi_request(sock, 20, 0x0d)[:6])
                    return yaw/10, pitch/10

                def parameter(name, value):
                    link.mav.param_set_send(42, 100, name.encode(), value, M.MAV_PARAM_TYPE_INT32)
                    receive(link, 'PARAM_VALUE', lambda m: m.param_id == name)

                def rate_sent(rate, since, timeout=1):
                    deadline = time.monotonic()+timeout
                    while rate not in tap.rates[since:] and time.monotonic() < deadline:
                        time.sleep(.01)
                    return rate in tap.rates[since:]

                # Leaving radar before it owns the gimbal does not stop another controller's rate.
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                time.sleep(.2)
                sent = len(tap.rates)
                fc.mav.gimbal_device_set_attitude_send(42, 154, 0, [float('nan')]*4, 0, 0, .3)
                deadline = time.monotonic()+1
                while len(tap.rates) == sent and time.monotonic() < deadline:
                    time.sleep(.01)
                assert tap.rates[sent:] and tap.rates[-1] != (0, 0), tap.rates[sent:]
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                time.sleep(.3)
                assert (0, 0) not in tap.rates[sent:], 'radar stopped a rate it did not own'

                # Radar waits for the gimbal manager, then sweeps.
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s.get('mode') == MODE_RADAR)
                state(lambda s: s['state'].startswith('radar sweeping'))

                # Left, right, left: record the yaw extremes each leg reaches.
                yaws, pitches, legs = [], [], []
                deadline = time.monotonic()+90
                while len(legs) < 3 and time.monotonic() < deadline:
                    owner()
                    yaw, pitch = attitude()
                    yaws.append(yaw)
                    pitches.append(pitch)
                    sweeping = status().get('state', '')
                    leg = 'left' if sweeping.endswith('left') else 'right' if sweeping.endswith('right') else None
                    if leg and (not legs or legs[-1][0] != leg):
                        legs.append([leg, yaw, yaw])
                    elif leg:
                        legs[-1][1] = min(legs[-1][1], yaw)
                        legs[-1][2] = max(legs[-1][2], yaw)
                    time.sleep(.05)
                assert [leg[0] for leg in legs] == ['left', 'right', 'left'], legs
                # Interior legs span (nearly) the whole range between the limits.
                # Yaw is wrapped at +-180: a jump between samples would mean the rear seam was crossed.
                assert all(abs(b-a) < 180 for a, b in zip(yaws, yaws[1:])), 'sweep crossed the rear seam'
                span = max(yaws)-min(yaws)
                assert span < 350, (min(yaws), max(yaws))
                assert span > 100, (min(yaws), max(yaws))
                assert max(abs(p) for p in pitches[len(pitches)//4:]) < 3, max(pitches, key=abs)
                assert legs[1][2]-legs[1][1] > .8*span, legs

                # A photo stops the gimbal before the capture can block, then the sweep resumes.
                owner()
                sent = len(tap.rates)
                command(M.MAV_CMD_IMAGE_START_CAPTURE, [0, 0, 1])
                assert rate_sent((0, 0), sent), 'gimbal still turning during a photo'
                state(lambda s: s['state'].startswith('radar sweeping') and tap.rates[-1][0] != 0)

                # Stopping a recording can block while its files are closed, so the gimbal stops first.
                command(M.MAV_CMD_VIDEO_START_CAPTURE, [])
                state(lambda s: tap.rates[-1][0] != 0)
                time.sleep(.5)
                sent = len(tap.rates)
                command(M.MAV_CMD_VIDEO_STOP_CAPTURE, [])
                assert rate_sent((0, 0), sent), 'gimbal still turning while a recording was closed'
                state(lambda s: s['state'].startswith('radar sweeping') and tap.rates[-1][0] != 0)

                # Another controller taking the gimbal stops the sweep.
                owner(False)
                state(lambda s: s['state'].startswith('survey paused: gimbal takeover'))
                time.sleep(.3)
                before = attitude()
                time.sleep(.4)
                assert attitude() == before, 'gimbal still moving after takeover'
                # Arming restarts a session that is paused but still in Survey mode.
                owner()
                armed[0] = True
                state(lambda s: s['state'].startswith('radar sweeping'))
                armed[0] = False
                state(lambda s: s['mode'] == 0)

                # Photo mode stops it too.
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s['state'].startswith('radar sweeping'))
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                state(lambda s: s['mode'] == 0)
                time.sleep(.3)
                before = attitude()
                time.sleep(.4)
                assert attitude() == before, 'gimbal still moving after leaving Radar'
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 3], M.MAV_RESULT_UNSUPPORTED)

                # autostart=true: arming starts the sweep, disarming stops it again.
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                state(lambda s: s['mode'] == 0)
                armed[0] = True
                state(lambda s: s['mode'] == MODE_RADAR and s['state'].startswith('radar'))
                state(lambda s: s['state'].startswith('radar sweeping'))
                # Stop survey while armed is not undone by later heartbeats.
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                state(lambda s: s['mode'] == 0)
                time.sleep(1)
                state(lambda s: s['mode'] == 0)
                armed[0] = False
                state(lambda s: s['mode'] == 0)
                # Photos already being taken at an interval carry on when arming starts the sweep.
                command(M.MAV_CMD_IMAGE_START_CAPTURE, [0, 1, 0])
                armed[0] = True
                state(lambda s: s['mode'] == MODE_RADAR)
                time.sleep(.3)
                while link.recv_match(blocking=False):
                    pass
                link.mav.command_long_send(42, 100, M.MAV_CMD_REQUEST_MESSAGE, 0,
                                           M.MAVLINK_MSG_ID_CAMERA_CAPTURE_STATUS, 0, 0, 0, 0, 0, 0)
                assert receive(link, 'CAMERA_CAPTURE_STATUS').image_interval == 1, 'arming cancelled interval photos'
                command(M.MAV_CMD_IMAGE_STOP_CAPTURE, [])
                armed[0] = False
                state(lambda s: s['mode'] == 0)
                time.sleep(.3)
                before = attitude()
                time.sleep(.4)
                assert attitude() == before, 'gimbal still moving after disarm'

                # The pitch can be set, or follow the pilot's RC channel, without pausing the sweep.
                def send_rc(rc):
                    channels = [1500]*18
                    channels[8] = rc
                    fc.mav.rc_channels_send(1000, 18, *channels, 255)

                def pitch_reached(target, rc=None):
                    deadline = time.monotonic()+12
                    while time.monotonic() < deadline:
                        owner()
                        if rc is not None:
                            send_rc(rc)
                        # A slow save can make the gimbal feedback old for a moment.
                        assert status()['state'].startswith(('radar sweeping', 'radar waiting for gimbal feedback')), status()['state']
                        pitch = attitude()[1]
                        if abs(pitch-target) < 2:
                            return
                        time.sleep(.05)
                    raise AssertionError(f'pitch {pitch}, expected {target}')

                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s['state'].startswith('radar sweeping'))
                sent = len(tap.rates)
                parameter('RADAR_PITCH', -20)
                assert (0, 0) in tap.rates[sent:], 'gimbal still turning while a setting was saved'
                pitch_reached(-20)
                # The stick moves the pitch; releasing it, or losing the signal, holds the pitch.
                parameter('RADAR_PITCH_RT', 40)
                parameter('RADAR_PITCH_CH', 9)
                pitch_reached(-45, 1000)
                send_rc(1500)
                time.sleep(.5)
                held = attitude()[1]
                assert abs(held+45) < 8, f'pitch went on to {held}'
                for rc in [1500]*20 + [0]*20:
                    pitch_reached(held, rc)
                # ArduPilot repeats the last pulse width when RC is lost, and says so in SYS_STATUS.
                receiver = M.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
                deadline = time.monotonic()+1
                while time.monotonic() < deadline:
                    owner()
                    fc.mav.sys_status_send(receiver, receiver, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
                    send_rc(1000)
                    time.sleep(.05)
                assert abs(attitude()[1]-held) < 2, f'pitch moved from {held} to {attitude()[1]} with the RC link lost'
                fc.mav.sys_status_send(receiver, receiver, receiver, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
                # A slow sweep does not make the pitch lag the stick, and run on after its release.
                parameter('RADAR_RATE', 6)
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])  # changing the rate paused it
                state(lambda s: s['state'].startswith('radar sweeping'))
                deadline = time.monotonic()+1.5
                while time.monotonic() < deadline:
                    owner()
                    send_rc(1000)
                    time.sleep(.05)
                send_rc(1500)
                time.sleep(.1)
                released = attitude()[1]
                assert released < held-15, (held, released)
                deadline = time.monotonic()+1.5
                while time.monotonic() < deadline:
                    owner()
                    send_rc(1500)
                    time.sleep(.05)
                assert abs(attitude()[1]-released) < 4, f'pitch ran on from {released} to {attitude()[1]}'
                parameter('RADAR_RATE', 0)
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s['state'].startswith('radar sweeping'))
                pitch_reached(28, 2000)  # stops at the gimbal's limit
                # The next sweep can keep the pitch the last one ended with.
                parameter('RADAR_PITCH_CH', 0)
                parameter('RADAR_PITCH', -25)
                pitch_reached(-25)
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                parameter('RADAR_PITCH_SRC', 1)
                parameter('RADAR_PITCH', 0)
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s['state'].startswith('radar sweeping'))
                for _ in range(20):
                    pitch_reached(-25)
                parameter('RADAR_PITCH_SRC', 0)
                pitch_reached(0)
                link.mav.param_set_send(42, 100, b'RADAR_PITCH', 31, M.MAV_PARAM_TYPE_INT32)
                assert receive(link, 'PARAM_VALUE', lambda m: m.param_id == 'RADAR_PITCH').param_value == 0
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                state(lambda s: s['mode'] == 0)

                # A survey started by hand keeps running on disarm, even after a paused one that arming started.
                armed[0] = True
                state(lambda s: s['state'].startswith('radar sweeping'))
                owner(False)
                state(lambda s: s['state'].startswith('survey paused: gimbal takeover'))
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s['state'].startswith('radar sweeping'))
                armed[0] = False
                deadline = time.monotonic()+1
                while time.monotonic() < deadline:
                    owner()
                    assert status()['mode'] == MODE_RADAR, 'disarming stopped a survey started by hand'
                    time.sleep(.05)
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, 0])
                state(lambda s: s['mode'] == 0)

                # A video format change waits for the recording to stop, and the sweep carries on meanwhile.
                parameter('REC_AUTOSTART', 2)
                armed[0] = True
                state(lambda s: s['state'].startswith('radar sweeping'))
                parameter('VIDEO_SUB_CODEC', 1)
                deadline = time.monotonic()+1.5
                while time.monotonic() < deadline:
                    owner()
                    assert status()['state'].startswith('radar sweeping'), status()['state']
                    time.sleep(.05)
                # On disarm the sweep stops before the recording files are closed.
                armed[0] = False
                state(lambda s: s['mode'] == 0)
                log.flush()
                lines = (root/'test.log').read_text().splitlines()
                stops = [next(i for i in range(len(lines)-1, -1, -1) if text in lines[i])
                         for text in ('survey stopped on disarm', 'recording stopped: vehicle')]
                assert stops[0] < stops[1], 'recording closed while the gimbal was sweeping'
                parameter('REC_AUTOSTART', 0)

                # Closing the app during a sweep stops the gimbal.
                command(M.MAV_CMD_SET_CAMERA_MODE, [0, MODE_RADAR])
                state(lambda s: s['state'].startswith('radar sweeping') and tap.rates[-1][0] != 0)
                stop(processes[-1])
                time.sleep(.2)
                assert tap.rates[-1] == (0, 0), 'gimbal left turning when the app closed'
                print(f'PASS radar sweeps left/right/left between the yaw limits ({min(yaws):.0f}..{max(yaws):.0f} deg) with level pitch, stops for photos, on takeover, mode change and app close, autostarts on arming and stops on disarm')
            except BaseException:
                log.flush()
                log.seek(0)
                print(log.read())
                raise
            finally:
                if link:
                    link.close()
                if fc:
                    fc.close()
                for process in reversed(processes):
                    stop(process)
                status_path.unlink(missing_ok=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=Path, default=ROOT/'build/sitl/camera-app')
    run(parser.parse_args().camera.resolve())
