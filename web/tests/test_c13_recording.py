#!/usr/bin/env python3
"""The recording player asks for the file length with HEAD; the C13 must answer it."""
import base64
import http.client
import socket
import subprocess
import sys
import tempfile
import time
import urllib.parse
from pathlib import Path

web = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="c13-web-") as directory:
    root = Path(directory)
    (root / "web.pass").write_text("test-password\n")
    (root / "web.pass").chmod(0o600)
    (root / "camera.ini").write_text("")
    video = root / "recording.ts"
    video.write_bytes(b"G" * 188 * 4)
    binary = root / "c13-web"
    subprocess.run(["c++", "-std=gnu++17", "-O1", "-w", "-DAPCAM_TARGET=APCAM_TARGET_C13", "-DMT11_WEB_TEST",
                    f'-DAPP_SELECTION_DIR="{root}"', f'-DAPP_DIR="{web}"', "-isystem", sys.argv[1],
                    str(web / "mt11-web.cpp"), "-o", str(binary)], check=True)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    server = subprocess.Popen([str(binary), "-p", str(port)])

    def request(method, path):
        connection = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        connection.request(method, path, headers={
            "Authorization": "Basic " + base64.b64encode(b"admin:test-password").decode()})
        response = connection.getresponse()
        return response.status, response.getheader("Content-Length"), response.read()

    try:
        path = "/file?" + urllib.parse.urlencode({"path": str(video)})
        deadline = time.monotonic() + 10
        while True:
            try:
                status, _, body = request("GET", path)
                break
            except OSError:
                if time.monotonic() > deadline or server.poll() is not None:
                    raise
                time.sleep(.05)
        assert status == 200 and body == video.read_bytes(), (status, body[:300])
        status, length, body = request("HEAD", path)
        assert status == 200 and int(length) == video.stat().st_size and not body, (status, length, body[:300])
        assert request("PUT", path)[0] == 405
    finally:
        server.terminate()
        server.wait()
print("PASS C13 answers HEAD for a recording")
