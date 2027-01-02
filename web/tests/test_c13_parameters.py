#!/usr/bin/env python3
"""A C13 config saved with the old 1080p live stream shows 720p on the Parameters page."""
import base64
import http.client
import re
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

web = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="c13-web-") as directory:
    root = Path(directory)
    (root / "web.pass").write_text("test-password\n")
    (root / "web.pass").chmod(0o600)
    (root / "camera.ini").write_text("[stream.main]\nresolution = 1920x1080\n")
    binary = root / "c13-web"
    subprocess.run(["c++", "-std=gnu++17", "-O1", "-w", "-DAPCAM_TARGET=APCAM_TARGET_C13", "-DMT11_WEB_TEST",
                    f'-DAPP_SELECTION_DIR="{root}"', f'-DAPP_DIR="{web}"', "-isystem", sys.argv[1], str(web / "mt11-web.cpp"), "-o", str(binary)], check=True)
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    server = subprocess.Popen([str(binary), "-p", str(port)])
    try:
        deadline = time.monotonic() + 10
        while True:
            try:
                connection = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                connection.request("GET", "/parameters", headers={
                    "Authorization": "Basic " + base64.b64encode(b"admin:test-password").decode()})
                response = connection.getresponse()
                break
            except OSError:
                if time.monotonic() > deadline or server.poll() is not None:
                    raise
                time.sleep(.05)
        page = response.read().decode()
        assert response.status == 200, (response.status, page[:300])
        select = re.search(r'<select[^>]*name="?main_resolution"?.*?</select>', page, re.S)
        assert select and re.search(r'<option value="1280x720" selected>', select.group()), select and select.group()
    finally:
        server.terminate()
        server.wait()
print("PASS C13 shows a saved 1080p live stream as 720p")
