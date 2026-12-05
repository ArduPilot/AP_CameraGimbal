#!/usr/bin/env python3
"""The Files page shows only the media area (FILE_BROWSER_ROOT in mt11-web.cpp): not the app
directory with the camera's settings, not "/", and not through a link or ".." out of the media area.
Usage: test_file_browser_root.py <RPi web host binary> <its test root>"""
import base64
import http.client
import os
import shutil
import socket
import subprocess
import sys
import time
import urllib.parse
from pathlib import Path

binary = Path(sys.argv[1]).resolve()
root = Path(sys.argv[2]).resolve()
repo = Path(__file__).resolve().parents[2]
shutil.rmtree(root, ignore_errors=True)
(root / "app").mkdir(parents=True)
(root / "mnt" / "capture").mkdir(parents=True)
shutil.copytree(repo / "web" / "webroot", root / "webroot")
(root / "app" / "web.pass").write_text("initial-password\n", encoding="utf-8")
os.chmod(root / "app" / "web.pass", 0o600)
(root / "soc-temperature").write_text("45000\n", encoding="ascii")
(root / "app" / "camera.ini").write_text("[mavlink]\n", encoding="utf-8")
(root / "app" / "rclone.conf").write_text("[gdrive]\ntoken = SECRET-TOKEN\n", encoding="utf-8")
photo = root / "mnt" / "capture" / "photo.jpg"
photo.write_bytes(b"\xff\xd8JPEG")
(root / "mnt" / "escape").symlink_to(root / "app")  # a link out of the media area
(root / "mnt" / "capture" / "escape-file").symlink_to(root / "app" / "rclone.conf")
with socket.socket() as listener:
    listener.bind(("127.0.0.1", 0))
    port = listener.getsockname()[1]


def get(path):
    headers = {"Authorization": "Basic " + base64.b64encode(b"admin:initial-password").decode()}
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
    connection.request("GET", path, headers=headers)
    response = connection.getresponse()
    result = response.status, response.read()
    connection.close()
    return result


def files(path=None):
    return get("/files" + ("?path=" + urllib.parse.quote(str(path)) if path is not None else ""))


def refused(status, body, name):
    assert status != 200 and b"SECRET-TOKEN" not in body and b"initial-password" not in body, (name, status, body[:200])


web = subprocess.Popen([str(binary), "-p", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
try:
    deadline = time.monotonic() + 5
    while True:
        try:
            status, page = files()
            break
        except OSError:
            assert web.poll() is None and time.monotonic() < deadline
            time.sleep(0.05)
    # The page starts in the media area, offers only it, and has no way up out of it.
    assert status == 200 and str(root / "mnt").encode() in page, (status, page[:200])
    assert b"data-parent=1" not in page and str(root / "app").encode() not in page and b'path=%2F"' not in page
    status, page = files(root / "mnt" / "capture")
    assert status == 200 and b"photo.jpg" in page and b"data-parent=1" in page  # a way back up to the media area
    status, body = get("/file?path=" + urllib.parse.quote(str(photo)))
    assert status == 200 and body == photo.read_bytes()

    # Nothing outside it: the root, the app directory, ".." out of the media area, and links leading out.
    for name, path in (("root", "/"), ("etc", "/etc"), ("app", root / "app"),
                       ("dotdot", str(root / "mnt") + "/../app"), ("link to directory", root / "mnt" / "escape")):
        refused(*files(path), name)
        refused(*get("/file?path=" + urllib.parse.quote(str(path))), name)
    for name, path in (("credentials", root / "app" / "rclone.conf"), ("password", root / "app" / "web.pass"),
                       ("dotdot file", str(root / "mnt" / "capture") + "/../../app/rclone.conf"),
                       ("through a link", root / "mnt" / "escape" / "rclone.conf"),
                       ("link to a file", root / "mnt" / "capture" / "escape-file")):
        for route in ("/file?download=1&path=", "/view?path="):
            refused(*get(route + urllib.parse.quote(str(path))), name)
    # /view says why: the path is outside the folders (not that the target is not a regular file).
    status, body = get("/view?path=" + urllib.parse.quote("/etc/passwd"))
    assert status == 400 and b"outside the folders" in body, body[:300]
    # A path typed in the box that is refused leaves the page where it was (the directory the form was sent from), with
    # the reason under the Open path button; with no usable "from" the page starts at the media area.
    capture = root / "mnt" / "capture"
    q = urllib.parse.quote
    status, body = get("/files?from=" + q(str(capture)) + "&path=" + q("/etc"))
    page = body.decode()
    assert status == 400 and f'name=path value="{capture}"' in page and "photo.jpg" in page, page[:400]
    assert page.index("Open path") < page.index("notice error") < page.index("outside the folders") < page.index("photo.jpg")
    assert "<h1>" in page and "Bad Request" not in page
    for query in ("?path=" + q(str(root / "app")), "?from=" + q("/etc") + "&path=" + q(str(root / "app")),
                  "?from=" + q(str(capture)) + "&path=" + q(str(capture / "missing"))):
        status, body = get("/files" + query)
        page = body.decode()
        assert status == 400 and 'name=path value="' in page and "notice error" in page and "SECRET-TOKEN" not in page, query
    assert f'name=path value="{root / "mnt"}"' in get("/files?path=" + q("/etc"))[1].decode()
    assert "notice error" not in files(capture)[1].decode()  # a good path shows no error
finally:
    web.terminate()
    web.wait(timeout=5)
print("PASS Files page: only the media area can be listed, viewed or downloaded")
