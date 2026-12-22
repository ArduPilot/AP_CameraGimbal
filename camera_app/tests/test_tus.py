#!/usr/bin/env python3
"""Runs tests/test_tus against a fake tus 1.0 file server (AP_Cloud's behaviour) on loopback TLS. It keeps files and
upload sessions in memory and models what a client has to cope with: a chunk applied but never acknowledged, a chunk lost,
an expired session, a SHA-256 mismatch (the session is dropped), an upload that finished but whose answer was lost,
429/5xx replies, a refused token and a blocked file type. The test steers failures through GET /__control?... and reads the
stored files with GET /__control?state=1. Usage: test_tus.py <path to the test_tus binary>"""
import base64
import hashlib
import http.server
import json
import os
import sys
import tempfile
import threading
import urllib.parse

import test_gdrive as base

lock = threading.Lock()
state = {}
TOKEN = "apfs_testtoken"


def reset():
    state.clear()
    state.update(files={}, sessions={}, counter=0, error500=0, error500_patch=0, ratelimit=0, drop_before=0, drop_after=0,
                 drop_final=0, corrupt=0, expire=0, stats=0, creates=0, echo_id=0, relative=0, plain=0, head_lie=0, echo_auth=0, lookup_reply=0, echo_size=0, options_unsupported=0)


reset()


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def reply(self, status, obj=None, raw=None, headers=()):
        body = raw if raw is not None else (json.dumps(obj).encode() if obj is not None else b"")
        self.send_response(status)
        if body:
            self.send_header("Content-Type", "application/json")
        for name, value in headers:
            self.send_header(name, value)
        if status != 204:
            self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body and self.command != "HEAD":
            self.wfile.write(body)

    def path_only(self):
        path = urllib.parse.urlparse(self.path).path
        return path[3:] if path.startswith("/fs/") else path  # the server may live below a path prefix

    def authorized(self):
        if self.headers.get("Authorization") != "Bearer " + TOKEN:
            detail = "invalid or revoked upload token" + (" (got %s)" % self.headers.get("Authorization") if state["echo_auth"] else "")
            self.reply(401, {"detail": detail})
            return False
        if self.headers.get("Tus-Resumable") != "1.0.0" and self.command != "GET":
            self.reply(412, {"detail": "this server speaks tus 1.0.0"}, headers=[("Tus-Version", "1.0.0")])
            return False
        if state["error500"] > 0:
            state["error500"] -= 1
            self.reply(500, {"detail": "server"})
            return False
        if state["ratelimit"] > 0:
            state["ratelimit"] -= 1
            self.reply(429, {"detail": "slow down"}, headers=[("Retry-After", "1")])
            return False
        return True

    def hang_up(self):
        self.close_connection = True
        self.connection.shutdown(2)

    def do_GET(self):
        url = urllib.parse.urlparse(self.path)
        query = urllib.parse.parse_qs(url.query)
        with lock:
            if url.path == "/__control":
                if "state" in query:
                    lines = ["%s|%d|%s" % (path, len(data), digest) for path, data, digest in state["files"].values()]
                    return self.reply(200, raw="\n".join(sorted(lines)).encode())
                if "counts" in query:
                    return self.reply(200, raw=("stats=%d creates=%d" % (state["stats"], state["creates"])).encode())
                if "reset" in query:
                    reset()
                if "pending" in query:  # faults that were set and never happened
                    return self.reply(200, raw=str(sum(state[k] for k in ("error500", "error500_patch", "ratelimit", "drop_before",
                                                                        "drop_after", "drop_final", "corrupt", "expire"))).encode())
                for key in ("error500", "error500_patch", "ratelimit", "drop_before", "drop_after", "drop_final", "corrupt", "expire",
                            "echo_id", "relative", "plain", "head_lie", "echo_auth", "lookup_reply", "echo_size", "options_unsupported"):
                    if key in query:
                        state[key] = int(query[key][0])
                return self.reply(200, {})
            if not self.authorized():
                return
            path = urllib.parse.unquote(self.path_only())
            if path.startswith("/api/v1/files/"):
                state["stats"] += 1
                entry = state["files"].get(path[len("/api/v1/files/"):].lower())
                if state["lookup_reply"] == 6:
                    return self.reply(200, {"echo": {"size": state["echo_size"], "sha256": query["sha256"][0]}})
                if not entry:
                    return self.reply(404, {"detail": "file not found"})
                obj = {"size": len(entry[1]), "sha256": entry[2], "file_id": 1}
                raw = json.dumps(obj).encode()
                mode = state["lookup_reply"]
                if mode == 1:
                    raw = raw[:-1] + b', "size": 0}'
                elif mode == 2:
                    raw += b' {}'
                elif mode == 3:
                    raw += b' ' * 4096
                elif mode == 4:
                    raw = b'{"name":"size", "size" \t\r\n: ' + str(len(entry[1])).encode() + b', "sha256":"' + entry[2].encode() + b'"}'
                elif mode == 5:
                    raw = raw[:-1] + b', "sha\\u003256": "wrong"}'
                return self.reply(200, raw=raw)
            self.reply(404, {"detail": "no such path"})

    def do_OPTIONS(self):
        with lock:
            if state["options_unsupported"]:
                return self.reply(501)
            if self.authorized():
                self.reply(204, headers=[("Tus-Version", "1.0.0")])

    def metadata(self):
        out = {}
        for item in self.headers.get("Upload-Metadata", "").split(","):
            key, _, value = item.strip().partition(" ")
            if key:
                out[key] = base64.b64decode(value).decode()
        return out

    def do_POST(self):
        with lock:
            if not self.authorized():
                return
            path = self.path_only()
            if path not in ("/api/v1/uploads", "/custom/uploads"):
                return self.reply(404, {"detail": "no such path"})
            md = self.metadata()
            name, folder = md.get("filename", ""), md.get("folder", "")
            if not name or not folder:
                return self.reply(400, {"detail": "Upload-Metadata needs a filename and a folder"})
            if name.lower().endswith(".exe"):
                return self.reply(415, {"detail": "this file type is not accepted"})
            size = int(self.headers["Upload-Length"])
            state["creates"] += 1
            state["counter"] += 1
            sid = "s%d" % state["counter"]
            if size == 0:
                self.store(folder + "/" + name, b"")
                return self.reply(201, headers=[("Location", "https://%s/api/v1/uploads/%s" % (self.headers["Host"], sid)), ("Upload-Offset", "0"),
                                                ("X-File-Id", "7")])
            state["sessions"][sid] = {"url_path": path + "/" + sid, "data": bytearray(), "size": size, "folder": folder, "name": name, "sha256": md.get("sha256", "")}
            forms = {1: "uploads/", 2: "./uploads/", 3: "../v1/uploads/"}  # all relative to /api/v1/uploads
            foreign = "https://evil.example/api/v1/uploads/" + sid
            location = foreign if state["relative"] == 9 else forms[state["relative"]] + sid if state["relative"] in forms and path == "/api/v1/uploads" else "https://%s%s/%s" % (self.headers["Host"], path, sid)
            if state["relative"] == 4:
                location = location.replace("https://localhost:", "https://localhost.:")
            if state["relative"] in (5, 6) and path == "/api/v1/uploads":
                location = "uploads/" + sid + ("/." if state["relative"] == 5 else "/child/..?upload=1")
                state["sessions"][sid]["url_path"] += "/"
            self.reply(201, headers=[("Location", location), ("Upload-Offset", "0")])

    def store(self, path, data):
        digest = hashlib.sha256(bytes(data)).hexdigest()
        state["files"][path.lower()] = (path, bytes(data), digest)

    def session(self):
        sid = self.path_only().rstrip("/").rsplit("/", 1)[-1]
        if state["expire"] > 0 and sid in state["sessions"]:
            state["expire"] -= 1
            del state["sessions"][sid]
        s = state["sessions"].get(sid)
        if s is not None and self.path_only().split("?")[0] != s["url_path"]:
            return sid, None  # the client must use the session's full address, not just its last segment
        return sid, s

    def do_HEAD(self):
        with lock:
            if not self.authorized():
                return
            sid, s = self.session()
            if s is None:
                return self.reply(404)
            self.reply(204 if state["plain"] else 200, headers=[("Upload-Offset", str(s["size"] if state["head_lie"] else len(s["data"]))), ("Upload-Length", str(s["size"])),
                                                              ("Cache-Control", "no-store")])

    def do_PATCH(self):
        length = int(self.headers.get("Content-Length", 0))
        with lock:
            drop_before = state["drop_before"] > 0
            if drop_before:
                state["drop_before"] -= 1
        if drop_before:
            self.rfile.read(length)  # take the data, apply nothing, and vanish
            return self.hang_up()
        data = self.rfile.read(length)
        with lock:
            if state["error500_patch"] > 0:
                state["error500_patch"] -= 1
                return self.reply(500, {"detail": "server"})
            if not self.authorized():
                return
            if self.headers.get("Content-Type") != "application/offset+octet-stream":
                return self.reply(415, {"detail": "Content-Type must be application/offset+octet-stream"})
            sid, s = self.session()
            if s is None:
                return self.reply(404, {"detail": "upload not found or expired"})
            if int(self.headers["Upload-Offset"]) != len(s["data"]):
                return self.reply(409, {"detail": "Upload-Offset must be %d" % len(s["data"])})
            if len(s["data"]) + len(data) > s["size"]:
                return self.reply(413, {"detail": "more data than Upload-Length"})
            s["data"].extend(data)
            if len(s["data"]) < s["size"]:
                if state["drop_after"] > 0:
                    state["drop_after"] -= 1  # applied, but the reply is lost
                    return self.hang_up()
                # echo_id: a server that names the file at creation and repeats the ID on every answer
                return self.reply(204, headers=[("Upload-Offset", str(len(s["data"]))), *([("X-File-Id", "7")] if state["echo_id"] else [])])
            digest = hashlib.sha256(bytes(s["data"])).hexdigest()
            if state["corrupt"] > 0 or (s["sha256"] and digest != s["sha256"]):
                state["corrupt"] = max(0, state["corrupt"] - 1)
                del state["sessions"][sid]  # a mismatch discards the upload
                return self.reply(422, {"detail": "sha256 mismatch; partial upload discarded"})
            self.store(s["folder"] + "/" + s["name"], s["data"])
            del state["sessions"][sid]
            if state["drop_final"] > 0:
                state["drop_final"] -= 1  # stored, but the answer is lost
                return self.hang_up()
            self.reply(204, headers=[("Upload-Offset", str(s["size"])), *([] if state["plain"] else [("X-File-Id", "7")])])


def main():
    binary = os.path.abspath(sys.argv[1])
    with tempfile.TemporaryDirectory() as directory:
        server, cert = base.start_server(directory, Handler)
        import subprocess
        result = subprocess.run([binary, str(server.server_address[1]), cert, directory], timeout=300)
        server.shutdown()
        return result.returncode


if __name__ == "__main__":
    sys.exit(main())
