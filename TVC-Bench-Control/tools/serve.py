import json
import os
import socket
import threading
import uuid
from contextlib import suppress
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

SESSIONS = {}
SESSIONS_LOCK = threading.Lock()
FORWARD_TYPES = {"state", "config", "ack"}
ROOT = os.path.dirname(os.path.abspath(__file__))
TELEMETRY = ("192.168.4.1", 8767)


def json_bytes(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode("utf-8")


class ConsoleHandler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def do_GET(self):
        if urlsplit(self.path).path == "/wifi-telemetry":
            self._telemetry()
        else:
            super().do_GET()

    def _telemetry(self):
        # 浏览器的同一次连接共享一条 TCP，动作授权与续租由设备固件处理。
        try:
            device = socket.create_connection(TELEMETRY, timeout=1)
        except OSError:
            return self.send_error(503, "ESP32 unavailable")
        sid = uuid.uuid4().hex
        session = {"socket": device, "lock": threading.Lock(), "closed": False}
        with SESSIONS_LOCK: SESSIONS[sid] = session
        reader = None
        try:
            device.settimeout(None)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            first = {"type": "transport", "session": sid}
            self.wfile.write(b"data: " + json_bytes(first) + b"\n\n")
            self.wfile.flush()
            reader = device.makefile("rb")
            while True:
                line = reader.readline(2049)
                if not line or len(line) > 2048:
                    break
                try:
                    event = json.loads(line)
                    if not isinstance(event, dict) or event.get("type") not in FORWARD_TYPES:
                        continue
                    payload = json_bytes(event)
                    if len(payload) > 2048:
                        continue
                except (TypeError, ValueError):
                    continue
                self.wfile.write(b"data: " + payload + b"\n\n")
                self.wfile.flush()
        except OSError:
            pass
        finally:
            with session["lock"]:
                session["closed"] = True
                with SESSIONS_LOCK:
                    if SESSIONS.get(sid) is session:
                        del SESSIONS[sid]
                if reader is not None:
                    with suppress(Exception): reader.close()
                with suppress(OSError): device.shutdown(socket.SHUT_RDWR)
                with suppress(OSError): device.close()
                self.close_connection = True

    def do_POST(self):
        host = self.headers.get("Host")
        if not host or self.headers.get("Origin") != "http://" + host:
            return self.send_error(403, "Origin not allowed")
        path = urlsplit(self.path).path
        if path.startswith("/wifi-command/"):
            self._command(path[14:])
        elif path.startswith("/wifi-close/"):
            self._close(path[12:])
        else:
            self.send_error(404, "Not found")

    def _lookup(self, sid):
        with SESSIONS_LOCK:
            return SESSIONS.get(sid)

    def _command(self, sid):
        session = self._lookup(sid)
        if session is None:
            self.send_error(410, "Session not found")
            return
        try:
            length = int(self.headers.get("Content-Length"))
        except (TypeError, ValueError):
            return self.send_error(411, "Content-Length required")
        if length <= 0 or length > 240:
            return self.send_error(413 if length > 240 else 400, "Invalid command length")
        body = self.rfile.read(length)
        if len(body) != length or not body.endswith(b"\n") or body.count(b"\n") != 1:
            return self.send_error(400, "Invalid command")
        with session["lock"]:
            if session["closed"]:
                return self.send_error(410, "Session not found")
            try:
                session["socket"].sendall(body)
            except OSError:
                return self.send_error(503, "Device connection error")
        self.send_response(204)
        self.end_headers()

    def _close(self, sid):
        session = self._lookup(sid)
        if session is None:
            self.send_error(410, "Session not found")
            return
        with session["lock"]:
            if session["closed"]:
                return self.send_error(410, "Session not found")
            try:
                session["socket"].shutdown(socket.SHUT_RDWR)
            except OSError:
                return self.send_error(503, "Device close failed")
            session["closed"] = True
        self.send_response(204)
        self.end_headers()


if __name__ == "__main__":
    server = ThreadingHTTPServer(("127.0.0.1", 8766), partial(ConsoleHandler, directory=ROOT))
    with server:
        print("TVC Bench Control: http://127.0.0.1:8766", flush=True)
        server.serve_forever()
