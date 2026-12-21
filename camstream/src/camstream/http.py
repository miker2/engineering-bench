"""The HTTP layer: access control, routes, and turning service results into responses.

Endpoints, all behind the access token:
  /                         the control page
  /stream/<id>.mjpg         live MJPEG stream
  /snapshot/<id>.jpg        one JPEG (from the live stream, or a quick grab)
  GET  /api/sources[?refresh=1]     cameras, their formats and stream status
  POST /api/streams/<id>/start      {"format", "size", "fps", "quality"}
  POST /api/streams/<id>/stop
  POST /api/streams/<id>/record/start   {"name"}, H.264 MP4
  POST /api/streams/<id>/record/stop
  GET  /api/recordings
  GET  /recordings/<file>[?download=1]  play or download, with Range support
  DELETE /api/recordings/<file>
  POST /api/urls            {"name", "url"} adds a network stream
  DELETE /api/urls/<id>

Clients send the token as "Authorization: Bearer <token>", ?token=, or the
cookie set when the page is opened with ?token=.
"""

import hmac
import http.cookies
import http.server
import json
import re
import socket
import sys
import urllib.parse
from importlib import resources

from . import mjpeg
from .service import Conflict, NotFound

COOKIE = "camstream_token"
_ID = r"([\w.-]+)"


class Handler(http.server.BaseHTTPRequestHandler):
    server_version = "camstream"
    protocol_version = "HTTP/1.1"

    ROUTES = [  # (method, path pattern, handler name)
        ("GET", r"/", "page"),
        ("GET", r"/api/sources", "sources"),
        ("POST", rf"/api/streams/{_ID}/start", "start_stream"),
        ("POST", rf"/api/streams/{_ID}/stop", "stop_stream"),
        ("POST", rf"/api/streams/{_ID}/record/start", "start_recording"),
        ("POST", rf"/api/streams/{_ID}/record/stop", "stop_recording"),
        ("GET", r"/api/recordings", "recordings"),
        ("DELETE", r"/api/recordings/([^/]+)", "delete_recording"),
        ("GET", r"/recordings/([^/]+)", "recording_file"),
        ("GET", rf"/stream/{_ID}\.mjpg", "mjpeg"),
        ("GET", rf"/snapshot/{_ID}\.jpg", "snapshot"),
        ("POST", r"/api/urls", "add_url"),
        ("DELETE", rf"/api/urls/{_ID}", "remove_url"),
    ]

    @property
    def service(self):
        return self.server.service

    def log_message(self, fmt, *args):
        if self.server.verbose:
            sys.stderr.write(f"{self.address_string()} {fmt % args}\n")

    # -- request plumbing

    def do_GET(self):
        self._handle("GET")

    def do_POST(self):
        self._handle("POST")

    def do_DELETE(self):
        self._handle("DELETE")

    def _handle(self, method):
        parsed = urllib.parse.urlsplit(self.path)
        self.query = urllib.parse.parse_qs(parsed.query)
        if not self._authorized():
            if parsed.path == "/":
                self._send(401, b"<h1>camstream</h1><p>Open the link with the access token.</p>",
                           "text/html")
            else:
                self._send_json({"error": "missing or wrong token"}, 401)
            return
        for route_method, pattern, name in self.ROUTES:
            m = re.fullmatch(pattern, parsed.path)
            if m and route_method == method:
                args = [urllib.parse.unquote(g) for g in m.groups()]
                try:
                    getattr(self, "route_" + name)(*args)
                except NotFound as e:
                    self._send_json({"error": str(e)}, 404)
                except Conflict as e:
                    self._send_json({"error": str(e)}, 409)
                except ValueError as e:
                    self._send_json({"error": str(e)}, 400)
                except (BrokenPipeError, ConnectionResetError, socket.timeout):
                    pass
                return
        self._send_json({"error": "not found"}, 404)

    def _authorized(self):
        if self.server.token is None:
            return True
        candidates = list(self.query.get("token", []))
        auth = self.headers.get("Authorization", "")
        if auth.startswith("Bearer "):
            candidates.append(auth[7:])
        cookie = http.cookies.SimpleCookie(self.headers.get("Cookie", ""))
        if COOKIE in cookie:
            candidates.append(cookie[COOKIE].value)
        token = self.server.token.encode()
        return any(hmac.compare_digest(c.encode(), token) for c in candidates)

    def _body(self):
        length = int(self.headers.get("Content-Length") or 0)
        if length > 65536:
            raise ValueError("request too large")
        try:
            body = json.loads(self.rfile.read(length) or b"{}")
        except json.JSONDecodeError:
            raise ValueError("body must be JSON")
        if not isinstance(body, dict):
            raise ValueError("body must be a JSON object")
        return body

    def _send(self, code, body, content_type, headers=()):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in headers:
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, obj, code=200):
        self._send(code, json.dumps(obj).encode(), "application/json")

    # -- routes

    def route_page(self):
        if "token" in self.query:  # remember the token, then drop it from the URL
            self.send_response(303)
            self.send_header("Set-Cookie", f"{COOKIE}={self.query['token'][0]}; Path=/; "
                             "HttpOnly; SameSite=Strict; Max-Age=31536000")
            self.send_header("Location", "/")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        page = resources.files("camstream").joinpath("static/index.html").read_bytes()
        self._send(200, page, "text/html; charset=utf-8")

    def route_sources(self):
        self._send_json(self.service.overview(rescan=bool(self.query.get("refresh"))))

    def route_start_stream(self, sid):
        self._send_json({"ok": True, "status": self.service.start_stream(sid, self._body())})

    def route_stop_stream(self, sid):
        self.service.stop_stream(sid)
        self._send_json({"ok": True})

    def route_start_recording(self, sid):
        label = str(self._body().get("name") or "")
        self._send_json({"ok": True, "recording": self.service.start_recording(sid, label)})

    def route_stop_recording(self, sid):
        self._send_json({"ok": True, "recording": self.service.stop_recording(sid)})

    def route_recordings(self):
        self._send_json({"recordings": self.service.list_recordings()})

    def route_delete_recording(self, name):
        self.service.delete_recording(name)
        self._send_json({"ok": True})

    def route_add_url(self):
        body = self._body()
        self._send_json({"ok": True, "id": self.service.add_url(body.get("name"), body.get("url"))})

    def route_remove_url(self, url_id):
        self.service.remove_url(url_id)
        self._send_json({"ok": True})

    def route_snapshot(self, sid):
        self._send(200, self.service.snapshot(sid), "image/jpeg")

    def route_mjpeg(self, sid):
        stream = self.service.live_stream(sid)
        self.send_response(200)
        self.send_header("Content-Type", mjpeg.CONTENT_TYPE)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        stream.add_viewer(1)
        try:
            seq = 0
            while stream.alive and not self.server.stopping:
                frame, new_seq = stream.wait_frame(seq, 5)
                if new_seq == seq or frame is None:
                    continue
                seq = new_seq
                self.wfile.write(mjpeg.part(frame))
                self.wfile.flush()
        finally:
            stream.add_viewer(-1)

    def route_recording_file(self, name):
        path = self.service.recording_path(name)
        size = path.stat().st_size
        byte_range = parse_range(self.headers.get("Range", ""), size)
        if byte_range == "unsatisfiable":
            self.send_response(416)
            self.send_header("Content-Range", f"bytes */{size}")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        start, end = byte_range or (0, size - 1)
        if byte_range:
            self.send_response(206)
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        else:
            self.send_response(200)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Length", str(end - start + 1))
        if "download" in self.query:
            self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
        self.end_headers()
        with open(path, "rb") as f:
            f.seek(start)
            left = end - start + 1
            while left > 0:
                chunk = f.read(min(1 << 16, left))
                if not chunk:
                    break
                self.wfile.write(chunk)
                left -= len(chunk)


def parse_range(header, size):
    """A "bytes=a-b" header as (start, end), None for the whole file, or "unsatisfiable"."""
    m = re.fullmatch(r"bytes=(\d*)-(\d*)", header.strip())
    if not m or not (m.group(1) or m.group(2)):
        return None
    if m.group(1):
        start = int(m.group(1))
        end = min(int(m.group(2)), size - 1) if m.group(2) else size - 1
    else:
        start, end = max(0, size - int(m.group(2))), size - 1
    return "unsatisfiable" if start > end or start >= size else (start, end)


class Server(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, service, token, verbose=False):
        super().__init__(address, Handler)
        self.service = service
        self.token = token  # None turns access control off
        self.verbose = verbose
        self.stopping = False
