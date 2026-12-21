"""A client for camstream's HTTP API, for scripts and other programs.

    from camstream import CamstreamClient
    cam = CamstreamClient()                  # local server, token from config
    cam.ensure_streaming("video4")
    jpeg = cam.snapshot("video4")
    with cam.recording("video4", "servo-test") as rec:
        ...                                  # rec["file"] once it has stopped
"""

import contextlib
import json
import urllib.error
import urllib.parse
import urllib.request

from .config import CONFIG_FILE, DEFAULT_PORT, load_token


class CamstreamError(Exception):
    def __init__(self, status, message):
        super().__init__(f"{status}: {message}")
        self.status = status


class CamstreamClient:
    def __init__(self, base_url=f"http://127.0.0.1:{DEFAULT_PORT}", token=None, timeout=20):
        self.base_url = base_url.rstrip("/")
        self.token = token if token is not None else load_token(CONFIG_FILE)
        self.timeout = timeout

    def _request(self, method, path, body=None):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.base_url + path, data=data, method=method, headers={
            "Authorization": f"Bearer {self.token}", "Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                return resp.read(), resp.headers.get_content_type()
        except urllib.error.HTTPError as e:
            try:
                message = json.loads(e.read()).get("error", e.reason)
            except ValueError:
                message = e.reason
            raise CamstreamError(e.code, message) from None

    def _json(self, method, path, body=None):
        return json.loads(self._request(method, path, body)[0])

    # -- sources and streams

    def sources(self, rescan=False):
        """{"sources": [...], "streams": {id: status}}"""
        return self._json("GET", "/api/sources" + ("?refresh=1" if rescan else ""))

    def status(self, source_id):
        """The stream's status, or None if it isn't running."""
        return self.sources()["streams"].get(source_id)

    def start(self, source_id, **options):
        """Start (or restart) a stream. Options: format, size, fps, quality."""
        return self._json("POST", f"/api/streams/{source_id}/start", options)["status"]

    def stop(self, source_id):
        self._json("POST", f"/api/streams/{source_id}/stop", {})

    def ensure_streaming(self, source_id, **options):
        """Start the stream unless it's already running; leaves running settings alone."""
        status = self.status(source_id)
        if status and status["state"] in ("starting", "live"):
            return status
        return self.start(source_id, **options)

    def snapshot(self, source_id):
        """The latest frame as JPEG bytes."""
        return self._request("GET", f"/snapshot/{source_id}.jpg")[0]

    def stream_url(self, source_id):
        """Live MJPEG URL (with the token), e.g. for OpenCV or ffplay."""
        return f"{self.base_url}/stream/{source_id}.mjpg?token={urllib.parse.quote(self.token)}"

    # -- recording

    def start_recording(self, source_id, name=None):
        body = {"name": name} if name else {}
        return self._json("POST", f"/api/streams/{source_id}/record/start", body)["recording"]

    def stop_recording(self, source_id):
        return self._json("POST", f"/api/streams/{source_id}/record/stop", {})["recording"]

    @contextlib.contextmanager
    def recording(self, source_id, name=None):
        """Record for the duration of a with-block. Yields a dict that gets the
        final details (file, frames, seconds) when the block ends."""
        info = dict(self.start_recording(source_id, name))
        try:
            yield info
        finally:
            info.update(self.stop_recording(source_id))

    def recordings(self):
        return self._json("GET", "/api/recordings")["recordings"]

    def delete_recording(self, name):
        self._json("DELETE", f"/api/recordings/{urllib.parse.quote(name)}")

    # -- network streams

    def add_url(self, url, name=""):
        return self._json("POST", "/api/urls", {"name": name, "url": url})["id"]

    def remove_url(self, url_id):
        self._json("DELETE", f"/api/urls/{url_id}")
