"""Settings: where things live, the access token and saved network streams."""

import json
import os
import secrets
import threading
import urllib.parse
from pathlib import Path

CONFIG_DIR = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "camstream"
CONFIG_FILE = CONFIG_DIR / "config.json"
RECORDINGS_DIR = Path.home() / "Videos" / "camstream"
DEFAULT_PORT = 8090


class Config:
    """The JSON settings file: {"token": ..., "urls": [{"id", "name", "url"}]}.

    Written atomically and readable only by the owner, since it holds the
    access token and possibly stream passwords.
    """

    def __init__(self, path=CONFIG_FILE):
        self.path = Path(path)
        self._lock = threading.Lock()
        self.data = json.loads(self.path.read_text()) if self.path.exists() else {}
        self.data.setdefault("token", secrets.token_urlsafe(16))
        self.data.setdefault("urls", [])
        self.save()

    @property
    def token(self):
        return self.data["token"]

    @property
    def urls(self):
        return list(self.data["urls"])

    def add_url(self, name, url):
        entry = {"id": "url-" + secrets.token_hex(3), "name": name, "url": url}
        with self._lock:
            self.data["urls"].append(entry)
        self.save()
        return entry

    def remove_url(self, url_id):
        with self._lock:
            self.data["urls"] = [u for u in self.data["urls"] if u["id"] != url_id]
        self.save()

    def save(self):
        with self._lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(".tmp")
            fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            with os.fdopen(fd, "w") as f:
                json.dump(self.data, f, indent=2)
            os.replace(tmp, self.path)


def load_token(path=CONFIG_FILE):
    """The access token, for clients on this machine."""
    return json.loads(Path(path).read_text())["token"]


def mask_url(url):
    """Hide the password in a URL before showing it."""
    parts = urllib.parse.urlsplit(url)
    if parts.password is None:
        return url
    netloc = f"{parts.username}:***@{parts.hostname}"
    if parts.port:
        netloc += f":{parts.port}"
    return urllib.parse.urlunsplit(parts._replace(netloc=netloc))
