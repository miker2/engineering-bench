"""Video sources: local V4L2 cameras and saved network streams."""

import os
import re
import subprocess
import threading
from dataclasses import dataclass, field
from pathlib import Path

from .config import mask_url

URL_SCHEMES = ("rtsp", "rtsps", "http", "https", "rtmp", "tcp")  # tcp: raw H.264, e.g. from rpicam-vid
_FORMAT_LINE = re.compile(r"(Raw|Compressed)\s*:\s*(\S+)\s*:[^:]*:\s*(.*)$")


@dataclass(frozen=True)
class Options:
    """How to run a stream. Empty fields mean "the source's default"."""
    format: str = ""
    size: str = ""
    fps: int = 0
    quality: int = 5  # JPEG quality scale: 2 (best) to 31

    @classmethod
    def from_dict(cls, d):
        d = d or {}
        try:
            return cls(format=str(d.get("format") or ""), size=str(d.get("size") or ""),
                       fps=int(d.get("fps") or 0),
                       quality=max(2, min(31, int(d.get("quality") or 5))))
        except (TypeError, ValueError):
            raise ValueError("fps and quality must be numbers")

    def to_dict(self):
        return {k: v for k, v in vars(self).items() if v}


@dataclass(frozen=True)
class Source:
    id: str
    kind: str          # "v4l2" or "url"
    name: str
    device: str = ""   # /dev/videoN, for v4l2
    url: str = ""      # for kind "url"; may contain a password
    bus: str = ""      # USB port, for v4l2
    formats: dict = field(default_factory=dict)  # pixel format -> sizes, largest first

    def resolve(self, opts):
        """Fill in defaults and check the options suit this source."""
        if self.kind != "v4l2":
            return Options(fps=opts.fps, quality=opts.quality)
        fmt = opts.format or next(iter(self.formats))
        if fmt not in self.formats:
            raise ValueError(f"unsupported format {fmt}")
        size = opts.size or self.formats[fmt][0]
        if size not in self.formats[fmt]:
            raise ValueError(f"unsupported size {size}")
        return Options(format=fmt, size=size, fps=opts.fps, quality=opts.quality)

    def public(self):
        """What the API shows: never the raw URL."""
        d = {"id": self.id, "kind": self.kind, "name": self.name,
             "device": self.device or mask_url(self.url)}
        if self.kind == "v4l2":
            d.update(bus=self.bus, formats=self.formats)
        return d


def parse_v4l2_formats(ffmpeg_output):
    """Parse `ffmpeg -f v4l2 -list_formats all` output into {format: [sizes]}."""
    formats = {}
    for line in ffmpeg_output.splitlines():
        m = _FORMAT_LINE.search(line)
        if not m:
            continue
        sizes = sorted(set(re.findall(r"\b\d+x\d+\b", m.group(3))),
                       key=lambda s: -int(s.split("x")[0]) * int(s.split("x")[1]))
        if sizes:
            formats[m.group(2)] = sizes
    return formats


def probe_v4l2(device):
    try:
        out = subprocess.run(
            ["ffmpeg", "-hide_banner", "-f", "v4l2", "-list_formats", "all", "-i", device],
            capture_output=True, text=True, timeout=10).stderr
    except subprocess.TimeoutExpired:
        return {}
    return parse_v4l2_formats(out)


def check_url(url):
    scheme = url.split("://", 1)[0].lower() if "://" in url else ""
    if scheme not in URL_SCHEMES:
        raise ValueError("URL must start with " + ", ".join(s + "://" for s in URL_SCHEMES))


class SourceRegistry:
    """Knows every source. Cameras are rescanned on request; URLs come from config."""

    def __init__(self, config, sysfs=Path("/sys/class/video4linux"), probe=probe_v4l2):
        self._config = config
        self._sysfs = Path(sysfs)
        self._probe = probe
        self._lock = threading.Lock()
        self._cameras = {}

    def rescan(self, busy=()):
        """Look for cameras. Ones in `busy` (streaming) keep their old details."""
        found = {}
        nodes = sorted(self._sysfs.glob("video*"), key=lambda p: int(p.name[5:]))
        for node in nodes:
            sid = node.name
            with self._lock:
                previous = self._cameras.get(sid)
            if sid in busy and previous:
                found[sid] = previous
                continue
            device = f"/dev/{sid}"
            formats = self._probe(device)
            if not formats:
                continue  # metadata nodes and the like
            usb = os.path.realpath(node / "device")
            found[sid] = Source(id=sid, kind="v4l2", name=(node / "name").read_text().strip(),
                                device=device, bus=usb.split("/")[-2] if "usb" in usb else "",
                                formats=formats)
        with self._lock:
            self._cameras = found

    def get(self, sid):
        with self._lock:
            if sid in self._cameras:
                return self._cameras[sid]
        for u in self._config.urls:
            if u["id"] == sid:
                return Source(id=u["id"], kind="url", name=u["name"], url=u["url"])
        return None

    def all(self):
        with self._lock:
            cameras = list(self._cameras.values())
        return cameras + [Source(id=u["id"], kind="url", name=u["name"], url=u["url"])
                          for u in self._config.urls]
