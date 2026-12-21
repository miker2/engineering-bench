"""Recording live streams to H.264 MP4, and the folder recordings live in."""

import datetime
import re
import subprocess
import threading
import time
from pathlib import Path

from . import ffmpeg

_SAFE_NAME = re.compile(r"[\w.-]+\.mp4")


class Recorder:
    """Feeds a stream's frames to an H.264 encoder until stopped.

    `stream` needs .seq, .alive and .wait_frame(last_seq, timeout), as
    stream.Stream provides. The live view is unaffected.
    """

    def __init__(self, stream, path, command=ffmpeg.h264_from_jpegs):
        self.path = Path(path)
        self._stream = stream
        self._started = time.time()
        self._frames = 0
        self._error = ""
        self._stopping = threading.Event()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._proc = subprocess.Popen(command(self.path), stdin=subprocess.PIPE,
                                      stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        seq = self._stream.seq
        try:
            while not self._stopping.is_set() and self._stream.alive:
                frame, new_seq = self._stream.wait_frame(seq, 1)
                if new_seq == seq or frame is None:
                    continue
                seq = new_seq
                self._proc.stdin.write(frame)
                self._frames += 1
        except OSError:  # the encoder died
            self._error = self._proc.stderr.read().decode(errors="replace").strip()
        finally:
            try:
                self._proc.stdin.close()
            except OSError:
                pass
            try:
                self._proc.wait(15)
            except subprocess.TimeoutExpired:
                self._proc.kill()
            self._proc.stderr.close()

    def stop(self):
        self._stopping.set()
        self._thread.join(20)
        return self.info()

    @property
    def active(self):
        return self._thread.is_alive()

    def info(self):
        return {"file": self.path.name, "frames": self._frames, "active": self.active,
                "seconds": round(time.time() - self._started, 1), "error": self._error}


class RecordingStore:
    """The recordings folder. Only plain *.mp4 names inside it are ever touched."""

    def __init__(self, directory):
        self.directory = Path(directory).expanduser()
        self.directory.mkdir(parents=True, exist_ok=True)

    def new_path(self, source_id, label=""):
        label = re.sub(r"[^\w.-]+", "-", label or "").strip("-.")[:40]
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        return self.directory / ("_".join(filter(None, [stamp, source_id, label])) + ".mp4")

    def list(self):
        files = sorted(self.directory.glob("*.mp4"), key=lambda f: f.stat().st_mtime, reverse=True)
        return [{"file": f.name, "bytes": f.stat().st_size, "modified": int(f.stat().st_mtime)}
                for f in files]

    def path(self, name):
        """The file for a recording name, or None if there's no such recording."""
        if not _SAFE_NAME.fullmatch(name or ""):
            return None
        target = self.directory / name
        return target if target.is_file() else None
