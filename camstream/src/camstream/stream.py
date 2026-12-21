"""Running streams: one ffmpeg per source, its latest frame shared with everyone."""

import collections
import subprocess
import threading
import time

from . import ffmpeg, mjpeg


class Stream:
    """One running source. Frames are published to any number of readers.

    Readers call wait_frame(last_seq) to block until there's a newer frame.
    """

    def __init__(self, source, opts, command=ffmpeg.live_mjpeg):
        self.source = source
        self.opts = opts
        self.recorder = None  # set by the service while recording
        self._cond = threading.Condition()
        self._frame = None
        self._seq = 0
        self._state = "starting"
        self._error = ""
        self._stopping = False
        self._viewers = 0
        self._frame_times = collections.deque(maxlen=30)
        self._stderr = collections.deque(maxlen=20)
        self._started = time.time()
        self._proc = subprocess.Popen(command(source, opts), stdin=subprocess.DEVNULL,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        threading.Thread(target=self._read_frames, daemon=True).start()
        threading.Thread(target=self._read_stderr, daemon=True).start()

    # -- producer side

    def _read_frames(self):
        for jpeg in mjpeg.read_parts(self._proc.stdout):
            with self._cond:
                self._frame = jpeg
                self._seq += 1
                self._state = "live"
                self._frame_times.append(time.time())
                self._cond.notify_all()
        code = self._proc.wait()
        self._proc.stdout.close()
        with self._cond:
            if self._stopping:
                self._state = "stopped"
            else:
                self._state = "error"
                self._error = "\n".join(self._stderr) or f"ffmpeg exited with code {code}"
            self._cond.notify_all()

    def _read_stderr(self):
        with self._proc.stderr:
            for line in self._proc.stderr:
                self._stderr.append(line.decode(errors="replace").rstrip())

    # -- consumer side

    @property
    def alive(self):
        return self._state in ("starting", "live")

    @property
    def seq(self):
        return self._seq

    def wait_frame(self, last_seq, timeout):
        """Return (frame, seq) once there's a frame newer than last_seq, or on timeout."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq or not self.alive, timeout)
            return self._frame, self._seq

    def add_viewer(self, delta):
        with self._cond:
            self._viewers += delta

    # -- control

    def stop(self):
        with self._cond:
            self._stopping = True
        if self.recorder:
            self.recorder.stop()
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(3)
            except subprocess.TimeoutExpired:
                self._proc.kill()

    def status(self):
        with self._cond:
            times = list(self._frame_times)
            fps = 0.0
            if len(times) > 1 and times[-1] > times[0] and time.time() - times[-1] < 3:
                fps = (len(times) - 1) / (times[-1] - times[0])
            recorder = self.recorder
            return {"state": self._state, "error": self._error, "viewers": self._viewers,
                    "fps": round(fps, 1), "opts": self.opts.to_dict(),
                    "uptime": int(time.time() - self._started),
                    "recording": recorder.info() if recorder and recorder.active else None}


class StreamManager:
    """At most one running stream per source."""

    def __init__(self, stream_factory=Stream):
        self._factory = stream_factory
        self._lock = threading.Lock()
        self._streams = {}

    def start(self, source, opts):
        with self._lock:
            old = self._streams.pop(source.id, None)
        if old:
            old.stop()  # outside the lock: this can take seconds
        stream = self._factory(source, opts)
        with self._lock:
            self._streams[source.id] = stream
        return stream

    def stop(self, sid):
        with self._lock:
            stream = self._streams.pop(sid, None)
        if stream:
            stream.stop()

    def get(self, sid):
        with self._lock:
            return self._streams.get(sid)

    def live_ids(self):
        with self._lock:
            return {sid for sid, s in self._streams.items() if s.alive}

    def statuses(self):
        with self._lock:
            streams = dict(self._streams)
        return {sid: s.status() for sid, s in streams.items()}

    def stop_all(self):
        with self._lock:
            streams = list(self._streams.values())
            self._streams.clear()
        for s in streams:
            s.stop()
