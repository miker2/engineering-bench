"""The application core: what camstream can do, independent of HTTP."""

import subprocess

from . import ffmpeg
from .recording import Recorder, RecordingStore
from .sources import Options, SourceRegistry, check_url
from .stream import StreamManager


class NotFound(Exception):
    pass


class Conflict(Exception):
    pass


# Bad input raises ValueError.


class CamService:
    def __init__(self, config, recordings_dir, sources=None, streams=None):
        self.config = config
        self.sources = sources or SourceRegistry(config)
        self.streams = streams or StreamManager()
        self.recordings = RecordingStore(recordings_dir)

    # -- sources and streams

    def overview(self, rescan=False):
        if rescan:
            self.sources.rescan(busy=self.streams.live_ids())
        return {"sources": [s.public() for s in self.sources.all()],
                "streams": self.streams.statuses()}

    def _source(self, sid):
        source = self.sources.get(sid)
        if not source:
            raise NotFound(f"no source {sid}")
        return source

    def start_stream(self, sid, options=None):
        source = self._source(sid)
        opts = source.resolve(Options.from_dict(options))
        return self.streams.start(source, opts).status()

    def stop_stream(self, sid):
        self.streams.stop(sid)

    def live_stream(self, sid):
        """The running Stream, for code that reads frames (e.g. the MJPEG view)."""
        stream = self.streams.get(sid)
        if not stream or not stream.alive:
            raise NotFound(f"{sid} isn't streaming")
        return stream

    def snapshot(self, sid):
        """A JPEG: the latest live frame, or a one-off capture if not streaming."""
        stream = self.streams.get(sid)
        if stream and stream.alive:
            frame, _ = stream.wait_frame(0, 5)
            if not frame:
                raise Conflict("no frame yet")
            return frame
        source = self._source(sid)
        cmd = ffmpeg.single_jpeg(source, source.resolve(Options()))
        try:
            result = subprocess.run(cmd, capture_output=True, timeout=20)
        except subprocess.TimeoutExpired:
            raise Conflict("capture timed out")
        if result.returncode or not result.stdout:
            raise Conflict(result.stderr.decode(errors="replace").strip() or "capture failed")
        return result.stdout

    # -- recording

    def start_recording(self, sid, label=""):
        try:
            stream = self.live_stream(sid)
        except NotFound:
            raise Conflict("start the stream before recording")
        if stream.recorder and stream.recorder.active:
            raise Conflict("already recording")
        stream.recorder = Recorder(stream, self.recordings.new_path(sid, label))
        return stream.recorder.info()

    def stop_recording(self, sid):
        stream = self.streams.get(sid)
        if not stream or not stream.recorder:
            raise Conflict("not recording")
        info = stream.recorder.stop()
        stream.recorder = None
        return info

    def list_recordings(self):
        return self.recordings.list()

    def recording_path(self, name):
        path = self.recordings.path(name)
        if not path:
            raise NotFound("no such recording")
        return path

    def delete_recording(self, name):
        path = self.recording_path(name)
        if any((s.get("recording") or {}).get("file") == name
               for s in self.streams.statuses().values()):
            raise Conflict("still recording")
        path.unlink()

    # -- network streams

    def add_url(self, name, url):
        url = (url or "").strip()
        check_url(url)
        source_name = (name or "").strip()[:80]
        entry = self.config.add_url(source_name, url)
        if not source_name:
            entry["name"] = self._source(entry["id"]).public()["device"]
            self.config.save()
        return entry["id"]

    def remove_url(self, url_id):
        self.streams.stop(url_id)
        self.config.remove_url(url_id)

    def shutdown(self):
        self.streams.stop_all()
