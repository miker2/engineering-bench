"""The service and HTTP API end to end, through CamstreamClient.

A fake camera (ffmpeg's built-in test pattern) stands in for real hardware, so
these run anywhere ffmpeg is installed.
"""

import json
import subprocess
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from camstream import CamstreamClient, CamstreamError, ffmpeg
from camstream.config import Config
from camstream.http import Server
from camstream.service import CamService
from camstream.sources import Source, SourceRegistry
from camstream.stream import Stream, StreamManager

TEST_CAMERA = Source(id="test0", kind="v4l2", name="Test pattern", device="(test)",
                     formats={"mjpeg": ["320x240"]})


def test_pattern_command(source, opts):
    """Like ffmpeg.live_mjpeg, but from a generated test pattern at 20 fps."""
    return ["ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-re",
            "-f", "lavfi", "-i", "testsrc=size=320x240:rate=20",
            "-c:v", "mjpeg", "-q:v", str(opts.quality),
            "-f", "mpjpeg", "-boundary_tag", ffmpeg.MJPEG_BOUNDARY, "-"]


class FakeRegistry(SourceRegistry):
    def rescan(self, busy=()):
        with self._lock:
            self._cameras = {"test0": TEST_CAMERA}


class ServerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        tmp = Path(cls.tmp.name)
        config = Config(tmp / "config.json")
        streams = StreamManager(lambda s, o: Stream(s, o, command=test_pattern_command))
        cls.service = CamService(config, tmp / "rec", sources=FakeRegistry(config), streams=streams)
        cls.service.sources.rescan()
        cls.server = Server(("127.0.0.1", 0), cls.service, token=config.token)
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.base = f"http://127.0.0.1:{cls.server.server_address[1]}"
        cls.client = CamstreamClient(cls.base, token=config.token)

    @classmethod
    def tearDownClass(cls):
        cls.service.shutdown()
        cls.server.shutdown()
        cls.server.server_close()
        cls.tmp.cleanup()

    def test_requires_token(self):
        with self.assertRaises(CamstreamError) as e:
            CamstreamClient(self.base, token="wrong").sources()
        self.assertEqual(e.exception.status, 401)

    def test_page_sets_cookie_and_redirects(self):
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self, *a, **k):
                return None
        opener = urllib.request.build_opener(NoRedirect)
        with self.assertRaises(urllib.error.HTTPError) as e:
            opener.open(f"{self.base}/?token={self.client.token}")
        self.assertEqual(e.exception.code, 303)
        self.assertIn("HttpOnly", e.exception.headers["Set-Cookie"])

    def test_stream_snapshot_and_record(self):
        sources = self.client.sources()["sources"]
        self.assertEqual([s["id"] for s in sources], ["test0"])
        self.client.ensure_streaming("test0", quality=5)
        deadline = time.time() + 10
        while self.client.status("test0")["state"] != "live" and time.time() < deadline:
            time.sleep(0.2)
        self.assertEqual(self.client.snapshot("test0")[:2], b"\xff\xd8")

        with self.client.recording("test0", "unit test") as rec:
            time.sleep(2)
        self.assertGreater(rec["frames"], 20)
        self.assertTrue(rec["file"].endswith("_test0_unit-test.mp4"))
        path = self.service.recordings.directory / rec["file"]
        probe = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v",
                                "-show_entries", "stream=codec_name", "-of", "csv=p=0",
                                str(path)], capture_output=True, text=True).stdout.strip()
        self.assertEqual(probe, "h264")
        self.assertIn(rec["file"], [r["file"] for r in self.client.recordings()])

        req = urllib.request.Request(f"{self.base}/recordings/{rec['file']}",
                                     headers={"Authorization": f"Bearer {self.client.token}",
                                              "Range": "bytes=0-99"})
        with urllib.request.urlopen(req) as resp:
            self.assertEqual(resp.status, 206)
            self.assertEqual(len(resp.read()), 100)

        self.client.delete_recording(rec["file"])
        self.assertFalse(path.exists())
        self.client.stop("test0")
        self.assertIsNone(self.client.status("test0"))

    def test_errors(self):
        with self.assertRaises(CamstreamError) as e:
            self.client.start_recording("nope")
        self.assertEqual(e.exception.status, 409)
        with self.assertRaises(CamstreamError) as e:
            self.client.start("nope")
        self.assertEqual(e.exception.status, 404)
        with self.assertRaises(CamstreamError) as e:
            self.client.delete_recording("../../config.json")
        self.assertEqual(e.exception.status, 404)
        with self.assertRaises(CamstreamError) as e:
            self.client.add_url("file:///etc/passwd")
        self.assertEqual(e.exception.status, 400)

    def test_network_stream_password_is_hidden(self):
        url_id = self.client.add_url("rtsp://me:secret@192.0.2.1/live0", "cam")
        listing = json.dumps(self.client.sources())
        self.assertIn(url_id, listing)
        self.assertNotIn("secret", listing)
        self.client.remove_url(url_id)
        self.assertNotIn(url_id, json.dumps(self.client.sources()))


if __name__ == "__main__":
    unittest.main()
