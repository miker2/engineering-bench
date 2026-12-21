"""Pure pieces: options, sources, ffmpeg commands, MJPEG parsing, config."""

import io
import tempfile
import unittest
from pathlib import Path

from camstream import ffmpeg, mjpeg
from camstream.config import Config, mask_url
from camstream.http import parse_range
from camstream.sources import Options, Source, check_url, parse_v4l2_formats

FFMPEG_LIST = """
[video4linux2,v4l2 @ 0x1] Compressed:       mjpeg :          Motion-JPEG : 1280x720 320x240 640x480
[video4linux2,v4l2 @ 0x1] Raw       :     yuyv422 :           YUYV 4:2:2 : 640x480 160x120
"""

CAMERA = Source(id="video4", kind="v4l2", name="Cam", device="/dev/video4",
                formats=parse_v4l2_formats(FFMPEG_LIST))


class SourceTests(unittest.TestCase):
    def test_parse_formats_largest_first(self):
        self.assertEqual(CAMERA.formats, {"mjpeg": ["1280x720", "640x480", "320x240"],
                                          "yuyv422": ["640x480", "160x120"]})

    def test_resolve_defaults_and_checks(self):
        self.assertEqual(CAMERA.resolve(Options()), Options("mjpeg", "1280x720", 0, 5))
        self.assertEqual(CAMERA.resolve(Options(format="yuyv422")).size, "640x480")
        with self.assertRaises(ValueError):
            CAMERA.resolve(Options(format="h264"))
        with self.assertRaises(ValueError):
            CAMERA.resolve(Options(format="yuyv422", size="1280x720"))

    def test_options_from_dict(self):
        self.assertEqual(Options.from_dict({"fps": "15", "quality": 99}).quality, 31)
        self.assertEqual(Options.from_dict(None), Options())
        with self.assertRaises(ValueError):
            Options.from_dict({"fps": "fast"})

    def test_url_source_hides_password(self):
        s = Source(id="url-1", kind="url", name="eufy", url="rtsp://me:secret@10.0.0.2/live0")
        self.assertNotIn("secret", str(s.public()))
        self.assertEqual(mask_url("rtsp://me:secret@h:554/x"), "rtsp://me:***@h:554/x")
        self.assertEqual(mask_url("rtsp://h/x"), "rtsp://h/x")

    def test_check_url(self):
        check_url("rtsp://10.0.0.2/live0")
        for bad in ("file:///etc/passwd", "concat:a|b", "/dev/video0", ""):
            with self.assertRaises(ValueError):
                check_url(bad)


class FfmpegTests(unittest.TestCase):
    def test_live_command_for_camera(self):
        cmd = ffmpeg.live_mjpeg(CAMERA, Options("yuyv422", "640x480", 15, 5))
        self.assertEqual(cmd[cmd.index("-i") + 1], "/dev/video4")
        self.assertIn("-framerate", cmd)
        self.assertEqual(cmd[-3:], ["-boundary_tag", ffmpeg.MJPEG_BOUNDARY, "-"])

    def test_network_input_is_restricted(self):
        s = Source(id="u", kind="url", name="n", url="rtsp://h/x")
        cmd = ffmpeg.live_mjpeg(s, Options())
        whitelist = cmd[cmd.index("-protocol_whitelist") + 1]
        self.assertNotIn("file", whitelist)
        self.assertIn("-rtsp_transport", cmd)

    def test_raw_h264_over_tcp(self):
        s = Source(id="u", kind="url", name="picam", url="tcp://pi:8888")
        check_url(s.url)
        cmd = ffmpeg.live_mjpeg(s, Options(fps=90))
        i = cmd.index("-i")
        self.assertEqual(cmd[i - 4:i], ["-f", "h264", "-framerate", "90"])
        self.assertNotIn("-r", cmd)  # no output rate: keep every frame as it arrives
        default = ffmpeg.live_mjpeg(s, Options())
        self.assertEqual(default[default.index("-framerate") + 1], str(ffmpeg.RAW_H264_FPS))

    def test_recorder_keeps_every_frame(self):
        cmd = ffmpeg.h264_from_jpegs(Path("/tmp/x.mp4"))
        self.assertEqual(cmd[cmd.index("-framerate") + 1], "1000")
        self.assertIn("libx264", cmd)


class MjpegTests(unittest.TestCase):
    def test_round_trip(self):
        frames = [b"\xff\xd8one\xff\xd9", b"\xff\xd8two\r\n--frame\xff\xd9"]
        data = b"".join(mjpeg.part(f) for f in frames)
        self.assertEqual(list(mjpeg.read_parts(io.BytesIO(data))), frames)

    def test_truncated_last_part_is_dropped(self):
        data = mjpeg.part(b"complete") + mjpeg.part(b"cut short")[:-8]
        self.assertEqual(list(mjpeg.read_parts(io.BytesIO(data))), [b"complete"])


class RangeTests(unittest.TestCase):
    def test_ranges(self):
        self.assertIsNone(parse_range("", 100))
        self.assertEqual(parse_range("bytes=0-9", 100), (0, 9))
        self.assertEqual(parse_range("bytes=90-", 100), (90, 99))
        self.assertEqual(parse_range("bytes=-10", 100), (90, 99))
        self.assertEqual(parse_range("bytes=50-500", 100), (50, 99))
        self.assertEqual(parse_range("bytes=200-", 100), "unsatisfiable")


class ConfigTests(unittest.TestCase):
    def test_token_persists_and_file_is_private(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "c.json"
            token = Config(path).token
            self.assertEqual(Config(path).token, token)
            self.assertEqual(path.stat().st_mode & 0o777, 0o600)

    def test_urls(self):
        with tempfile.TemporaryDirectory() as d:
            c = Config(Path(d) / "c.json")
            entry = c.add_url("cam", "rtsp://h/x")
            self.assertEqual(Config(c.path).urls, [entry])
            c.remove_url(entry["id"])
            self.assertEqual(Config(c.path).urls, [])


if __name__ == "__main__":
    unittest.main()
