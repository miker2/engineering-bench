"""Face detections from a camera on another machine, read over SSH.

RemoteFaces copies face_server.py to the host (fetching the YuNet model there
if it's missing), runs it, and keeps the newest detection with the local
time it arrived.
"""

import json
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path

SERVER = Path(__file__).with_name("face_server.py")
YUNET_URL = ("https://github.com/opencv/opencv_zoo/raw/main/models/"
             "face_detection_yunet/face_detection_yunet_2023mar.onnx")


@dataclass
class Detection:
    received: float          # time.monotonic() when it arrived here
    size: tuple              # (width, height) of the detection image
    faces: list              # [(cx, cy, w, h, score), ...] in pixels


class RemoteFaces:
    def __init__(self, host, remote_dir="~/facetrack", score=0.7, size=(640, 360), publish="faces",
                 connect_timeout=60):
        ssh = ["-o", "BatchMode=yes"]
        d = remote_dir
        subprocess.run(["ssh", *ssh, host, f"mkdir -p {d} && cd {d} && "
                        f"([ -s yunet.onnx ] || curl -sSL -o yunet.onnx {YUNET_URL})"], check=True)
        subprocess.run(["scp", "-q", *ssh, str(SERVER), f"{host}:{d}/face_server.py"], check=True)
        self._p = subprocess.Popen(
            ["ssh", *ssh, host, f"cd {d} && python3 -u face_server.py yunet.onnx "
                                f"--size {size[0]}x{size[1]} --score {score}"
                                + (f" --publish {publish}" if publish else "")],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.latest = None
        self.count = 0
        ready = threading.Event()

        def watch_stderr():
            for line in self._p.stderr:
                if line.strip() == "ready":
                    ready.set()
                elif "WARN" not in line and "NvMM" not in line and "BLOCKING" not in line:
                    self.last_error = line.strip()

        def read():
            for line in self._p.stdout:
                try:
                    m = json.loads(line)
                except ValueError:
                    continue
                self.latest = Detection(time.monotonic(), tuple(m["size"]), [tuple(f) for f in m["faces"]])
                self.count += 1

        self.last_error = None
        threading.Thread(target=watch_stderr, daemon=True).start()
        threading.Thread(target=read, daemon=True).start()
        if not ready.wait(connect_timeout):
            self.close()
            raise RuntimeError(f"face detector on {host} didn't start: {self.last_error}")

    @property
    def alive(self):
        return self._p.poll() is None

    def close(self):
        if self._p.poll() is None:
            self._p.terminate()
            try:
                self._p.wait(5)
            except subprocess.TimeoutExpired:
                self._p.kill()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
