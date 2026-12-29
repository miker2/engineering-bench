"""Depth frames from a RealSense on another machine, read over SSH.

RemoteDepth copies rs_v4l2_depth.py to the host, runs it there, and asks it
for frames. Each frame is the per-pixel median of several captures, which
cuts depth noise; values are metres, 0 where there's no reading.
"""

import subprocess
from pathlib import Path

import numpy as np

SERVER = Path(__file__).with_name("rs_v4l2_depth.py")
WIDTH, HEIGHT = 848, 480
DEPTH_SCALE_M = 0.001        # RealSense D400 default: 1 unit = 1 mm


class RemoteDepth:
    def __init__(self, host, device="/dev/video0", remote_path="/tmp/rs_v4l2_depth.py"):
        ssh = ["-o", "BatchMode=yes"]
        subprocess.run(["scp", "-q", *ssh, str(SERVER), f"{host}:{remote_path}"], check=True)
        self._p = subprocess.Popen(["ssh", *ssh, host, f"python3 -u {remote_path} {device}"],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        line = self._p.stderr.readline().decode().strip()
        if line != "ready":
            raise RuntimeError(f"depth reader on {host} failed: {line} {self._p.stderr.read().decode()[-300:]}")

    def frame(self, n=6):
        """(HEIGHT, WIDTH) float32 depth in metres."""
        self._p.stdin.write(f"g {n}\n".encode()); self._p.stdin.flush()
        raw = self._p.stdout.read(WIDTH * HEIGHT * 2)
        if len(raw) < WIDTH * HEIGHT * 2:
            raise RuntimeError("the depth reader stopped")
        return np.frombuffer(raw, "<u2").reshape(HEIGHT, WIDTH).astype(np.float32) * DEPTH_SCALE_M

    def close(self):
        try:
            self._p.stdin.write(b"q\n"); self._p.stdin.flush(); self._p.wait(10)
        except Exception:
            self._p.kill()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
