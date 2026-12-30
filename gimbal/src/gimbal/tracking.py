"""Keep the camera pointed at a face; return to neutral when there's none.

Each detection is turned into a direction in the gimbal's frame using the
pose the gimbal had when that frame was taken (the stream lags the servos),
so the target doesn't move just because the camera did. A 50 Hz loop then
steers the commanded yaw/pitch toward the target: proportional, speed
limited, with a small deadband against detection jitter. With no face for a
while, the target becomes neutral (yaw 0, pitch 0: level, straight ahead).
"""

import math
import time
from bisect import bisect_right
from collections import deque

import numpy as np

from .kinematics import axis_rotation
from .motion import TICK_S


class PoseHistory:
    """Recent commanded (yaw, pitch) with timestamps, for looking up past poses."""

    def __init__(self, keep_s=3.0):
        self.keep_s = keep_s
        self._t, self._pose = deque(), deque()

    def add(self, t, pose):
        self._t.append(t); self._pose.append(tuple(pose))
        while self._t and self._t[0] < t - self.keep_s:
            self._t.popleft(); self._pose.popleft()

    def at(self, t):
        if not self._t:
            raise LookupError("no poses yet")
        i = bisect_right(list(self._t), t) - 1
        return self._pose[max(i, 0)]


def face_direction(kin, pitch_limits_theta, pose, u, v, focal, size):
    """(yaw, pitch) of pixel (u, v) seen with the gimbal at pose (yaw, pitch)."""
    psi, theta = kin.servo_angles(*pose, pitch_limits_theta)
    O = axis_rotation(kin.pan, psi) @ axis_rotation(kin.tilt, theta)
    ray = np.array([(u - size[0] / 2) / focal, (v - size[1] / 2) / focal, 1.0])
    return kin.pointing_of(O @ ray)


def choose_face(candidates, previous=None):
    """Index of the face to follow: nearest the previous target, else the largest.

    candidates: [((yaw, pitch), size_px), ...]
    """
    if not candidates:
        return None
    if previous is not None:
        return min(range(len(candidates)),
                   key=lambda i: math.hypot(candidates[i][0][0] - previous[0], candidates[i][0][1] - previous[1]))
    return max(range(len(candidates)), key=lambda i: candidates[i][1])


class Follower:
    """Steers a commanded pose toward a target: proportional, speed-limited, with a deadband."""

    def __init__(self, gain=4.0, max_speed_dps=90.0, deadband_deg=0.8, smoothing_s=0.12):
        self.gain, self.max_speed, self.deadband, self.smoothing_s = gain, max_speed_dps, deadband_deg, smoothing_s
        self.target = None          # smoothed target
        self._settled = True

    def set_target(self, target, dt):
        if self.target is None or self.smoothing_s <= 0:
            self.target = tuple(target)
        else:
            a = min(1.0, dt / self.smoothing_s)
            self.target = tuple(t + a * (n - t) for t, n in zip(self.target, target))

    def step(self, command, dt, max_speed=None):
        """New command after dt seconds."""
        if self.target is None:
            return tuple(command)
        err = [t - c for t, c in zip(self.target, command)]
        size = math.hypot(*err)
        # deadband with hysteresis: don't chase small jitter, but finish a move once started
        if size < (self.deadband if self._settled else self.deadband / 4):
            self._settled = True
            return tuple(command)
        self._settled = False
        vmax = max_speed or self.max_speed
        speed = min(self.gain * size, vmax)
        return tuple(c + e / size * speed * dt for c, e in zip(command, err))


class FaceTracker:
    """The control loop: detections in, servo pulses out."""

    def __init__(self, bus, calibration, faces, latency_s=0.24, lost_after_s=2.0, neutral=(0.0, 0.0),
                 track_speed_dps=90.0, return_speed_dps=30.0, log=print):
        self.bus, self.cal, self.faces = bus, calibration, faces
        self.kin = calibration.kinematics
        self.focal_640 = calibration.notes["focal_px"] * 640 / calibration.notes["image_width"]
        self.latency_s, self.lost_after_s, self.neutral = latency_s, lost_after_s, tuple(neutral)
        self.track_speed, self.return_speed = track_speed_dps, return_speed_dps
        self.follower = Follower(max_speed_dps=track_speed_dps)
        self.history = PoseHistory()
        self.log = log
        self.command = tuple(neutral)
        self.last_seen = None
        self._last_detection = None
        theta = calibration.pitch.limits_deg
        self._theta_limits = theta
        lo, hi = sorted(self.kin.pointing(0.0, th)[1] for th in theta)
        self.pitch_range = (lo + 0.5, hi - 0.5)

    def clamp(self, pose):
        """Nearest reachable pose: pitch within range, yaw within the pan servo's range."""
        yaw, pitch = pose
        pitch = min(max(pitch, self.pitch_range[0]), self.pitch_range[1])
        psi, theta = self.kin.servo_angles(yaw, pitch, self._theta_limits)
        lo, hi = self.cal.yaw.limits_deg
        if not lo <= psi <= hi:
            yaw += min(max(psi, lo + 0.5), hi - 0.5) - psi     # panning shifts azimuth one for one
        return yaw, pitch

    def send(self, pose):
        psi, theta = self.kin.servo_angles(*pose, self._theta_limits)
        self.bus.position(self.cal.yaw.servo, round(self.cal.yaw.us_for(psi)))
        self.bus.position(self.cal.pitch.servo, round(self.cal.pitch.us_for(theta)))

    def _update_target(self, now, dt):
        det = self.faces.latest
        if det is not None and det is not self._last_detection:
            self._last_detection = det
            if det.faces:
                pose = self.history.at(det.received - self.latency_s)
                focal = self.focal_640 * det.size[0] / 640
                cands = [(face_direction(self.kin, self._theta_limits, pose, cx, cy, focal, det.size), w * h)
                         for cx, cy, w, h, _ in det.faces]
                tracking = self.last_seen is not None and now - self.last_seen < self.lost_after_s
                i = choose_face(cands, self.follower.target if tracking else None)
                if not tracking:
                    self.log(f"face found ({len(det.faces)} in view)")
                    self.follower.target = None          # jump to a new face, don't smooth in from neutral
                self.last_seen = now
                self.follower.set_target(self.clamp(cands[i][0]), dt)
                return self.track_speed
        if self.last_seen is not None and now - self.last_seen >= self.lost_after_s:
            self.log("no face: returning to neutral")
            self.last_seen = None
        if self.last_seen is None:
            self.follower.target = self.neutral
            return self.return_speed
        return self.track_speed

    def run(self, should_stop=lambda: False, duration_s=None):
        start = last = time.monotonic()
        self.send(self.command); self.history.add(start, self.command)
        self.follower.target = self.neutral
        k = 0
        while not should_stop() and (duration_s is None or time.monotonic() - start < duration_s):
            now = time.monotonic(); dt = now - last; last = now
            speed = self._update_target(now, dt)
            self.command = self.follower.step(self.command, dt, speed)
            self.send(self.command); self.history.add(now, self.command)
            if k % 250 == 0 and hasattr(self.bus, "check"):
                self.bus.check()
            k += 1
            wait = start + k * TICK_S - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        # go back to neutral before handing back
        self.follower.target = self.neutral
        for _ in range(int(4 / TICK_S)):
            self.command = self.follower.step(self.command, TICK_S, self.return_speed)
            self.send(self.command)
            time.sleep(TICK_S)
