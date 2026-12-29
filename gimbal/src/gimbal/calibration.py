"""Mapping between gimbal angles (degrees) and servo pulse widths (microseconds).

Conventions: yaw is positive to the left (anticlockwise seen from above) and
pitch is positive upward. 0 deg on each axis is where the calibration started.
"""

import json
from bisect import bisect_left
from dataclasses import asdict, dataclass, field
from pathlib import Path

DEFAULT_PATH = Path("~/.config/gimbal/calibration.json")


@dataclass
class AxisCalibration:
    """One servo: a table of (pulse width, rotation angle) points, angle rising with the index.

    The angle is the servo's rotation about its own axis (positive: pan turns
    left, tilt tilts up). Turning that into where the camera points is the
    job of kinematics.Kinematics.

    Angles between points are linearly interpolated; commands outside the
    table's angle range are refused rather than extrapolated, because the
    ends of the table are the furthest the axis was seen to move safely.
    """

    servo: int
    points: list            # [[us, deg], ...] sorted so that deg increases
    backlash_deg: float = 0.0

    def __post_init__(self):
        self.points = [[int(u), float(d)] for u, d in self.points]
        if len(self.points) < 2:
            raise ValueError("an axis needs at least two calibration points")
        degs = [d for _, d in self.points]
        if any(b <= a for a, b in zip(degs, degs[1:])):
            raise ValueError("calibration angles must increase strictly along the table")

    @classmethod
    def linear(cls, servo, deg_per_100us, centre_us=1500, min_us=1000, max_us=2000, backlash_deg=0.0):
        """A straight-line calibration; deg_per_100us may be negative."""
        pts = [[u, (u - centre_us) * deg_per_100us / 100] for u in (min_us, max_us)]
        return cls(servo, sorted(pts, key=lambda p: p[1]), backlash_deg)

    @property
    def limits_deg(self):
        return self.points[0][1], self.points[-1][1]

    def us_for(self, deg):
        """Pulse width for an angle; ValueError outside the calibrated range."""
        lo, hi = self.limits_deg
        if not lo - 1e-9 <= deg <= hi + 1e-9:
            raise ValueError(f"{deg:.1f} deg is outside the calibrated range {lo:.1f}..{hi:.1f} deg")
        degs = [d for _, d in self.points]
        i = min(max(bisect_left(degs, deg), 1), len(degs) - 1)
        (u0, d0), (u1, d1) = self.points[i - 1], self.points[i]
        return u0 + (u1 - u0) * (deg - d0) / (d1 - d0)

    def deg_for(self, us):
        """Angle for a pulse width, interpolating along the table."""
        pts = sorted(self.points)
        us = min(max(us, pts[0][0]), pts[-1][0])
        for (u0, d0), (u1, d1) in zip(pts, pts[1:]):
            if u0 <= us <= u1:
                return d0 + (d1 - d0) * (us - u0) / (u1 - u0)
        return pts[-1][1]

    def clamp(self, deg):
        lo, hi = self.limits_deg
        return min(max(deg, lo), hi)


@dataclass
class GimbalCalibration:
    yaw: AxisCalibration
    pitch: AxisCalibration
    notes: dict = field(default_factory=dict)   # e.g. camera focal length, date, method
    # measured axis directions ({"pan_axis": [x, y, z], "tilt_axis": [...]}, camera frame);
    # without them the axes are assumed square to the camera
    geometry: dict = None

    @property
    def kinematics(self):
        from .kinematics import Kinematics
        return Kinematics(**self.geometry) if self.geometry else Kinematics()

    def to_dict(self):
        d = {"yaw": asdict(self.yaw), "pitch": asdict(self.pitch), "notes": self.notes}
        if self.geometry:
            d["geometry"] = self.geometry
        return d

    @classmethod
    def from_dict(cls, d):
        return cls(AxisCalibration(**d["yaw"]), AxisCalibration(**d["pitch"]), d.get("notes", {}),
                   d.get("geometry"))

    def save(self, path=DEFAULT_PATH):
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=1) + "\n")
        return path

    @classmethod
    def load(cls, path=DEFAULT_PATH):
        path = Path(path).expanduser()
        if not path.exists():
            raise FileNotFoundError(f"no gimbal calibration at {path}: run 'gimbal calibrate' first")
        return cls.from_dict(json.loads(path.read_text()))
