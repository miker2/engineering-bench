"""Where the camera points for given servo rotations, and the inverse.

Directions are in the camera's starting frame (x right, y down, z forward,
both servos at their zero). The pan axis `pan` and tilt axis `tilt` are unit
vectors in that frame, measured during calibration, so a pan axis that
leans relative to the camera (a base that isn't level, or a camera mounted
pitched on its cradle) is modelled instead of ignored.

Servo rotations: psi about the pan axis (positive turns left), theta about
the tilt axis (positive tilts up). The tilt axis rides on the pan platform,
so the camera's orientation is O = Rot(pan, psi) @ Rot(tilt, theta).

Pointing angles: pitch is the elevation above the plane perpendicular to the
pan axis, and yaw the azimuth about the pan axis, measured from the
starting forward direction (positive left). Pitch therefore doesn't change
as the gimbal pans.
"""

import math

import numpy as np


def axis_rotation(axis, deg):
    """Right-hand rotation matrix about a unit axis (Rodrigues)."""
    a = np.asarray(axis, float)
    t = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def signed_angle(O, axis):
    """Rotation of orientation O about the given axis, in degrees (its 'twist').

    Only the part of the rotation about `axis` counts, so measurement noise
    about the other axes doesn't inflate the angle.
    """
    U, _, Vt = np.linalg.svd(O)
    O = U @ Vt                                   # nearest true rotation
    w = math.sqrt(max(0.0, 1.0 + np.trace(O))) / 2
    v = np.array([O[2, 1] - O[1, 2], O[0, 2] - O[2, 0], O[1, 0] - O[0, 1]]) / 4 / max(w, 1e-12)
    return math.degrees(2 * math.atan2(float(v @ np.asarray(axis)), w))


class Kinematics:
    def __init__(self, pan_axis=(0.0, -1.0, 0.0), tilt_axis=(1.0, 0.0, 0.0)):
        u = np.asarray(pan_axis, float); u /= np.linalg.norm(u)
        t = np.asarray(tilt_axis, float); t /= np.linalg.norm(t)
        self.pan, self.tilt = u, t
        f0 = np.array([0.0, 0.0, 1.0]) - u[2] * u     # starting forward, in the pan plane
        self.f0 = f0 / np.linalg.norm(f0)
        self.l0 = np.cross(u, self.f0)                 # left, in the pan plane

    def direction(self, psi, theta):
        """Unit forward direction of the camera for servo rotations (degrees)."""
        return axis_rotation(self.pan, psi) @ axis_rotation(self.tilt, theta) @ np.array([0.0, 0.0, 1.0])

    def pointing_of(self, d):
        """(yaw, pitch) in degrees of a direction vector."""
        d = np.asarray(d, float) / np.linalg.norm(d)
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, d @ self.pan))))
        yaw = math.degrees(math.atan2(d @ self.l0, d @ self.f0))
        return yaw, pitch

    def pointing(self, psi, theta):
        return self.pointing_of(self.direction(psi, theta))

    def servo_angles(self, yaw, pitch, theta_range=(-90.0, 90.0)):
        """(psi, theta) that point the camera at (yaw, pitch); ValueError if no tilt reaches it."""
        lo, hi = theta_range
        elev = lambda th: self.pointing(0.0, th)[1]     # elevation depends on theta only
        e_lo, e_hi = elev(lo), elev(hi)
        if not min(e_lo, e_hi) - 1e-9 <= pitch <= max(e_lo, e_hi) + 1e-9:
            raise ValueError(f"pitch {pitch:.1f} deg is outside the reachable "
                             f"{min(e_lo, e_hi):.1f}..{max(e_lo, e_hi):.1f} deg")
        rising = e_hi > e_lo
        for _ in range(60):                             # bisection: elevation is monotonic here
            mid = (lo + hi) / 2
            if (elev(mid) < pitch) == rising:
                lo = mid
            else:
                hi = mid
        theta = (lo + hi) / 2
        az0 = self.pointing(0.0, theta)[0]              # panning by psi adds psi to the azimuth
        psi = (yaw - az0 + 180.0) % 360.0 - 180.0
        return psi, theta

    def to_dict(self):
        return {"pan_axis": [round(float(v), 5) for v in self.pan],
                "tilt_axis": [round(float(v), 5) for v in self.tilt]}
