"""Turn sweep frames into axis calibrations.

A sweep is a list of Sample(us, image, direction) for one axis, the first
taken at the starting (zero) position. Each frame's angle comes from its
homography to that first frame; frames that no longer overlap it are
chained through the last frame that did.
"""

from dataclasses import dataclass

import numpy as np

from . import rotation
from .kinematics import Kinematics
from .calibration import AxisCalibration, GimbalCalibration


@dataclass
class Sample:
    us: int
    image: np.ndarray       # greyscale
    direction: int          # +1 / -1: the way the command was moving, 0 for the first


def _homographies(samples, matcher, key):
    """Per sample: homography from the first frame, or None where they do not overlap."""
    first = samples[0].image
    out = []
    for i, s in enumerate(samples):
        H = np.eye(3) if i == 0 else matcher.homography(first, s.image, (key, 0), (key, i))
        out.append(H)
    return out


def measure(sweeps, matcher, width, height, focal_px=None):
    """Angles for every sample of each axis.

    sweeps: {"yaw": [Sample...], "pitch": [Sample...]}
    Returns (focal_px, {axis: [(us, yaw, pitch, direction, orientation) or None...]}), where
    orientation is the camera's rotation matrix in the first frame's coordinates.
    """
    direct = {axis: _homographies(s, matcher, axis) for axis, s in sweeps.items()}
    if focal_px is None:
        pool = [H for hs in direct.values() for H in hs[1:] if H is not None]
        focal_px = rotation.estimate_focal(pool, width, height)
    result = {}
    for axis, samples in sweeps.items():
        rows, anchor, anchor_R = [], 0, np.eye(3)
        for i, (s, H) in enumerate(zip(samples, direct[axis])):
            if H is not None:
                R = rotation.rotation_from_homography(H, focal_px, width, height)
                anchor, anchor_R = i, R
            else:
                Hc = matcher.homography(samples[anchor].image, s.image, (axis, anchor), (axis, i))
                if Hc is None:
                    rows.append(None)
                    continue
                R = rotation.rotation_from_homography(Hc, focal_px, width, height) @ anchor_R
            yaw, pitch = rotation.yaw_pitch(R)
            rows.append((s.us, yaw, pitch, s.direction, R.T))
        result[axis] = rows
    return focal_px, result


def fit_axis(servo, points, outlier_deg=3.0, degree=3, swept_us=None, extend_from=8):
    """AxisCalibration from (us, deg, direction) points of one axis.

    Points far from a smooth fit (bad feature matches) are dropped. The table
    keeps the mean of both approach directions at each pulse width; the gap
    between directions is reported as backlash.

    swept_us=(lo, hi): the pulse range the axis actually moved through without
    hitting a stop. Where frames near the ends couldn't be measured (a blank
    ceiling, say), the table is extended there along the slope of the
    nearest `extend_from` measured points, and the stats say so.
    """
    pts = np.array([(u, d, s) for u, d, s in points], float)
    if len(pts) < degree + 2:
        raise ValueError(f"only {len(pts)} usable points for servo {servo}")
    keep = np.ones(len(pts), bool)
    for _ in range(3):
        coef = np.polyfit(pts[keep, 0], pts[keep, 1], degree)
        keep = np.abs(np.polyval(coef, pts[:, 0]) - pts[:, 1]) < outlier_deg
    good = pts[keep]

    table, gaps = [], []
    for us in np.unique(good[:, 0]):
        at = good[good[:, 0] == us]
        table.append((int(us), float(at[:, 1].mean())))
        up, down = at[at[:, 2] > 0, 1], at[at[:, 2] < 0, 1]
        if len(up) and len(down):
            gaps.append(abs(up.mean() - down.mean()))

    # keep the table monotonic: drop any point that runs against the overall trend
    sign = np.sign(table[-1][1] - table[0][1]) or 1
    mono = [table[0]]
    for u, d in table[1:]:
        if (d - mono[-1][1]) * sign > 0:
            mono.append((u, d))
    extrapolated = []
    if swept_us is not None:
        by_us = sorted(mono)
        for end in (0, -1):
            near = by_us[:extend_from] if end == 0 else by_us[-extend_from:]
            target = swept_us[0] if end == 0 else swept_us[1]
            if (target < by_us[0][0]) if end == 0 else (target > by_us[-1][0]):
                slope, icpt = np.polyfit([u for u, _ in near], [d for _, d in near], 1)
                mono.append((int(target), float(slope * target + icpt)))
                extrapolated.append(int(target))
    mono.sort(key=lambda p: p[1])
    stats = {"used": int(keep.sum()), "dropped": int((~keep).sum()),
             "deg_per_100us": round(float(np.polyfit(good[:, 0], good[:, 1], 1)[0] * 100), 3)}
    if extrapolated:
        stats["extrapolated_to_us"] = extrapolated
    return AxisCalibration(servo, [list(p) for p in mono],
                           round(float(np.median(gaps)), 2) if gaps else 0.0), stats


def fit_axes(sweeps, servos, matcher, width, height, focal_px=None):
    """(camera notes, {axis: AxisCalibration}, {axis: stats}) for whichever axes were swept.

    With a single axis, pass the focal length from an earlier calibration:
    one axis alone constrains it poorly.
    """
    focal_px, rows = measure(sweeps, matcher, width, height, focal_px)
    camera = {"focal_px": round(focal_px, 1), "image_width": width,
              "hfov_deg": round(float(np.degrees(2 * np.arctan(width / 2 / focal_px))), 1)}
    axes, notes, directions = {}, {}, {}
    for axis in sweeps:
        good = [r for r in rows[axis] if r is not None]
        hint = (0.0, -1.0, 0.0) if axis == "yaw" else (1.0, 0.0, 0.0)   # up / right
        direction = rotation_axis([r[4] for r in good], hint)
        pts = [(r[0], turn_about(r[4], direction), r[3]) for r in good]
        swept = (min(s.us for s in sweeps[axis]), max(s.us for s in sweeps[axis]))
        axes[axis], stats = fit_axis(servos[axis], pts, swept_us=swept)
        stats["unmeasured"] = sum(r is None for r in rows[axis])
        directions[axis] = direction
        notes[axis] = stats
    return camera, axes, notes, directions


# Only where the starting view's centre lands in each frame is used below: that
# is the best-measured part of a homography, while the rest of the rotation
# (its perspective terms) is noisy, especially for large or chained turns.

def _centre_seen(O):
    """The starting forward direction, in the camera coordinates of orientation O."""
    return np.asarray(O)[2, :]          # = O.T @ (0, 0, 1)


def rotation_axis(orientations, hint, min_spread=0.1, outlier_deg=2.0):
    """Axis the camera turned about, signed to agree with `hint`.

    Turning about an axis swings the starting view's centre around a cone
    centred on that axis, so the axis is the normal of the plane that best
    fits those points.
    """
    pts = np.array([_centre_seen(O) for O in orientations] + [[0.0, 0.0, 1.0]])
    if len(pts) < 4 or np.ptp(pts, axis=0).max() < min_spread:
        return np.asarray(hint, float)       # too little motion to measure: assume square
    limit = np.sin(np.radians(outlier_deg))
    start, others = pts[-1], pts[:-1]
    best = None                     # RANSAC: the plane through the start and two others
    for i in range(len(others)):    # that the most points agree with
        for j in range(i + 1, len(others)):
            n = np.cross(others[i] - start, others[j] - start)
            if np.linalg.norm(n) < 1e-6:
                continue
            n /= np.linalg.norm(n)
            inliers = np.abs((pts - start) @ n) < limit
            if best is None or inliers.sum() > best.sum():
                best = inliers
    keep = best if best is not None else np.ones(len(pts), bool)
    _, _, Vt = np.linalg.svd(pts[keep] - pts[keep].mean(axis=0))
    n = Vt[-1]
    return n if n @ np.asarray(hint) >= 0 else -n


def turn_about(O, axis):
    """Degrees the camera turned about `axis` (right-hand), from where the starting centre moved."""
    n = np.asarray(axis, float)
    z = np.array([0.0, 0.0, 1.0])
    a = _centre_seen(O)
    z_p, a_p = z - (z @ n) * n, a - (a @ n) * n
    return -float(np.degrees(np.arctan2(n @ np.cross(z_p, a_p), z_p @ a_p)))


def calibrate(sweeps, servos, matcher, width, height, focal_px=None, previous=None):
    """GimbalCalibration from sweeps of both axes, or of one axis plus a previous calibration."""
    if previous is None and set(sweeps) != {"yaw", "pitch"}:
        raise ValueError("sweep both axes, or give the previous calibration for the other one")
    if focal_px is None and previous is not None and len(sweeps) == 1:
        focal_px = previous.notes.get("focal_px")
    camera, axes, stats, directions = fit_axes(sweeps, servos, matcher, width, height, focal_px)
    notes = dict(previous.notes) if previous is not None else {}
    notes.update(camera, **stats)
    old = previous.kinematics if previous is not None else Kinematics()
    geometry = Kinematics(directions.get("yaw", old.pan), directions.get("pitch", old.tilt)).to_dict()
    return GimbalCalibration(axes.get("yaw") or previous.yaw, axes.get("pitch") or previous.pitch,
                             notes, geometry)
