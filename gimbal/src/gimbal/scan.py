"""Sweep the gimbal over its whole range, capturing depth and colour at each pose.

The poses are a grid in servo angles, visited row by row in alternating
directions (no long jumps). At each pose the gimbal eases into place,
settles, and the depth (a median of several frames) and a colour frame are
saved with the servo angles, so a map can be rebuilt later without moving
anything.

Saved per scan directory: pose_NNN_depth.npy (uint16 mm), pose_NNN_colour.png,
and scan.json (calibration, image sizes, poses).
"""

import json
import time
from pathlib import Path

import numpy as np
from PIL import Image

from .motion import TICK_S, min_jerk


def grid(lo, hi, step, margin=1.0):
    """Evenly spaced angles from lo to hi (inset by margin), no further apart than step."""
    lo, hi = lo + margin, hi - margin
    n = int(np.ceil((hi - lo) / step)) + 1
    return [float(a) for a in np.linspace(lo, hi, n)]


def plan(calibration, pan_step=15.0, tilt_step=12.0, margin=1.0):
    """[(psi, theta)] servo angles covering the calibrated range, serpentine order."""
    pans = grid(*calibration.yaw.limits_deg, pan_step, margin)
    tilts = grid(*calibration.pitch.limits_deg, tilt_step, margin)
    return [(p, t) for i, t in enumerate(tilts) for p in (pans if i % 2 == 0 else pans[::-1])]


def capture(bus, calibration, depth, feed, out, poses, settle_s=1.0, speed_dps=40.0, log=print):
    """Visit each (psi, theta) pose and save depth + colour; returns the scan metadata."""
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    yaw, pitch = calibration.yaw, calibration.pitch

    def send(psi, theta):
        bus.position(yaw.servo, round(yaw.us_for(psi)))
        bus.position(pitch.servo, round(pitch.us_for(theta)))

    def move(a, b):
        steps = max(1, round(max(0.4, max(abs(b[0] - a[0]), abs(b[1] - a[1])) / speed_dps) / TICK_S))
        for k in range(1, steps + 1):
            s = min_jerk(k / steps)
            send(a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
            time.sleep(TICK_S)

    cur = (0.0, 0.0)
    send(*cur); time.sleep(1.5)
    records = []
    for k, pose in enumerate(poses):
        move(cur, pose); cur = pose
        time.sleep(settle_s)
        d = depth.frame()
        colour = feed.after(time.time())
        name = f"pose_{k:03d}"
        np.save(out / f"{name}_depth.npy", np.round(d * 1000).astype(np.uint16))
        Image.fromarray(colour).save(out / f"{name}_colour.png")
        valid = float((d > 0).mean())
        records.append({"name": name, "psi": pose[0], "theta": pose[1], "valid": valid})
        log(f"{k + 1:3d}/{len(poses)} pan {pose[0]:+6.1f} tilt {pose[1]:+6.1f}  depth valid {100 * valid:3.0f}%")
        if hasattr(bus, "check"):
            bus.check()
    move(cur, (0.0, 0.0))
    meta = {"calibration": calibration.to_dict(), "depth_size": [d.shape[1], d.shape[0]],
            "colour_size": [colour.shape[1], colour.shape[0]], "poses": records}
    (out / "scan.json").write_text(json.dumps(meta, indent=1))
    return meta
