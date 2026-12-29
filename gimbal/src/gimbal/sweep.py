"""Step one axis slowly through its range, keeping a camera frame per step.

Each step holds still long enough for a fresh, unblurred frame. Moving
outward, a step that barely changes the view (after the first few) means
the axis has hit something, so the sweep backs off and treats that as the
limit on that side.
"""

import json
import time
from pathlib import Path

import numpy as np
from PIL import Image

from .fit import Sample
from .motion import TICK_S, min_jerk

AXIS_ALIASES = {"pan": "yaw", "tilt": "pitch"}


def view_shift(a, b):
    """Rough image shift between two greyscale frames in pixels (phase correlation)."""
    a = a[::2, ::2].astype(float); b = b[::2, ::2].astype(float)
    win = np.outer(np.hanning(a.shape[0]), np.hanning(a.shape[1]))
    A = np.fft.fft2((a - a.mean()) * win); B = np.fft.fft2((b - b.mean()) * win)
    R = A * np.conj(B)
    r = np.fft.ifft2(R / (np.abs(R) + 1e-9)).real
    y, x = np.unravel_index(np.argmax(r), r.shape)
    h, w = r.shape
    return 2 * float(np.hypot(x if x < w // 2 else x - w, y if y < h // 2 else y - h))


def ease(bus, servo, from_us, to_us, seconds=0.3):
    """Move one servo between pulse widths along a minimum-jerk curve, not a jump.

    A sudden step jerks everything the servo carries, which is hard on a
    horn's spline (a pan axis carries the whole tilt assembly).
    """
    steps = max(1, round(seconds / TICK_S))
    for k in range(1, steps + 1):
        bus.position(servo, round(from_us + (to_us - from_us) * min_jerk(k / steps)))
        time.sleep(TICK_S)


def plan(centre, reach, step):
    """centre -> centre+reach -> centre-reach -> centre."""
    return (list(range(centre, centre + reach + 1, step))
            + list(range(centre + reach, centre - reach - 1, -step))
            + list(range(centre - reach, centre + 1, step)))


def sweep_axis(bus, feed, servo, centre=1500, reach=500, step=25, hold_s=1.0, fresh_s=0.8,
               stall_fraction=0.25, ease_s=0.3, log=print):
    """Samples for one axis, starting and ending at centre. `feed.after(t)` gives a frame."""
    bus.position(servo, centre); time.sleep(1.5)
    current = centre
    limit = {+1: centre + reach, -1: centre - reach}
    samples, motions, still, prev_us = [], [], 0, None
    points = plan(centre, reach, step)
    i = 0
    while i < len(points):
        us = points[i]
        side = 1 if us >= centre else -1
        if (us - limit[side]) * side > 0:        # past a stop found earlier
            i += 1
            continue
        ease(bus, servo, current, us, ease_s)
        current = us
        t = time.time()
        time.sleep(hold_s)
        if hasattr(bus, "check"):
            bus.check()
        image = feed.after(t + fresh_s)
        direction = 0 if prev_us is None else int(np.sign(us - prev_us))
        moved = view_shift(image, samples[-1].image) if samples else None
        samples.append(Sample(us, image, direction))
        log(f"  {us} us" + ("" if moved is None else f"  view moved {moved:.0f} px"))
        outward = prev_us is not None and abs(us - centre) > abs(prev_us - centre)
        prev_us = us
        if moved is not None and outward and abs(us - centre) > 3 * step:
            typical = float(np.median(motions)) if motions else None
            if typical and moved < stall_fraction * typical:
                still += 1
            else:
                still = 0
                motions.append(moved)
            if still >= 2:
                stop = us - 2 * step * side
                log(f"  view stopped moving: {stop} us is the limit on this side")
                limit[side] = stop
                samples = samples[:-2]          # those frames were taken against the stop
                ease(bus, servo, current, stop, ease_s); current = stop; time.sleep(hold_s)
                prev_us, still = stop, 0
                i += 1
                while i < len(points) and (points[i] - stop) * side >= 0:
                    i += 1
                continue
        elif moved is not None and abs(us - centre) > step:
            motions.append(moved)
        i += 1
    ease(bus, servo, current, centre, 1.0); time.sleep(hold_s)
    return samples


def save(directory, sweeps, servos):
    """Write frames as PNGs plus sweep.json; sweeps = {axis: [Sample...]}."""
    d = Path(directory); d.mkdir(parents=True, exist_ok=True)
    frames = []
    for axis, samples in sweeps.items():
        for k, s in enumerate(samples):
            name = f"{axis}_{k:03d}.png"
            Image.fromarray(s.image).save(d / name)
            frames.append({"axis": axis, "servo": servos[axis], "us": s.us, "file": name})
    (d / "sweep.json").write_text(json.dumps({"frames": frames}, indent=1))


def load(directory):
    """(sweeps, servos) from a directory written by save()."""
    d = Path(directory)
    meta = json.loads((d / "sweep.json").read_text())
    sweeps, servos, prev = {}, {}, {}
    for f in meta["frames"]:
        axis = AXIS_ALIASES.get(f["axis"], f["axis"])
        image = np.asarray(Image.open(d / f["file"]).convert("L"))
        direction = int(np.sign(f["us"] - prev[axis])) if axis in prev else 0
        prev[axis] = f["us"]
        sweeps.setdefault(axis, []).append(Sample(f["us"], image, direction))
        servos[axis] = f["servo"]
    return sweeps, servos
