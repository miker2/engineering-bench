"""Gear-health summary from range-test measurements. Pure: no I/O."""

import warnings

import numpy as np


def summarise(result):
    """Summary figures from a RangeTest result (needs "sweeps" and "centre_deg")."""
    with warnings.catch_warnings():  # all-missing columns are expected; they give NaN
        warnings.simplefilter("ignore", RuntimeWarning)
        return _summarise(result)


def _summarise(result):
    ups = [s["points"] for s in result["sweeps"] if s["direction"] == "up"]
    downs = [s["points"] for s in result["sweeps"] if s["direction"] == "down"]
    us = np.array([p[0] for p in ups[0]])
    up = np.array([[p[1] for p in s] for s in ups], dtype=float)
    down = np.array([[p[1] for p in s][::-1] for s in downs], dtype=float)
    both = np.vstack([up, down])
    mean = np.nanmean(both, axis=0)
    ok = ~np.isnan(mean)
    slope, offset = np.polyfit(us[ok], mean[ok], 1)
    steps, expected = np.diff(mean), slope * np.diff(us)
    uneven = [int(us[i]) for i, (got, want) in enumerate(zip(steps, expected))
              if abs(want) > 0.5 and not np.isnan(got) and not 0.3 <= got / want <= 2.5]
    repeat = [np.nanmax(np.abs(runs[0] - runs[i])) for runs in (up, down) for i in range(1, len(runs))]
    centre = result.get("centre_deg") or [None, None]
    return {
        "range_us": [int(us[0]), int(us[-1])],
        "range_deg": round(float(np.nanmax(mean) - np.nanmin(mean)), 1),
        "deg_per_100us": round(float(slope * 100), 2),
        "max_deviation_from_straight_deg": round(float(np.nanmax(np.abs(mean - (slope * us + offset)))), 1),
        "backlash_deg_median": round(float(np.nanmedian(np.abs(np.nanmean(up, 0) - np.nanmean(down, 0)))), 1),
        "repeatability_deg_max": round(float(max(repeat)), 1) if repeat else None,
        "uneven_steps_at_us": uneven,
        "missed_readings": int(np.isnan(both).sum()),
        "centre_drift_deg": (round(float(abs(centre[1] - centre[0])), 1)
                             if None not in centre else None),
    }
