"""Smooth point-to-point moves.

A minimum-jerk profile starts and stops with zero velocity and acceleration,
so the camera eases in and out instead of snapping between positions.
"""

import math

TICK_S = 0.02            # hobby servos take a new pulse every 20 ms
MIN_JERK_PEAK = 1.875    # peak speed of a minimum-jerk move / its average speed


def min_jerk(s):
    """Progress 0..1 at normalised time s in 0..1."""
    s = min(max(s, 0.0), 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s)


def move_duration(start, end, max_speed_dps, min_s=0.0):
    """Seconds for a move whose fastest axis peaks at max_speed_dps."""
    if max_speed_dps <= 0:
        raise ValueError("max speed must be positive")
    dist = max(abs(e - s) for s, e in zip(start, end))
    return max(MIN_JERK_PEAK * dist / max_speed_dps, min_s)


def plan(start, end, max_speed_dps, tick_s=TICK_S):
    """Waypoints (one per tick, ending exactly at end) from start to end, both (yaw, pitch)."""
    duration = move_duration(start, end, max_speed_dps)
    steps = max(1, math.ceil(duration / tick_s))
    return [tuple(s + (e - s) * min_jerk(k / steps) for s, e in zip(start, end))
            for k in range(1, steps + 1)]
