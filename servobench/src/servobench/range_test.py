"""The servo range test procedure.

1. Find the shaft in the camera image, by moving within 1100-1900 us.
2. Step out from centre each way until the horn stops turning: the end stops.
   Each apparent stop is confirmed with a few more steps, and the test backs
   off once it's found, so the servo isn't left pushing against it.
3. Sweep the found range slowly, up and down twice, to check the gears.
4. Sweep smoothly limit to limit, for the video.

RangeTest needs a servo driver (arduino.MotorTester), a camera with
.frame()/.frames(n) (camera.Camera) and a vision.MarkerSpec. It returns the
measurements as a dict; analysis.summarise and report turn that into results.
"""

import datetime
import math
import threading
import time
from dataclasses import asdict, dataclass

from .arduino import CENTRE_US, LIMIT_MAX_US, LIMIT_MIN_US
from .vision import AngleMeter, find_shaft

LOCATE_POSITIONS_US = [1100, 1300, 1500, 1700, 1900]  # within every servo's rated range


@dataclass
class Settings:
    step_us: int = 20             # pulse change per measured step
    settle_s: float = 0.3         # wait after each step before measuring
    stall_deg: float = 2.0        # less than this over stall_steps steps looks like an end stop
    stall_steps: int = 3          # fewer means less pushing against the stop
    confirm_steps: int = 2        # extra steps to check an apparent stop is real
    resume_deg: float = 3.0       # more than this while confirming means it wasn't
    confirm_us: int = 60          # how far past an apparent stop to probe before believing it
    max_jump_deg: float = 25.0    # readings that jump further are re-measured
    sweeps: int = 2               # slow up-and-down sweeps for the gear check
    smooth_cycles: int = 2        # smooth limit-to-limit-and-back sweeps (0 to skip)
    smooth_leg_s: float = 4.0     # seconds per limit-to-limit leg


class RangeTest:
    def __init__(self, servo_driver, servo, camera, spec, settings=Settings(), log=print):
        self.driver = servo_driver
        self.servo = servo
        self.camera = camera
        self.spec = spec
        self.settings = settings
        self.log = log
        self.meter = None
        self._misses = 0

    # -- motion helpers

    def _move(self, us):
        self.driver.position(self.servo, us)

    def _move_slowly(self, start, end, step=40):
        direction = 1 if end > start else -1
        for us in range(int(start), int(end), direction * step):
            self._move(us)
            time.sleep(0.05)
        self._move(end)

    def _measure_at(self, us, settle=None, max_jump="default"):
        """Move to `us`, wait, and measure. None if no trustworthy reading."""
        s = self.settings
        self._move(us)
        time.sleep(s.settle_s if settle is None else settle)
        if max_jump == "default":
            max_jump = s.max_jump_deg
        # After two missed steps in a row, the last good reading may itself have
        # been wrong, so accept the next reading whose frames agree.
        limit = None if self._misses >= 2 else max_jump
        angle = None
        for _ in range(3):
            angle = self.meter.measure(self.camera.frames(3), limit)
            if angle is not None:
                break
        self._misses = self._misses + 1 if angle is None else 0
        self.driver.check()
        return angle

    # -- phases

    def locate(self, center=None, radius=None):
        """Find the shaft (unless given) and set up the angle meter."""
        if center is None:
            frames = []
            for us in LOCATE_POSITIONS_US:
                self._move(us)
                time.sleep(0.9)
                frames.append(self.camera.frame())
            self._move(CENTRE_US)
            loc = find_shaft(frames, self.spec)
            self.meter = AngleMeter(self.spec, loc.center, radius or loc.radius, loc.static)
            return loc, frames[len(frames) // 2]
        self.meter = AngleMeter(self.spec, center, radius or (90 if self.spec.kind == "pair" else 140))
        return None, None

    def _find_stop(self, direction, centre_angle):
        """Step out from centre until the horn stops turning. Returns (limit_us, points, reason)."""
        s = self.settings
        self._move(CENTRE_US)
        time.sleep(1.0)
        self.meter.last = centre_angle
        self._measure_at(CENTRE_US)
        points = [(CENTRE_US, self.meter.last)]
        us = CENTRE_US
        reason = "pulse limit"
        misses = 0
        while True:
            us += direction * s.step_us
            if not LIMIT_MIN_US <= us <= LIMIT_MAX_US:
                us -= direction * s.step_us
                break
            angle = self._measure_at(us)
            if angle is None:
                misses += 1
                if misses >= 3:
                    reason = "marker lost"
                    break
                continue
            misses = 0
            points.append((us, angle))
            n = s.stall_steps
            if len(points) > n and abs(points[-1][1] - points[-1 - n][1]) < s.stall_deg:
                if self._confirm_stop(us, direction, points):
                    reason = "end stop"
                    break
                self.log(f"  (angle stalled near {us} us but kept going)")
                us = points[-1][0]
        # Wherever it stopped, the stop is where the angle went flat.
        final = points[-1][1]
        flat = [p for p in points if abs(p[1] - final) <= 1.0]
        if len(points) > 2 and len(flat) >= 2:
            us = min(flat, key=lambda p: abs(p[0] - CENTRE_US))[0]
            if reason == "pulse limit":
                reason = "end stop (at pulse limit)"
        return us, points, reason

    def _confirm_stop(self, us, direction, points):
        """Probe further out: True if the horn stays put (a real stop).

        Probes confirm_steps steps out, then on to confirm_us, so a sluggish
        band isn't mistaken for the end stop. Every probe pushes against a real
        stop, so keep these small for delicate servos.
        """
        s = self.settings
        plateau = points[-1][1]
        start = us
        steps = [k * s.step_us for k in range(1, s.confirm_steps + 1)]
        offsets = sorted(set(steps) | {s.confirm_us})
        offsets = [o for o in offsets if o <= max(s.confirm_us, steps[-1] if steps else 0)]
        for offset in offsets:
            us = start + direction * offset
            if not LIMIT_MIN_US <= us <= LIMIT_MAX_US:
                break
            angle = self._measure_at(us)
            if angle is None:
                continue
            points.append((us, angle))
            if abs(angle - plateau) > s.resume_deg:
                return False
        return True

    def _gear_sweeps(self, low, high, low_points):
        s = self.settings
        self._move_slowly(CENTRE_US, low)
        time.sleep(1.0)
        self.meter.last = min(low_points, key=lambda p: abs(p[0] - low))[1]
        self._measure_at(low)
        sweeps = []
        for n in range(s.sweeps):
            for direction in (1, -1):
                seq = (range(low, high + 1, s.step_us) if direction > 0
                       else range(high, low - 1, -s.step_us))
                pts = [(us, self._measure_at(us, settle=0.25)) for us in seq]
                sweeps.append({"direction": "up" if direction > 0 else "down", "points": pts})
                ends = " -> ".join("?" if a is None else f"{a:.1f}" for a in (pts[0][1], pts[-1][1]))
                self.log(f"sweep {n + 1} {'up  ' if direction > 0 else 'down'}: {ends} deg")
        self._move_slowly(low, CENTRE_US)
        return sweeps

    def smooth_sweep(self, low, high):
        """Low -> high -> low, smooth_cycles times, easing in and out at the ends.

        A thread sends positions at 100 Hz while this one samples the camera, so
        camera delays can't make the motion jerky.
        """
        s = self.settings
        total = 2 * s.smooth_cycles * s.smooth_leg_s
        done = threading.Event()
        started = time.time()

        def command_at(t):
            leg, frac = divmod(t / s.smooth_leg_s, 1.0)
            eased = (1 - math.cos(math.pi * frac)) / 2
            if int(leg) % 2:  # odd legs come back down
                eased = 1 - eased
            return round(low + (high - low) * eased)

        def drive():
            while not done.is_set() and time.time() - started < total:
                self._move(command_at(time.time() - started))
                time.sleep(0.01)
            self._move(low)
            done.set()

        threading.Thread(target=drive, daemon=True).start()
        samples = []
        while not done.is_set():
            t = time.time() - started
            angle = self.meter.measure([self.camera.frame()], 60)  # fast: allow bigger steps
            samples.append({"t": round(t, 2), "us": command_at(min(t, total - 1e-6)),
                            "deg": None if angle is None else round(angle, 1)})
        return samples

    # -- the whole test

    def run(self):
        """Run phases 2-4 (call locate() first). Returns the measurements."""
        s = self.settings
        result = {"servo": self.servo, "marker": asdict(self.spec), "settings": asdict(s),
                  "center": [self.meter.cx, self.meter.cy],
                  "time": datetime.datetime.now().isoformat(timespec="seconds")}
        self._move(CENTRE_US)
        time.sleep(1.5)
        self.meter.last = None
        centre_angle = self._measure_at(CENTRE_US, settle=0.5, max_jump=None)
        if centre_angle is None:
            raise RuntimeError("can't see the horn marker; check the marker settings and lighting")
        self.log(f"Centre ({CENTRE_US} us): {centre_angle:.1f} deg")

        limits, explore = {}, {}
        for direction, side in ((-1, "low"), (1, "high")):
            us, points, reason = self._find_stop(direction, centre_angle)
            limits[side], explore[side] = us, {"points": points, "reason": reason}
            self.log(f"{side:4s} side: stopped at {us} us ({reason}), "
                     f"{points[-1][1] - centre_angle:+.1f} deg from centre")
            self._move_slowly(points[-1][0], CENTRE_US)  # back off the stop
        result.update(limits_us=limits, explore=explore)

        backoff = lambda side: s.step_us if explore[side]["reason"].startswith("end stop") else 0
        low, high = limits["low"] + backoff("low"), limits["high"] - backoff("high")
        result["sweeps"] = self._gear_sweeps(low, high, explore["low"]["points"])

        time.sleep(1.0)
        self.meter.last = centre_angle
        result["centre_deg"] = [centre_angle, self._measure_at(CENTRE_US, settle=0.5, max_jump=30)]

        if s.smooth_cycles > 0:
            self.log(f"Smooth sweep: {s.smooth_cycles} x {low}-{high} us, {s.smooth_leg_s:g} s each way")
            self._move_slowly(CENTRE_US, low)
            time.sleep(1.0)
            self.meter.last = min(explore["low"]["points"], key=lambda p: abs(p[0] - low))[1]
            result["smooth"] = self.smooth_sweep(low, high)
            seen = [x["deg"] for x in result["smooth"] if x["deg"] is not None]
            if seen:
                self.log(f"  horn followed {min(seen):.1f} to {max(seen):.1f} deg "
                         f"({len(seen)} camera samples)")
            self._move_slowly(low, CENTRE_US)
        return result
