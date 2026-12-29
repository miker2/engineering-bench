"""Point the gimbal at yaw/pitch angles with smooth, rate-limited moves."""

import time

from . import motion
from .calibration import GimbalCalibration


class Gimbal:
    """Drives two servos through any `bus` with `position(servo, us)`.

    The servos can't report where they are, so the gimbal assumes it starts
    at `start` (default: centre). If the servos were released somewhere
    else, the first move begins with a jump to that point.

    With `anti_backlash`, every move ends by approaching the target from
    below on each axis, so the gear slop always sits on the same side and a
    given angle lands in the same place whichever way you came from.
    """

    def __init__(self, bus, calibration: GimbalCalibration, max_speed_dps=60.0,
                 anti_backlash=True, start=(0.0, 0.0), sleep=time.sleep, clock=time.monotonic):
        self.bus, self.cal = bus, calibration
        self.max_speed_dps, self.anti_backlash = max_speed_dps, anti_backlash
        self._sleep, self._clock = sleep, clock
        self.angles = tuple(start)

    @property
    def limits(self):
        """((yaw_min, yaw_max), (pitch_min, pitch_max)) in degrees."""
        return self.cal.yaw.limits_deg, self.cal.pitch.limits_deg

    def _send(self, yaw, pitch):
        self.bus.position(self.cal.yaw.servo, round(self.cal.yaw.us_for(yaw)))
        self.bus.position(self.cal.pitch.servo, round(self.cal.pitch.us_for(pitch)))

    def _run(self, waypoints):
        t0 = self._clock()
        for k, (yaw, pitch) in enumerate(waypoints, 1):
            self._send(yaw, pitch)
            self.angles = (yaw, pitch)
            wait = t0 + k * motion.TICK_S - self._clock()
            if wait > 0:
                self._sleep(wait)

    def point(self, yaw, pitch, speed_dps=None):
        """Move smoothly to (yaw, pitch) degrees; ValueError if out of range."""
        for axis, value in ((self.cal.yaw, yaw), (self.cal.pitch, pitch)):
            axis.us_for(value)   # raises if outside the calibrated range
        speed = speed_dps or self.max_speed_dps
        target = (float(yaw), float(pitch))
        via = target
        if self.anti_backlash:
            # approach from below: aim short by the backlash on any axis we'd otherwise come down to
            via = tuple(
                axis.clamp(t - axis.backlash_deg) if t < a else t
                for axis, a, t in ((self.cal.yaw, self.angles[0], target[0]),
                                   (self.cal.pitch, self.angles[1], target[1])))
        self._run(motion.plan(self.angles, via, speed))
        if via != target:
            self._run(motion.plan(via, target, speed / 3))
        return self.angles

    def centre(self, speed_dps=None):
        return self.point(0.0, 0.0, speed_dps)
