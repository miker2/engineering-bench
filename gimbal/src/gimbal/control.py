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
        self.kin = calibration.kinematics
        self.max_speed_dps, self.anti_backlash = max_speed_dps, anti_backlash
        self._sleep, self._clock = sleep, clock
        self.angles = tuple(start)

    @property
    def pitch_limits(self):
        """(lowest, highest) reachable pitch in degrees; it doesn't depend on yaw."""
        a, b = (self.kin.pointing(0.0, th)[1] for th in self.cal.pitch.limits_deg)
        return min(a, b), max(a, b)

    def servo_us(self, yaw, pitch):
        """(yaw servo us, pitch servo us) for a pointing angle; ValueError if unreachable."""
        psi, theta = self.kin.servo_angles(yaw, pitch, self.cal.pitch.limits_deg)
        return self.cal.yaw.us_for(psi), self.cal.pitch.us_for(theta)

    def _send(self, yaw, pitch):
        yaw_us, pitch_us = self.servo_us(yaw, pitch)
        self.bus.position(self.cal.yaw.servo, round(yaw_us))
        self.bus.position(self.cal.pitch.servo, round(pitch_us))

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
        self.servo_us(yaw, pitch)   # raises if the target is out of reach
        speed = speed_dps or self.max_speed_dps
        target = (float(yaw), float(pitch))
        via = target
        if self.anti_backlash:
            # approach from below: aim short by the backlash on any axis we'd otherwise come down to
            via = tuple(
                t - axis.backlash_deg if t < a else t
                for axis, a, t in ((self.cal.yaw, self.angles[0], target[0]),
                                   (self.cal.pitch, self.angles[1], target[1])))
            try:
                self.servo_us(*via)
            except ValueError:      # no room to overshoot at the edge of the range
                via = target
        self._run(motion.plan(self.angles, via, speed))
        if via != target:
            self._run(motion.plan(via, target, speed / 3))
        return self.angles

    def centre(self, speed_dps=None):
        return self.point(0.0, 0.0, speed_dps)
