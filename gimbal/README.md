# gimbal

Point a two-servo pan/tilt camera gimbal at a yaw and pitch angle in
degrees. The angle-to-pulse calibration comes from the gimbal's own camera:
each axis is stepped slowly through its range while frames are captured,
and the camera's rotation between frames gives the real angle at every
pulse width.

**Conventions:** yaw is positive to the left (anticlockwise seen from above),
pitch is positive upward, and 0 deg on both axes is where calibration
started (both servos at 1500 us).

## Install

    pip install -e ./servobench           # the Arduino driver (motor_tester sketch)
    pip install -e "./gimbal[calibrate]"  # [calibrate] adds OpenCV and WebRTC

## Calibrate

The camera's stream must be reachable over WebRTC (WHEP), for example from
MediaMTX at `http://<host>:8889/<path>/whep`.

    gimbal calibrate --whep http://<host>:8889/<path>/whep --yaw-servo 2 --pitch-servo 1

Each axis goes 1500 -> 2000 -> 1000 -> 1500 us in 25 us steps, holding about
a second per step so each frame is sharp. If the view stops changing while
an axis is still moving outward, the sweep takes that as a mechanical stop,
backs off and keeps clear of it. The frames are saved, so the fit can be
redone without moving anything (`gimbal fit DIR`).

Each step is a short eased move (about 0.3 s), not a jump: a sudden step
jerks everything the servo carries, which is hard on a horn's spline.

To redo one axis, for example after refitting a horn, keep the other's
calibration and the camera's focal length:

    gimbal calibrate --whep ... --axes yaw

The fit:

- matches ORB features between each frame and the starting frame and fits a
  homography (frames that no longer overlap it are chained through the last
  one that did);
- finds the camera's focal length as the value that makes those homographies
  pure rotations (self-calibration: no checkerboard needed);
- reads yaw and pitch from each rotation, drops outliers (bad matches),
  averages both approach directions per pulse width, and reports the gap
  between them as backlash.

The result is saved to `~/.config/gimbal/calibration.json` (`gimbal show`
prints it). It's a table, so a servo that isn't linear is still mapped
correctly; angles outside the calibrated range are refused.

For a good calibration: a well-lit scene with texture, mostly a few metres
away (nearby objects add parallax, as the camera isn't exactly on both
axes), that stays still during the sweep.

## Point

    gimbal point 30 -10 --speed 45 --hold

From Python:

```python
from gimbal import Gimbal, GimbalCalibration
from servobench.arduino import MotorTester

with MotorTester() as bus:
    g = Gimbal(bus, GimbalCalibration.load(), max_speed_dps=60)
    g.centre()
    g.point(25, 10)    # 25 deg left, 10 deg up
```

Moves follow a minimum-jerk profile (smooth start and stop) updated every
20 ms, limited to the peak speed you set. With `anti_backlash` (on by
default) each move finishes by approaching the target from below on each
axis, so the gear slop always sits on the same side.

The servos can't report their position, so a `Gimbal` assumes it starts at
centre; if they were released elsewhere, the first move starts with a jump.
`MotorTester` releases the servos when it closes.

## Modules

| Module | Role |
| --- | --- |
| `calibration.py` | Angle <-> pulse-width tables per axis; load/save |
| `motion.py` | Smooth point-to-point move planning |
| `control.py` | `Gimbal`: rate-limited, calibrated moves through any servo bus |
| `rotation.py` | Focal length and yaw/pitch from homographies (numpy only) |
| `features.py` | Homography between frames from ORB matches (OpenCV) |
| `fit.py` | Sweep frames -> angles -> axis calibrations |
| `sweep.py` | Stepping an axis while capturing frames; saving/loading sweeps |
| `feed.py` | Latest frame from a WHEP (WebRTC) stream |

## Tests

    cd gimbal && python -m unittest discover -s tests
