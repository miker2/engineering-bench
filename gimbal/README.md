# gimbal

Point a two-servo pan/tilt camera gimbal at a yaw and pitch angle in
degrees. The angle-to-pulse calibration comes from the gimbal's own camera:
each axis is stepped slowly through its range while frames are captured,
and the camera's rotation between frames gives the real angle at every
pulse width.

**Conventions:** yaw is the azimuth about the pan axis, positive to the left
(anticlockwise seen from above), 0 where the camera faced at the start of
calibration. Pitch is the elevation above the plane perpendicular to the pan
axis, positive upward; with the base level, pitch 0 is horizontal. Pitch
doesn't change as the gimbal pans, even if the pan axis leans relative to
the camera (see Geometry).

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

- measures the direction of each servo's axis (the starting view's centre
  swings around a cone centred on the axis), robustly, ignoring bad matches;
  each table holds the servo's true rotation about its own axis.

The result is saved to `~/.config/gimbal/calibration.json` (`gimbal show`
prints it). It's a table, so a servo that isn't linear is still mapped
correctly; angles outside the calibrated range are refused.

For a good calibration: a well-lit scene with texture, mostly a few metres
away (nearby objects add parallax, as the camera isn't exactly on both
axes), that stays still during the sweep.

## Geometry

If the pan axis isn't square to the camera (a base that isn't level, a
camera mounted pitched on its cradle, a horn a spline tooth off), panning
swings the view through a cone, and simple yaw/pitch would let pitch drift
as you pan. `kinematics.Kinematics` models the measured axes instead:
`point(yaw, pitch)` solves for the servo rotations that aim the camera in
that direction. On the first gimbal, the pan axis leaned 15.6 deg from the
camera's "up" at 1500/1500 us, and modelling it cut the pitch error at
30 deg yaw from 3.5 deg to about 0.5 deg.

A two-axis gimbal can aim the camera anywhere in range but can't control
its roll, so with a leaning pan axis the horizon tilts slightly as it pans.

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

## 3D scan

With a RealSense on the gimbal, `gimbal scan` sweeps the whole calibrated
range and builds a coloured 3D map of what it saw:

    gimbal scan results/scan-1 --whep http://<host>:8889/<path>/whep --depth-host <host>

- **Depth** comes straight from the RealSense's depth V4L2 node on the
  machine it's plugged into (`rs_v4l2_depth.py`, started over SSH; needs
  only Python and numpy there, no librealsense), so the colour stream keeps
  running for other programs. Each pose keeps the median of 6 frames.
- **Poses**: a grid over both servos' calibrated ranges (15 x 12 deg steps
  by default, 72 poses, about 2.5 minutes), visited without long jumps.
- **Map**: each depth pixel is placed with the gimbal's calibrated axes.
  The depth focal length and the camera's offset from the rotation centre
  are fitted by making neighbouring poses agree. Points are coloured from
  the colour camera, levelled (Z up along the pan axis, X along yaw 0) and
  averaged into 1 cm voxels. Output: `map.ply` (open in MeshLab or
  CloudCompare), `map.json`, and top-down/perspective previews.

COLMAP-style structure-from-motion isn't used: the gimbal only rotates the
camera, so the views have almost no baseline to triangulate from; measured
depth does the job instead. `gimbal map SCAN_DIR OUT` rebuilds the map from
saved frames.

## Face tracking

```
gimbal track --face-host jetson-agx
```

Follows the largest face and stays on it (nearest to where it was) when
others appear. With no face for 2 s it eases back to neutral: yaw 0,
pitch 0, level and straight ahead. Ctrl-C (or `--duration S`) also returns
to neutral before stopping.

- **Detection runs on the camera's machine.** `face_server.py` reads the
  camera from MediaMTX over local RTSP (hardware decode) and runs OpenCV's
  YuNet face detector, about 14 ms a frame, 55-60 detections a second on
  the Jetson AGX Orin. Only the face boxes cross the network (JSON lines over
  SSH). The model is fetched from the OpenCV model zoo on first use.
- **Overlay.** It also publishes the frames with boxes drawn on them as a
  second stream, `faces`, next to the camera's `cam`:
  http://jetson-agx:8889/faces/ (`--no-overlay` to skip). MediaMTX only
  accepts publishers on known paths, so its config needs a `faces:` entry
  under `paths:`.
- **Latency compensation.** A face's direction is worked out using the pose
  the gimbal had when that frame was taken, so the target stays fixed in the
  room while the camera moves, rather than being chased through the delay.
  Servo command to detection is about 0.24 s (`--latency`); set too low, the
  tracker overshoots. Through the SRT/MPEG-TS path it was 0.4-0.55 s.
- **Control.** A 50 Hz loop steers the command toward the smoothed target:
  proportional (4 /s), capped at 90 deg/s (`--speed`), with a small deadband
  against detection jitter, then 30 deg/s back to neutral (`--return-speed`).
  Targets are clamped to the calibrated range.

## Modules

| Module | Role |
| --- | --- |
| `calibration.py` | Angle <-> pulse-width tables per axis; load/save |
| `motion.py` | Smooth point-to-point move planning |
| `control.py` | `Gimbal`: rate-limited, calibrated moves through any servo bus |
| `kinematics.py` | Pointing direction <-> servo rotations, for measured axis directions |
| `rotation.py` | Focal length and yaw/pitch from homographies (numpy only) |
| `features.py` | Homography between frames from ORB matches (OpenCV) |
| `fit.py` | Sweep frames -> angles -> axis calibrations |
| `sweep.py` | Stepping an axis while capturing frames; saving/loading sweeps |
| `feed.py` | Latest frame from a WHEP (WebRTC) stream |
| `rs_v4l2_depth.py` | Runs next to the RealSense: depth frames over raw V4L2 |
| `depth.py` | `RemoteDepth`: starts that reader over SSH and fetches frames |
| `scan.py` | Full-range pose grid and depth + colour capture |
| `mapping.py` | Scan -> fitted, coloured, levelled point cloud; PLY; previews |
| `face_server.py` | Runs next to the camera: YuNet face detection, annotated stream |
| `faces.py` | `RemoteFaces`: starts that detector over SSH and keeps the latest faces |
| `tracking.py` | `FaceTracker`: latency-compensated face following; neutral when none |

## Tests

    cd gimbal && python -m unittest discover -s tests
