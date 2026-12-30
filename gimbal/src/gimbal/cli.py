"""Command line for the pan/tilt gimbal.

  gimbal calibrate --whep http://<host>:8889/<path>/whep --yaw-servo 2 --pitch-servo 1
  gimbal fit SWEEP_DIR                 # redo the fit from saved frames
  gimbal point 30 -10                  # yaw 30 deg left, pitch 10 deg down
  gimbal show                          # print the calibration
  gimbal scan OUT --whep URL --depth-host HOST   # full-range depth scan + 3D map
  gimbal map SCAN_DIR OUT              # rebuild the 3D map from a saved scan
  gimbal track --face-host HOST        # follow a face; neutral when there's none
"""

import argparse
import datetime
import sys
from pathlib import Path

from .calibration import DEFAULT_PATH, GimbalCalibration
from .control import Gimbal


def _tester(port):
    from servobench.arduino import MotorTester   # this repo's Arduino driver
    return MotorTester(port)


def _fit(sweeps, servos, args):
    from .features import Matcher
    from .fit import calibrate
    h, w = next(iter(sweeps.values()))[0].image.shape
    previous = None
    if set(sweeps) != {"yaw", "pitch"} or getattr(args, "keep_geometry", False):
        previous = GimbalCalibration.load(args.calibration)   # keep the other axis / the geometry
    cal = calibrate(sweeps, servos, Matcher(), w, h, args.focal, previous,
                    keep_geometry=getattr(args, "keep_geometry", False))
    cal.notes["calibrated"] = datetime.date.today().isoformat()
    path = cal.save(args.calibration)
    _describe(cal)
    print(f"\nSaved to {path}")


def calibrate_command(args):
    from . import sweep
    from .feed import WhepFeed
    feed = WhepFeed(args.whep)
    servos = {"yaw": args.yaw_servo, "pitch": args.pitch_servo}
    sweeps = {}
    with _tester(args.port) as bus:
        for axis in args.axes:
            print(f"Sweeping {axis} (SER{servos[axis]})")
            sweeps[axis] = sweep.sweep_axis(bus, feed, servos[axis], reach=args.reach, step=args.step)
    frames = Path(args.frames or Path(args.calibration).expanduser().parent / "last-sweep")
    sweep.save(frames, sweeps, servos)
    print(f"Frames saved to {frames}")
    _fit(sweeps, servos, args)


def fit_command(args):
    from . import sweep
    sweeps, servos = sweep.load(args.directory)
    _fit(sweeps, servos, args)


def _describe(cal):
    n = cal.notes
    if "focal_px" in n:
        print(f"Camera: focal length {n['focal_px']} px at {n['image_width']} px wide "
              f"(horizontal field of view {n['hfov_deg']} deg)")
    for name, axis in (("yaw", cal.yaw), ("pitch", cal.pitch)):
        lo, hi = axis.limits_deg
        extra = n.get(name, {})
        print(f"{name:5s} SER{axis.servo}: {lo:+.1f} .. {hi:+.1f} deg, "
              f"{extra.get('deg_per_100us', float('nan')):+.2f} deg per 100 us, backlash {axis.backlash_deg} deg"
              + (f", {extra['dropped']} outliers dropped" if "dropped" in extra else ""))


def show_command(args):
    _describe(GimbalCalibration.load(args.calibration))


def point_command(args):
    cal = GimbalCalibration.load(args.calibration)
    with _tester(args.port) as bus:
        g = Gimbal(bus, cal, anti_backlash=not args.no_anti_backlash)
        g.centre()  # servos start released: begin from a known place
        g.point(args.yaw, args.pitch, args.speed)
        print(f"At yaw {args.yaw:+.1f}, pitch {args.pitch:+.1f} deg")
        if args.hold:
            input("Holding; press Enter to centre and release...")
            g.centre(args.speed)


def scan_command(args):
    from . import mapping, scan
    from .depth import RemoteDepth
    from .feed import WhepFeed
    cal = GimbalCalibration.load(args.calibration)
    poses = scan.plan(cal, args.pan_step, args.tilt_step)
    print(f"{len(poses)} poses")
    raw = Path(args.out) / "raw"
    with RemoteDepth(args.depth_host, args.depth_device) as depth, _tester(args.port) as bus:
        feed = WhepFeed(args.whep, mode="RGB")
        scan.capture(bus, cal, depth, feed, raw, poses)
    mapping.build(raw, args.out)
    print(f"Map: {Path(args.out) / 'map.ply'}")


def map_command(args):
    from . import mapping
    mapping.build(args.scan_dir, args.out, args.voxel)
    print(f"Map: {Path(args.out) / 'map.ply'}")


def track_command(args):
    import signal
    from .faces import RemoteFaces
    from .tracking import FaceTracker
    cal = GimbalCalibration.load(args.calibration)
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    with RemoteFaces(args.face_host, score=args.score, publish=None if args.no_overlay else "faces") as faces, _tester(args.port) as bus:
        print(f"Tracking faces (detector on {args.face_host}); Ctrl-C to stop")
        FaceTracker(bus, cal, faces, latency_s=args.latency, lost_after_s=args.lost_after,
                    track_speed_dps=args.speed, return_speed_dps=args.return_speed).run(
            should_stop=lambda: bool(stop) or not faces.alive, duration_s=args.duration)
        if not faces.alive:
            print(f"the face detector stopped: {faces.last_error}")
    print("Back at neutral; servos released")


def main(argv=None):
    p = argparse.ArgumentParser(prog="gimbal", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--calibration", default=str(DEFAULT_PATH), help="calibration file")
    p.add_argument("--port", default=None,
                   help="Arduino serial port (default: $MOTOR_TESTER_PORT or /dev/ttyUSB0)")
    sub = p.add_subparsers(dest="command", required=True)

    c = sub.add_parser("calibrate", help="sweep both axes and fit angles from the camera's view")
    c.add_argument("--whep", required=True, help="WHEP URL of the gimbal camera's stream")
    c.add_argument("--yaw-servo", type=int, default=2)
    c.add_argument("--pitch-servo", type=int, default=1)
    c.add_argument("--axes", nargs="+", choices=("pitch", "yaw"), default=["pitch", "yaw"],
                   help="axes to sweep; the others keep their saved calibration")
    c.add_argument("--keep-geometry", action="store_true",
                   help="keep the saved axis directions (when the far frames are unreliable)")
    c.add_argument("--reach", type=int, default=500, help="us either side of 1500 (default 500)")
    c.add_argument("--step", type=int, default=25, help="us per step (default 25)")
    c.add_argument("--frames", help="where to keep the sweep frames")
    c.add_argument("--focal", type=float, help="camera focal length in px, if known")
    c.set_defaults(func=calibrate_command)

    f = sub.add_parser("fit", help="fit a calibration from saved sweep frames")
    f.add_argument("directory")
    f.add_argument("--focal", type=float, help="camera focal length in px, if known")
    f.add_argument("--keep-geometry", action="store_true", help="keep the saved axis directions")
    f.set_defaults(func=fit_command)

    s = sub.add_parser("show", help="print the calibration")
    s.set_defaults(func=show_command)

    pt = sub.add_parser("point", help="move to a yaw/pitch angle")
    pt.add_argument("yaw", type=float, help="degrees, positive = left")
    pt.add_argument("pitch", type=float, help="degrees, positive = up")
    pt.add_argument("--speed", type=float, default=60, help="peak speed, deg/s (default 60)")
    pt.add_argument("--hold", action="store_true", help="wait for Enter, then centre")
    pt.add_argument("--no-anti-backlash", action="store_true")
    pt.set_defaults(func=point_command)

    sc = sub.add_parser("scan", help="sweep the full range capturing depth + colour, then build a 3D map")
    sc.add_argument("out", help="output directory (raw frames go in OUT/raw)")
    sc.add_argument("--whep", required=True, help="WHEP URL of the colour stream")
    sc.add_argument("--depth-host", required=True, help="SSH host the RealSense is plugged into")
    sc.add_argument("--depth-device", default="/dev/video0", help="its depth V4L2 node")
    sc.add_argument("--pan-step", type=float, default=15.0)
    sc.add_argument("--tilt-step", type=float, default=12.0)
    sc.set_defaults(func=scan_command)

    mp = sub.add_parser("map", help="build the 3D map from a saved scan")
    mp.add_argument("scan_dir"); mp.add_argument("out")
    mp.add_argument("--voxel", type=float, default=0.01, help="voxel size in metres (default 0.01)")
    mp.set_defaults(func=map_command)

    tr = sub.add_parser("track", help="keep the camera on a face; back to neutral when there's none")
    tr.add_argument("--face-host", required=True, help="SSH host the camera is on (runs the detector)")
    tr.add_argument("--latency", type=float, default=0.24,
                    help="servo command to detection delay, s (measured 0.24 on the Jetson over RTSP)")
    tr.add_argument("--no-overlay", action="store_true", help="don't publish the annotated 'faces' stream")
    tr.add_argument("--lost-after", type=float, default=2.0, help="seconds without a face before going neutral")
    tr.add_argument("--speed", type=float, default=90.0, help="max tracking speed, deg/s")
    tr.add_argument("--return-speed", type=float, default=30.0, help="speed back to neutral, deg/s")
    tr.add_argument("--score", type=float, default=0.7, help="face detection threshold")
    tr.add_argument("--duration", type=float, help="stop after this many seconds")
    tr.set_defaults(func=track_command)

    args = p.parse_args(argv)
    try:
        args.func(args)
    except (ValueError, FileNotFoundError, RuntimeError) as e:
        sys.exit(f"gimbal: {e}")


if __name__ == "__main__":
    main()
