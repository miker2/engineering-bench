"""Command line for bench tests.

  python -m servobench range --servo 1 --marker pair --label disk
  python -m servobench range --servo 2 --marker flag --color green --label hs311
"""

import argparse
import sys
from pathlib import Path

from . import analysis, report
from .arduino import DEFAULT_PORT, ArduinoReset, MotorTester, NotMotorTester
from .camera import Camera
from .range_test import RangeTest, Settings
from .vision import LocateError, MarkerSpec, draw_location



def range_command(args):
    spec = MarkerSpec(kind=args.marker, arms=args.arms, color=args.color, white=args.white)
    settings = Settings(step_us=args.step, confirm_us=args.confirm_us,
                        smooth_cycles=args.smooth_cycles,
                        smooth_leg_s=args.smooth_seconds)
    center = None if args.center == "auto" else tuple(float(v) for v in args.center.split(","))
    camera = Camera(args.camera)
    camera.ensure_streaming()
    results_dir = args.results.expanduser()
    results_dir.mkdir(parents=True, exist_ok=True)
    name = f"servo-range-SER{args.servo}" + (f"-{args.label}" if args.label else "")

    for servo, _ in args.park:
        if servo == args.servo:
            raise RuntimeError(f"can't park SER{servo}: it's the servo under test")

    with MotorTester(args.port) as tester, camera.recording(name) as rec:
        for servo, us in args.park:  # hold other servos still, e.g. clear of the test horn
            tester.position(servo, us)
            print(f"Holding SER{servo} at {us} us")
        stem = results_dir / Path(rec["file"]).stem
        print(f"Recording {rec['file']}")
        test = RangeTest(tester, args.servo, camera, spec, settings)
        loc, frame = test.locate(center, args.radius)
        if loc:
            draw_location(frame, loc).save(f"{stem}_locate.jpg")
            print(f"Found the shaft at ({loc.center[0]:.0f}, {loc.center[1]:.0f}), "
                  f"marker reaches {loc.radius:.0f} px (see {stem.name}_locate.jpg)")
        result = test.run()
    result["recording"] = rec["file"]
    result["recording_frames"] = rec.get("frames")

    report.save_json(result, stem.with_suffix(".json"))  # raw data first, in case analysis fails
    result["summary"] = analysis.summarise(result)
    report.save_json(result, stem.with_suffix(".json"))
    report.chart(result, stem.with_suffix(".png"))
    print("\nSummary:")
    for k, v in result["summary"].items():
        print(f"  {k}: {v}")
    print(f"Saved {stem}.json and .png; video in ~/Videos/camstream/{rec['file']}")


def park_arg(text):
    """"2:1450" -> (2, 1450)."""
    try:
        servo, us = (int(v) for v in text.split(":"))
    except ValueError:
        raise argparse.ArgumentTypeError("use SERVO:US, e.g. 2:1450")
    return servo, us


def main(argv=None):
    ap = argparse.ArgumentParser(prog="servobench", description="Camera-checked bench tests.")
    sub = ap.add_subparsers(dest="command", required=True)

    r = sub.add_parser("range", help="find a servo's range and check its gears",
                       description="Find a servo's real range of motion with the camera, check "
                                   "its gears, and record it all as H.264.")
    r.add_argument("--servo", type=int, choices=(1, 2), required=True)
    r.add_argument("--marker", choices=("pair", "flag", "arms"), required=True,
                   help="pair: two opposite marks (angle repeats every 180 deg); "
                        "flag: one flag or horn arm; arms: a horn with --arms evenly "
                        "spaced arms (angle repeats every 360/arms deg)")
    r.add_argument("--arms", type=int, default=4, help="number of horn arms for --marker arms")
    r.add_argument("--color", choices=("white", "green"), default="white", help="marker colour")
    r.add_argument("--white", type=float, default=185,
                   help="brightness (0-255) a white marker must exceed; raise it if the "
                        "background is picked up, lower it in dim light")
    r.add_argument("--center", default="auto",
                   help="shaft position in the image as x,y, or auto (default) to find it")
    r.add_argument("--radius", type=float, default=None, help="how far from the shaft to look (px)")
    r.add_argument("--label", default="", help="name for the recording, e.g. hs311")
    r.add_argument("--step", type=int, default=20,
                   help="microseconds per step; 10 is gentler on micro servos' end stops")
    r.add_argument("--confirm-us", type=int, default=40,
                   help="how far past an apparent end stop to probe before believing it "
                        "(raise it, e.g. 200, if a servo has a sluggish band)")
    r.add_argument("--smooth-cycles", type=int, default=2,
                   help="smooth limit-to-limit-and-back sweeps at the end (0 to skip)")
    r.add_argument("--smooth-seconds", type=float, default=4.0,
                   help="seconds per limit-to-limit leg of the smooth sweep")
    r.add_argument("--park", type=park_arg, action="append", default=[], metavar="SERVO:US",
                   help="hold another servo at a pulse width during the test, e.g. 2:1450 "
                        "to keep its horn out of the way (repeatable)")
    r.add_argument("--port", default=DEFAULT_PORT,
                   help="the Arduino's serial port (default: $MOTOR_TESTER_PORT or /dev/ttyUSB0)")
    r.add_argument("--camera", default="video4", help="camstream source id")
    r.add_argument("--results", type=Path, default=Path("results"),
                   help="folder for the JSON, chart and locate image (default ./results)")
    r.set_defaults(func=range_command)

    args = ap.parse_args(argv)
    try:
        args.func(args)
    except (NotMotorTester, ArduinoReset, LocateError, RuntimeError) as e:
        sys.exit(f"Stopped: {e}")
