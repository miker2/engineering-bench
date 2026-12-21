"""Vision on synthetic frames: a marker drawn at known angles on a wood-like background."""

import math
import unittest

import numpy as np
from PIL import Image, ImageDraw

from servobench.vision import AngleMeter, LocateError, MarkerSpec, find_shaft, wrap_near

PIVOT = (300.0, 240.0)
FILL = {"white": (235, 238, 240), "green": (40, 200, 60)}


def frame(angle_deg, kind="flag", color="white", seed=0):
    """A 640x480 frame: wood-ish noise, a static white label, and the marker at angle_deg."""
    rng = np.random.default_rng(seed)
    base = np.zeros((480, 640, 3))
    base[..., 0], base[..., 1], base[..., 2] = 160, 135, 105  # light wood
    base += rng.normal(0, 8, base.shape)
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    d.rectangle([250, 120, 350, 300], fill=(20, 20, 20))           # servo body
    d.text((262, 140), "HS-311 LABEL", fill=(240, 240, 240))       # static white text
    a = math.radians(angle_deg)
    ux, uy = math.cos(a), math.sin(a)          # along the marker
    nx, ny = -uy, ux                           # across it
    cx, cy = PIVOT
    if kind == "flag":
        pts = [(cx + nx * 14 - ux * 12, cy + ny * 14 - uy * 12),
               (cx - nx * 14 - ux * 12, cy - ny * 14 - uy * 12),
               (cx - nx * 14 + ux * 90, cy - ny * 14 + uy * 90),
               (cx + nx * 14 + ux * 90, cy + ny * 14 + uy * 90)]
        d.polygon(pts, fill=FILL[color])
        d.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=(10, 10, 10))  # the screw
    else:
        d.ellipse([cx - 85, cy - 85, cx + 85, cy + 85], fill=(25, 25, 25))  # black disk
        for sign, length in ((1, 75), (-1, 60)):  # marks of different lengths
            p0 = (cx + sign * ux * 35, cy + sign * uy * 35)
            p1 = (cx + sign * ux * length, cy + sign * uy * length)
            d.line([p0, p1], fill=(170, 170, 170), width=5)  # dimmer than bright wood
    return np.asarray(img).astype(float)


class AngleTests(unittest.TestCase):
    def check_angles(self, spec, kind):
        meter = AngleMeter(spec, PIVOT, radius=110)
        for angle in (-120, -60, 0, 45, 100, 170):
            got = meter.raw(frame(angle, kind, spec.color, seed=angle + 200))
            self.assertIsNotNone(got, angle)
            self.assertLess(abs(wrap_near(got, angle, spec.period) - angle), 3, (angle, got))

    def test_white_flag(self):
        self.check_angles(MarkerSpec("flag", "white"), "flag")

    def test_green_flag(self):
        self.check_angles(MarkerSpec("flag", "green"), "flag")

    def test_dim_pair_marks(self):
        self.check_angles(MarkerSpec("pair", "white"), "pair")

    def test_unwraps_past_180(self):
        spec = MarkerSpec("pair")
        meter = AngleMeter(spec, PIVOT, radius=110)
        readings = [meter.measure([frame(a, "pair", seed=a)], max_jump=25) for a in range(0, 241, 15)]
        self.assertLess(abs(readings[-1] - 240), 3)

    def test_rejects_impossible_jump(self):
        meter = AngleMeter(MarkerSpec("flag"), PIVOT, radius=110)
        meter.measure([frame(0)])
        self.assertIsNone(meter.measure([frame(90)], max_jump=25))
        self.assertLess(abs(meter.last), 3)  # kept the last good reading


class LocateTests(unittest.TestCase):
    def frames(self, kind, color="white"):
        return [frame(a, kind, color, seed=i) for i, a in enumerate((40, 65, 90, 115, 140))]

    def test_finds_flag_pivot(self):
        loc = find_shaft(self.frames("flag"), MarkerSpec("flag"))
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)
        self.assertTrue(loc.static[150, 280])  # the label text is marked static

    def test_finds_green_flag_pivot(self):
        loc = find_shaft(self.frames("flag", "green"), MarkerSpec("flag", "green"))
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)

    def test_finds_disk_centre_despite_uneven_marks(self):
        loc = find_shaft(self.frames("pair"), MarkerSpec("pair"))
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)

    def test_nothing_moving(self):
        with self.assertRaises(LocateError):
            find_shaft([frame(90, seed=i) for i in range(5)], MarkerSpec("flag"))


if __name__ == "__main__":
    unittest.main()
