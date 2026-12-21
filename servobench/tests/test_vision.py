"""Vision on synthetic frames: a marker drawn at known angles on a wood-like background."""

import math
import unittest

import numpy as np
from PIL import Image, ImageDraw

from servobench.vision import AngleMeter, LocateError, MarkerSpec, find_shaft, wrap_near

PIVOT = (300.0, 240.0)
FILL = {"white": (235, 238, 240), "green": (40, 200, 60)}


def draw_arms(d, centre, angle_deg, n, colour, lengths=(95, 80, 90, 85)):
    """A horn with n arms round a hub with a dark screw."""
    cx, cy = centre
    for k in range(n):
        a = math.radians(angle_deg + k * 360 / n)
        d.line([(cx, cy), (cx + math.cos(a) * lengths[k], cy + math.sin(a) * lengths[k])],
               fill=colour, width=16)
    d.ellipse([cx - 16, cy - 16, cx + 16, cy + 16], fill=colour)
    d.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=(10, 10, 10))


def frame(angle_deg, kind="flag", color="white", seed=0, arms=4, label_near=False):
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
    if label_near == "side":  # a static white object the flag's edge touches at -90 deg
        d.rectangle([PIVOT[0] + 10, PIVOT[1] - 80, PIVOT[0] + 45, PIVOT[1] - 40], fill=(240, 240, 240))
    elif label_near:  # a white label just above the shaft, which the horn passes over
        d.rectangle([PIVOT[0] - 12, PIVOT[1] - 70, PIVOT[0] + 12, PIVOT[1] - 50], fill=(240, 240, 240))
    if kind == "arms":
        draw_arms(d, (520, 330), 20, 4, FILL[color])   # a second servo's horn that doesn't move
        draw_arms(d, PIVOT, angle_deg, arms, FILL[color])
    elif kind == "flag":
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

    def check_arms(self, n):
        spec = MarkerSpec("arms", "green", arms=n)
        meter = AngleMeter(spec, PIVOT, radius=110)
        for angle in (-50, -20, 0, 15, 40, 55):
            got = meter.raw(frame(angle, "arms", "green", seed=angle + 300, arms=n))
            self.assertIsNotNone(got, angle)
            self.assertLess(abs(wrap_near(got, angle, spec.period) - angle), 3, (n, angle, got))

    def test_cross_horn(self):
        self.check_arms(4)

    def test_two_arm_bar(self):
        self.check_arms(2)

    def test_three_arm_horn(self):
        self.check_arms(3)

    def test_cross_unwraps_past_90(self):
        meter = AngleMeter(MarkerSpec("arms", "green", arms=4), PIVOT, radius=110)
        readings = [meter.measure([frame(a, "arms", "green", seed=a)], max_jump=25)
                    for a in range(0, 211, 15)]
        self.assertLess(abs(readings[-1] - 210), 3)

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
    def frames(self, kind, color="white", arms=4, angles=(40, 65, 90, 115, 140)):
        return [frame(a, kind, color, seed=i, arms=arms) for i, a in enumerate(angles)]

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

    def test_finds_cross_hub_when_end_positions_look_alike(self):
        # 0 and 90 deg look the same for a cross; the other servo's horn is still.
        frames = self.frames("arms", "green", 4, angles=(0, 22, 45, 68, 90))
        loc = find_shaft(frames, MarkerSpec("arms", "green", arms=4))
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)
        self.assertTrue(loc.static[347, 567])  # an arm of the other horn is marked static

    def test_finds_three_arm_hub(self):
        loc = find_shaft(self.frames("arms", "green", 3), MarkerSpec("arms", "green", arms=3))
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)

    def test_finds_bar_centre_with_screw_over_hub(self):
        frames = self.frames("arms", "green", 2)
        loc = find_shaft(frames, MarkerSpec("arms", "green", arms=2))
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)

    def test_label_the_horn_passes_over_is_static(self):
        spec = MarkerSpec("arms", "white", arms=2)
        frames = [frame(a, "arms", "white", seed=i, arms=2, label_near=True)
                  for i, a in enumerate((50, 70, 90, 110, 130))]  # 90 lies over the label
        loc = find_shaft(frames, spec)
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)
        self.assertTrue(loc.static[int(PIVOT[1] - 60), int(PIVOT[0])])
        meter = AngleMeter(spec, loc.center, loc.radius, loc.static)
        for angle in (60, 90, 120):
            got = meter.raw(frame(angle, "arms", "white", seed=angle, arms=2, label_near=True))
            self.assertLess(abs(wrap_near(got, angle, 180) - angle), 3, (angle, got))

    def test_flag_touching_a_static_object(self):
        spec = MarkerSpec("flag")
        angles = range(-130, -49, 10)  # 9 positions, like the real test; a few touch the static block
        frames = [frame(a, "flag", seed=i, label_near="side") for i, a in enumerate(angles)]
        loc = find_shaft(frames, spec)
        self.assertLess(math.dist(loc.center, PIVOT), 4, loc.center)

    def test_nothing_moving(self):
        with self.assertRaises(LocateError):
            find_shaft([frame(90, seed=i) for i in range(5)], MarkerSpec("flag"))


if __name__ == "__main__":
    unittest.main()
