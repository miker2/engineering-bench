"""Gear-health summary on synthetic sweeps with known backlash and faults."""

import unittest

from servobench.analysis import summarise

US = list(range(600, 2401, 20))


def angle(us, offset=0.0):
    return 0.1 * (us - 1500) + offset  # 10 deg per 100 us


def result(up_fn, down_fn, centre=(0.0, 0.5)):
    sweeps = []
    for _ in range(2):
        sweeps.append({"direction": "up", "points": [(u, up_fn(u)) for u in US]})
        sweeps.append({"direction": "down", "points": [(u, down_fn(u)) for u in reversed(US)]})
    return {"sweeps": sweeps, "centre_deg": list(centre)}


class SummaryTests(unittest.TestCase):
    def test_healthy_servo(self):
        s = summarise(result(lambda u: angle(u, -1.5), lambda u: angle(u, 1.5)))
        self.assertEqual(s["range_us"], [600, 2400])
        self.assertAlmostEqual(s["range_deg"], 180, delta=0.1)
        self.assertAlmostEqual(s["deg_per_100us"], 10, delta=0.01)
        self.assertAlmostEqual(s["backlash_deg_median"], 3, delta=0.01)
        self.assertEqual(s["repeatability_deg_max"], 0)
        self.assertEqual(s["uneven_steps_at_us"], [])
        self.assertEqual(s["missed_readings"], 0)
        self.assertEqual(s["centre_drift_deg"], 0.5)

    def test_flat_spot_is_flagged(self):
        def stuck(u):  # stripped teeth: the horn doesn't move between 1200 and 1300 us
            return angle(1200) if 1200 <= u <= 1300 else angle(u)
        s = summarise(result(stuck, stuck))
        self.assertTrue(any(1200 <= u < 1300 for u in s["uneven_steps_at_us"]))
        self.assertGreater(s["max_deviation_from_straight_deg"], 3)

    def test_missed_readings_are_counted(self):
        s = summarise(result(lambda u: None if u == 1000 else angle(u), angle,
                             centre=(0.0, None)))
        self.assertEqual(s["missed_readings"], 2)
        self.assertIsNone(s["centre_drift_deg"])


if __name__ == "__main__":
    unittest.main()
