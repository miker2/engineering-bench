"""Gimbal maths and control, without hardware or a camera."""

import math
import tempfile
import unittest

import numpy as np

from gimbal import motion, rotation
from gimbal.calibration import AxisCalibration, GimbalCalibration
from gimbal.control import Gimbal
from gimbal.fit import fit_axis


def calibration(backlash=0.0):
    # yaw rises with us; pitch falls with us (a servo mounted the other way round)
    return GimbalCalibration(AxisCalibration.linear(2, 10, backlash_deg=backlash),
                             AxisCalibration.linear(1, -10, backlash_deg=backlash))


class FakeBus:
    def __init__(self):
        self.sent = []

    def position(self, servo, us):
        self.sent.append((servo, us))

    def last(self, servo):
        return [u for s, u in self.sent if s == servo][-1]

    def history(self, servo):
        return [u for s, u in self.sent if s == servo]


class CalibrationTests(unittest.TestCase):
    def test_linear_round_trip(self):
        axis = AxisCalibration.linear(1, 10)
        self.assertEqual(axis.limits_deg, (-50, 50))
        self.assertAlmostEqual(axis.us_for(20), 1700)
        self.assertAlmostEqual(axis.deg_for(1700), 20)

    def test_reversed_axis(self):
        axis = AxisCalibration.linear(1, -10)
        self.assertAlmostEqual(axis.us_for(20), 1300)
        self.assertAlmostEqual(axis.deg_for(1300), 20)

    def test_nonlinear_table_interpolates(self):
        axis = AxisCalibration(1, [[1000, -40], [1500, 0], [2000, 50]])
        self.assertAlmostEqual(axis.us_for(25), 1750)
        self.assertAlmostEqual(axis.us_for(-20), 1250)

    def test_refuses_angles_outside_the_table(self):
        with self.assertRaises(ValueError):
            AxisCalibration.linear(1, 10).us_for(60)

    def test_rejects_non_monotonic_table(self):
        with self.assertRaises(ValueError):
            AxisCalibration(1, [[1000, 0], [1500, 10], [2000, 5]])

    def test_save_and_load(self):
        cal = calibration(1.2)
        cal.notes["focal_px"] = 457
        with tempfile.TemporaryDirectory() as d:
            back = GimbalCalibration.load(cal.save(f"{d}/sub/cal.json"))
        self.assertEqual(back.to_dict(), cal.to_dict())


class MotionTests(unittest.TestCase):
    def test_plan_ends_exactly_and_respects_speed(self):
        pts = motion.plan((0, 0), (30, -10), max_speed_dps=60)
        self.assertEqual(pts[-1], (30, -10))
        steps = np.abs(np.diff(np.array([(0, 0)] + pts), axis=0)).max(axis=0)
        self.assertLessEqual(steps[0] / motion.TICK_S, 60 * 1.01)

    def test_plan_eases_in_and_out(self):
        pts = [p[0] for p in motion.plan((0, 0), (40, 0), 40)]
        first, mid = pts[0], pts[len(pts) // 2] - pts[len(pts) // 2 - 1]
        self.assertLess(first, mid / 10)

    def test_zero_move(self):
        self.assertEqual(motion.plan((5, 5), (5, 5), 60), [(5, 5)])


class GimbalTests(unittest.TestCase):
    def make(self, **kw):
        bus = FakeBus()
        return bus, Gimbal(bus, calibration(kw.pop("backlash", 0.0)), sleep=lambda s: None, **kw)

    def test_point_sends_calibrated_pulses(self):
        bus, g = self.make(anti_backlash=False)
        g.point(20, 10)
        self.assertEqual(bus.last(2), 1700)   # yaw: +10 deg per 100 us
        self.assertEqual(bus.last(1), 1400)   # pitch: -10 deg per 100 us
        self.assertEqual(g.angles, (20, 10))

    def test_moves_are_gradual(self):
        bus, g = self.make(anti_backlash=False)
        g.point(40, 0, speed_dps=60)
        yaw = bus.history(2)
        self.assertGreater(len(yaw), 50)
        self.assertLessEqual(max(np.abs(np.diff(yaw))), 13)  # ~1.2 deg per 20 ms tick at peak

    def test_out_of_range_is_refused_before_moving(self):
        bus, g = self.make()
        with self.assertRaises(ValueError):
            g.point(0, 70)
        self.assertEqual(bus.sent, [])

    def test_anti_backlash_approaches_from_below(self):
        bus, g = self.make(backlash=2.0, start=(30, 0))
        g.point(10, 0)
        yaw_deg = [(u - 1500) / 10 for u in bus.history(2)]
        self.assertAlmostEqual(min(yaw_deg), 8, delta=0.1)   # went 2 deg past...
        self.assertEqual(yaw_deg[-1], 10)                    # ...then came back up

    def test_no_overshoot_when_already_approaching_from_below(self):
        bus, g = self.make(backlash=2.0)
        g.point(10, 0)
        self.assertGreaterEqual(min((u - 1500) / 10 for u in bus.history(2)), 0)


class RotationTests(unittest.TestCase):
    W, H, F = 640, 360, 457.0

    def test_yaw_pitch_round_trip(self):
        for y, p in ((20, 0), (0, -15), (-35, 25), (45, 40)):
            np.testing.assert_allclose(rotation.yaw_pitch(rotation.rotation(y, p)), (y, p), atol=1e-9)

    def test_signs_match_the_image(self):
        centre = np.array([self.W / 2, self.H / 2, 1])
        q = rotation.homography(20, 0, self.F, self.W, self.H) @ centre
        self.assertGreater(q[0] / q[2], self.W / 2)   # turn left: scene moves right
        q = rotation.homography(0, 15, self.F, self.W, self.H) @ centre
        self.assertGreater(q[1] / q[2], self.H / 2)   # tilt up: scene moves down

    def test_focal_and_angles_from_homographies(self):
        rng = np.random.default_rng(1)
        Hs, truth = [], []
        for y, p in ((15, 0), (30, 0), (-25, 0), (0, 20), (0, -30), (10, 10)):
            H = rotation.homography(y, p, self.F, self.W, self.H)
            H = H + rng.normal(0, 1e-4, (3, 3)) * np.abs(H)    # a little fitting noise
            Hs.append(H); truth.append((y, p))
        f = rotation.estimate_focal(Hs, self.W, self.H)
        self.assertAlmostEqual(f, self.F, delta=0.03 * self.F)
        for H, (y, p) in zip(Hs, truth):
            R = rotation.rotation_from_homography(H, f, self.W, self.H)
            np.testing.assert_allclose(rotation.yaw_pitch(R), (y, p), atol=0.5)


class FitTests(unittest.TestCase):
    def test_fit_drops_outliers_and_measures_backlash(self):
        pts = []
        sweep = list(range(1500, 2001, 25)) + list(range(2000, 999, -25)) + list(range(1000, 1501, 25))
        prev = None
        for us in sweep:
            d = 0 if prev is None else int(np.sign(us - prev)); prev = us
            pts.append((us, 0.1 * (us - 1500) - 0.5 * d, d))   # 1 deg backlash
        pts[10] = (pts[10][0], 40.0, pts[10][2])                # one bad match
        axis, stats = fit_axis(2, pts)
        self.assertEqual(stats["dropped"], 1)
        self.assertAlmostEqual(axis.backlash_deg, 1.0, delta=0.05)
        self.assertAlmostEqual(stats["deg_per_100us"], 10, delta=0.1)
        self.assertAlmostEqual(axis.us_for(20), 1700, delta=3)

    def test_unmeasured_ends_are_extended_along_the_slope(self):
        pts = [(u, 0.1 * (u - 1500), 1) for u in range(1000, 1801, 25)]   # nothing measured above 1800
        axis, stats = fit_axis(1, pts, swept_us=(1000, 2000))
        self.assertEqual(stats["extrapolated_to_us"], [2000])
        self.assertAlmostEqual(axis.limits_deg[1], 50, delta=0.01)
        self.assertAlmostEqual(axis.us_for(45), 1950, delta=0.5)

    def test_fit_handles_a_reversed_axis(self):
        pts = [(u, -0.1 * (u - 1500), 1) for u in range(1000, 2001, 50)]
        axis, _ = fit_axis(1, pts)
        self.assertAlmostEqual(axis.us_for(20), 1300, delta=1)


class FakeMatcher:
    """Homographies for a pure-yaw camera whose 'images' just hold the yaw angle."""

    def homography(self, a, b, key_a=None, key_b=None):
        return rotation.homography(float(b[0, 0] - a[0, 0]), 0, 457.0, 640, 360)


class SingleAxisTests(unittest.TestCase):
    def test_recalibrating_yaw_keeps_pitch_and_focal(self):
        from gimbal.fit import Sample, calibrate
        previous = calibration()
        previous.notes["focal_px"] = 457.0
        samples, prev = [], None
        for us in list(range(1500, 1801, 50)) + list(range(1800, 1199, -50)) + list(range(1200, 1501, 50)):
            d = 0 if prev is None else int(np.sign(us - prev)); prev = us
            samples.append(Sample(us, np.array([[0.08 * (us - 1500)]]), d))   # 8 deg per 100 us
        cal = calibrate({"yaw": samples}, {"yaw": 2}, FakeMatcher(), 640, 360, previous=previous)
        self.assertAlmostEqual(cal.yaw.us_for(16), 1700, delta=2)
        self.assertEqual(cal.pitch, previous.pitch)
        self.assertEqual(cal.notes["focal_px"], 457.0)

    def test_one_axis_without_previous_is_refused(self):
        from gimbal.fit import calibrate
        with self.assertRaises(ValueError):
            calibrate({"yaw": []}, {"yaw": 2}, FakeMatcher(), 640, 360)


class EaseTests(unittest.TestCase):
    def test_sweep_steps_are_eased(self):
        from unittest import mock
        from gimbal import sweep
        bus = FakeBus()
        with mock.patch("time.sleep"):
            sweep.ease(bus, 1, 1500, 1525, seconds=0.3)
        steps = bus.history(1)
        self.assertEqual(steps[-1], 1525)
        self.assertGreater(len(steps), 10)
        self.assertLessEqual(max(np.diff([1500] + steps)), 5)


class KinematicsTests(unittest.TestCase):
    # pan axis leaning 14 deg back and 2.6 deg sideways from the camera's "up", as measured
    LEAN = dict(pan_axis=(-0.044, -0.971, -0.236), tilt_axis=(0.999, -0.001, -0.033))

    def test_square_axes_are_plain_yaw_and_pitch(self):
        from gimbal.kinematics import Kinematics
        k = Kinematics()
        np.testing.assert_allclose(k.pointing(20, 10), (20, 10), atol=1e-9)
        np.testing.assert_allclose(k.servo_angles(-30, 25), (-30, 25), atol=1e-6)

    def test_round_trip_with_leaning_axes(self):
        from gimbal.kinematics import Kinematics
        k = Kinematics(**self.LEAN)
        for yaw, pitch in ((0, 0), (30, 10), (-40, -25), (15, 30)):
            psi, theta = k.servo_angles(yaw, pitch)
            np.testing.assert_allclose(k.pointing(psi, theta), (yaw, pitch), atol=1e-6)

    def test_pitch_does_not_change_while_panning(self):
        from gimbal.kinematics import Kinematics
        k = Kinematics(**self.LEAN)
        pitches = [k.pointing(psi, 5)[1] for psi in range(-45, 46, 15)]
        self.assertLess(np.ptp(pitches), 1e-9)

    def test_leaning_pan_axis_needs_tilt_to_level(self):
        from gimbal.kinematics import Kinematics
        psi, theta = Kinematics(**self.LEAN).servo_angles(0, 0)
        self.assertAlmostEqual(theta, 13.7, delta=0.3)   # the camera starts looking 13.7 deg down

    def test_rotation_axis_recovered(self):
        from gimbal.fit import rotation_axis, turn_about
        from gimbal.kinematics import axis_rotation
        axis = np.array(self.LEAN["pan_axis"]); axis /= np.linalg.norm(axis)
        Os = [axis_rotation(axis, a) for a in (-40, -20, -5, 10, 30)]
        bad = axis_rotation((1, 0, 0), -150)                  # a wild mismatch
        found = rotation_axis(Os + [bad], (0, -1, 0))
        np.testing.assert_allclose(found, axis, atol=1e-6)
        self.assertAlmostEqual(turn_about(Os[0], found), -40, places=6)

    def test_gimbal_uses_the_geometry(self):
        bus = FakeBus()
        cal = GimbalCalibration(AxisCalibration.linear(2, 10), AxisCalibration.linear(1, 10),
                                geometry={"pan_axis": list(self.LEAN["pan_axis"]),
                                          "tilt_axis": list(self.LEAN["tilt_axis"])})
        g = Gimbal(bus, cal, anti_backlash=False, sleep=lambda s: None)
        g.point(0, 0)
        self.assertAlmostEqual(bus.last(1), 1637, delta=4)  # tilt up ~13.7 deg to level


class ScanAndMapTests(unittest.TestCase):
    def test_plan_covers_the_range_in_serpentine_order(self):
        from gimbal import scan
        poses = scan.plan(calibration(), pan_step=20, tilt_step=25)
        pans = sorted({p for p, _ in poses}); tilts = sorted({t for _, t in poses})
        self.assertEqual((pans[0], pans[-1]), (-49, 49))
        self.assertTrue(all(b - a <= 20 + 1e-9 for a, b in zip(pans, pans[1:])))
        self.assertEqual(len(poses), len(pans) * len(tilts))
        self.assertEqual(poses[len(pans) - 1][0], poses[len(pans)][0])   # row ends where the next starts

    def test_voxelize_averages_and_drops_lone_hits(self):
        from gimbal.mapping import voxelize
        P = np.array([[0.001, 0, 0], [0.003, 0, 0], [0.5, 0.5, 0.5]])
        C = np.array([[0, 0, 0], [200, 100, 50], [9, 9, 9]], np.uint8)
        Pv, Cv = voxelize(P, C, 0.01, min_hits=2)
        self.assertEqual(len(Pv), 1)
        np.testing.assert_allclose(Pv[0], [0.002, 0, 0])
        np.testing.assert_array_equal(Cv[0], [100, 50, 25])

    def test_ply_round_trip(self):
        from gimbal.mapping import read_ply, write_ply
        P = np.random.default_rng(0).normal(size=(50, 3)).astype(np.float32)
        C = np.random.default_rng(1).integers(0, 255, (50, 3)).astype(np.uint8)
        with tempfile.TemporaryDirectory() as d:
            write_ply(f"{d}/m.ply", P, C)
            P2, C2 = read_ply(f"{d}/m.ply")
        np.testing.assert_allclose(P2, P); np.testing.assert_array_equal(C2, C)

    def test_level_frame_puts_the_pan_axis_up(self):
        from gimbal.kinematics import Kinematics
        from gimbal.mapping import level
        kin = Kinematics(pan_axis=(0, -0.9659, -0.2588))     # leaning 15 deg
        np.testing.assert_allclose(level(np.array([kin.pan]), kin)[0], [0, 0, 1], atol=1e-9)
        np.testing.assert_allclose(level(np.array([kin.f0]), kin)[0], [1, 0, 0], atol=1e-9)


class TrackingTests(unittest.TestCase):
    def setUp(self):
        from gimbal.kinematics import Kinematics
        self.kin = Kinematics()

    def test_pose_history_returns_the_pose_at_a_past_time(self):
        from gimbal.tracking import PoseHistory
        h = PoseHistory()
        for t in range(10):
            h.add(t * 0.1, (t, -t))
        self.assertEqual(h.at(0.55), (5, -5))
        self.assertEqual(h.at(-1), (0, 0))

    def test_face_at_the_image_centre_is_where_the_camera_points(self):
        from gimbal.tracking import face_direction
        np.testing.assert_allclose(face_direction(self.kin, (-60, 60), (20, 10), 320, 180, 455, (640, 360)),
                                   (20, 10), atol=1e-6)

    def test_face_right_and_above_centre(self):
        from gimbal.tracking import face_direction
        yaw, pitch = face_direction(self.kin, (-60, 60), (0, 0), 320 + 455, 180, 455, (640, 360))
        self.assertAlmostEqual(yaw, -45, places=5)             # right is negative yaw
        yaw, pitch = face_direction(self.kin, (-60, 60), (0, 0), 320, 180 - 455 * math.tan(math.radians(20)), 455, (640, 360))
        self.assertAlmostEqual(pitch, 20, places=5)            # above centre is up

    def test_choose_face_keeps_following_the_same_one(self):
        from gimbal.tracking import choose_face
        faces = [((10, 0), 900), ((-30, 5), 4000)]
        self.assertEqual(choose_face(faces), 1)                # largest when starting
        self.assertEqual(choose_face(faces, previous=(12, 1)), 0)
        self.assertIsNone(choose_face([]))

    def test_follower_is_speed_limited_and_ignores_jitter(self):
        from gimbal.tracking import Follower
        f = Follower(gain=4, max_speed_dps=90, deadband_deg=1.0, smoothing_s=0)
        f.set_target((50, 0), 0.02)
        c = f.step((0, 0), 0.02)
        self.assertAlmostEqual(c[0], 90 * 0.02)                # capped at max speed
        g = Follower(gain=4, max_speed_dps=90, deadband_deg=1.0, smoothing_s=0)
        g.set_target((0.5, 0), 0.02)
        self.assertEqual(g.step((0, 0), 0.02), (0, 0))         # inside the deadband

    def test_tracker_follows_a_face_then_returns_to_neutral(self):
        from gimbal.faces import Detection
        from gimbal.tracking import FaceTracker

        class Faces:
            latest = None
        cal = GimbalCalibration(AxisCalibration.linear(2, 10), AxisCalibration.linear(1, 10),
                                notes={"focal_px": 455, "image_width": 640})
        faces = Faces()
        tr = FaceTracker(FakeBus(), cal, faces, latency_s=0.0, lost_after_s=1.0, log=lambda *a: None)
        tr.history.add(0.0, (0, 0)); tr.follower.target = tr.neutral
        t = 0.0

        def tick(face_yaw):
            nonlocal t
            t += 0.02
            if face_yaw is None:
                found = []
            else:   # a face fixed in the room at face_yaw, seen from the current pose
                found = [(320 - 455 * math.tan(math.radians(face_yaw - tr.command[0])), 180, 60, 60, 0.9)]
            faces.latest = Detection(t, (640, 360), found)
            speed = tr._update_target(t, 0.02)
            tr.command = tr.follower.step(tr.command, 0.02, speed); tr.history.add(t, tr.command)

        for _ in range(100):                                    # 2 s with a face 20 deg left
            tick(20)
        self.assertAlmostEqual(tr.command[0], 20, delta=1.0)
        for _ in range(50):                                     # briefly lost: hold
            tick(None)
        self.assertAlmostEqual(tr.command[0], 20, delta=1.0)
        for _ in range(250):                                    # gone: back to neutral
            tick(None)
        self.assertAlmostEqual(tr.command[0], 0, delta=1.0)


if __name__ == "__main__":
    unittest.main()
