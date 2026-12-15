"""Golden and must-fail tests for the ground-truth recorder checks (N7)."""
import math
import unittest

from odom_sim.sensors.ground_truth import (
    GroundTruthRecorder, angle_diff_rad, check_known_motion, check_time_alignment, estimate_lag_ms,
    step_convention_errors)

NORTH_10M_RIGHT_90 = ((0.0, 10.0, 0.0), -math.pi / 2)  # ENU: north is +y, a right turn is negative


def fly(d_p, d_yaw, steps=11):
    rec = GroundTruthRecorder()
    for i in range(steps):
        f = i / (steps - 1)
        rec.record(i * 100_000_000, (d_p[0] * f, d_p[1] * f, d_p[2] * f), d_yaw * f)
    return rec.samples


class GroundTruthTest(unittest.TestCase):
    def test_golden_north_10_m_and_right_90_deg(self):
        samples = fly(*NORTH_10M_RIGHT_90)
        self.assertEqual(check_known_motion(samples, *NORTH_10M_RIGHT_90, 1e-6, 1e-6), [])

    def test_must_fail_wrong_sign_swapped_axis_and_left_turn(self):
        want = NORTH_10M_RIGHT_90
        for name, bad in (
            ('south', fly((0.0, -10.0, 0.0), want[1])),
            ('east instead of north', fly((10.0, 0.0, 0.0), want[1])),
            ('left turn', fly(want[0], math.pi / 2)),
        ):
            with self.subTest(case=name):
                self.assertTrue(check_known_motion(bad, *want, 1e-6, 1e-6))

    def test_yaw_wraps_through_pi(self):
        self.assertAlmostEqual(angle_diff_rad(math.pi - 0.1, -math.pi + 0.1), -0.2)
        samples = fly((0.0, 0.0, 0.0), 0.0)
        self.assertEqual(check_known_motion(samples, (0.0, 0.0, 0.0), 2.0 * math.pi, 1e-6, 1e-6), [])

    def test_nan_motion_fails_and_nan_sample_is_rejected(self):
        bad = fly(*NORTH_10M_RIGHT_90)
        bad[-1] = type(bad[-1])(bad[-1].t_ns, (0.0, math.nan, 0.0), bad[-1].yaw_rad)
        self.assertTrue(check_known_motion(bad, *NORTH_10M_RIGHT_90, 1e-6, 1e-6))
        with self.assertRaises(ValueError):
            GroundTruthRecorder().record(1, (0.0, math.nan, 0.0), 0.0)

    def test_recorder_rejects_time_going_back(self):
        rec = GroundTruthRecorder()
        rec.record(10, (0.0, 0.0, 0.0), 0.0)
        with self.assertRaises(ValueError):
            rec.record(10, (0.0, 0.0, 0.0), 0.0)

    def test_time_alignment_golden_and_must_fail(self):
        gt = [i * 10_000_000 for i in range(50)]
        self.assertEqual(check_time_alignment(gt, [t + 500_000 for t in gt]), [])  # 0.5 ms
        self.assertEqual(check_time_alignment(gt, [t + 1_000_000 for t in gt]), [])  # exactly 1 ms
        self.assertTrue(check_time_alignment(gt, [t + 2_000_000 for t in gt]))  # 2 ms
        self.assertTrue(check_time_alignment(gt, gt[:-1]))
        self.assertTrue(check_time_alignment([], []))


    def test_lag_is_read_from_content_golden_and_must_fail(self):
        t, yaw, rate = turning()
        gt_t, gt_yaw = t[20:-20:5], yaw[20:-20:5]  # pose at 50 Hz, gyro at 250 Hz
        self.assertAlmostEqual(estimate_lag_ms(gt_t, gt_yaw, t, rate), 0.0, delta=0.2)
        late = estimate_lag_ms(gt_t, gt_yaw, [v + 20_000_000 for v in t], rate)
        self.assertAlmostEqual(late, 20.0, delta=0.2)
        half_step = estimate_lag_ms(gt_t, gt_yaw, t, rate, rule='trapezoid')
        self.assertAlmostEqual(half_step, 2.0, delta=0.2)
        with self.assertRaises(ValueError):
            estimate_lag_ms(t, yaw, t[:5], rate[:5])

    def test_step_convention_golden_and_must_fail(self):
        worst = step_convention_errors(*turning())
        self.assertLess(worst['end_of_step'], 1e-12)
        self.assertGreater(worst['start_of_step'], 1e-6)
        self.assertGreater(worst['trapezoid'], 1e-6)

    def test_must_fail_stale_pose_is_reported(self):
        t, yaw, rate = turning()
        yaw[250] = yaw[249]  # the pose publisher repeats one step in the middle of a run
        self.assertGreater(step_convention_errors(t, yaw, rate)['end_of_step'], 1e-6)


def turning(steps=1000, dt_ns=4_000_000):
    """A yaw rate that rises and falls, stepped the way Gazebo steps it (rate first, then angle)."""
    t = [k * dt_ns for k in range(steps)]
    rate = [0.8 * math.sin(2.0 * math.pi * k / steps) ** 2 for k in range(steps)]
    yaw = [0.0]
    for k in range(1, steps):
        yaw.append(yaw[-1] + rate[k] * dt_ns * 1e-9)
    return t, yaw, rate


if __name__ == '__main__':
    unittest.main()
