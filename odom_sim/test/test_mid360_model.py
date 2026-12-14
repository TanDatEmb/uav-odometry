"""Golden and must-fail tests for the simulated Mid-360S scan and its per-point time (N7)."""
import math
import unittest

import numpy as np

from odom_sim.sensors.mid360_model import (
    ELEVATION_MAX_RAD, ELEVATION_MIN_RAD, SCAN_PERIOD_S, Plane, Scan, make_pattern,
    plane_residual_rms_m, reference_deskew, simulate_scan)

SPEED_MPS = 10.0
WALL = Plane(np.array([1.0, 0.0, 0.0]), 30.0)  # wall ahead of a sensor flying along +x
N_POINTS = 3000


def straight_pose(t_s):
    return np.eye(3), np.array([SPEED_MPS * t_s, 0.0, 0.0])


def turning_pose(t_s, rate=1.0):
    c, s = math.cos(rate * t_s), math.sin(rate * t_s)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), np.zeros(3)


def scan_with(pose, wall=WALL, seed=1, zero_time=False):
    offsets, dirs = make_pattern(seed, N_POINTS)
    scan = simulate_scan([wall], pose, 0.0, np.zeros_like(offsets) if zero_time else offsets, dirs)
    if zero_time:  # broken model: the stamps say the points span the scan, the geometry ignores it
        kept = len(scan.offset_time_ns)
        scan = Scan(offsets[:kept], scan.points_in_l_m, 0.0)
    return scan


def wall_distortion_problems(scan, speed_mps, tol_m=1e-9):
    """The wall must look thicker by v * dt along the flight axis when time per point is ignored."""
    dt_s = float(scan.offset_time_ns[-1] - scan.offset_time_ns[0]) * 1e-9
    thickness = float(scan.points_in_l_m[:, 0].max() - scan.points_in_l_m[:, 0].min())
    if abs(thickness - speed_mps * dt_s) > tol_m:
        return [f'wall thickness {thickness:.6f} m, expected v*dt = {speed_mps * dt_s:.6f} m']
    return []


class PatternTest(unittest.TestCase):
    def test_offsets_directions_and_determinism(self):
        offsets, dirs = make_pattern(7, 5000)
        self.assertEqual(offsets.dtype, np.int64)
        self.assertTrue(np.all(np.diff(offsets) >= 0))
        self.assertTrue(0 <= offsets[0] and offsets[-1] < SCAN_PERIOD_S * 1e9)
        self.assertTrue(np.allclose(np.linalg.norm(dirs, axis=1), 1.0))
        el = np.arcsin(dirs[:, 2])
        self.assertTrue(el.min() >= ELEVATION_MIN_RAD - 1e-12 and el.max() <= ELEVATION_MAX_RAD + 1e-12)
        again = make_pattern(7, 5000)
        self.assertTrue(np.array_equal(offsets, again[0]) and np.array_equal(dirs, again[1]))
        self.assertFalse(np.array_equal(dirs, make_pattern(8, 5000)[1]))

    def test_ranges_stay_inside_m15_limits_and_far_wall_gives_no_points(self):
        scan = scan_with(straight_pose)
        ranges = np.linalg.norm(scan.points_in_l_m, axis=1)
        self.assertGreater(len(ranges), 100)
        self.assertTrue(ranges.min() >= 0.1 and ranges.max() <= 100.0)
        beyond = scan_with(straight_pose, Plane(np.array([1.0, 0.0, 0.0]), 150.0))
        self.assertEqual(len(beyond.offset_time_ns), 0)  # farther than r_max for every ray

    def test_surface_closer_than_r_min_hides_the_wall_behind_it(self):
        near, far = Plane(np.array([1.0, 0.0, 0.0]), 0.05), Plane(np.array([1.0, 0.0, 0.0]), 10.0)
        rays = np.array([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]])
        scan = simulate_scan([far, near, Plane(np.array([1.0, 0.0, 0.0]), -10.0)],
                             lambda _: (np.eye(3), np.zeros(3)), 0.0, np.zeros(2, np.int64), rays)
        # +x is blocked by the near surface; -x still sees its wall
        self.assertTrue(np.allclose(scan.points_in_l_m, [[-10.0, 0.0, 0.0]]))


class PerPointTimeTest(unittest.TestCase):
    def test_golden_wall_is_distorted_by_v_dt_and_deskew_removes_it(self):
        scan = scan_with(straight_pose)
        self.assertEqual(wall_distortion_problems(scan, SPEED_MPS), [])
        end_s = SCAN_PERIOD_S
        raw = plane_residual_rms_m(scan.points_in_l_m, WALL, straight_pose, end_s)
        fixed = plane_residual_rms_m(reference_deskew(scan, straight_pose, end_s), WALL, straight_pose, end_s)
        self.assertGreater(raw, 0.1)  # about v*dt/sqrt(12) = 0.29 m for a uniform spread
        self.assertLess(fixed, 1e-9)

    def test_golden_rotation_is_removed_by_deskew(self):
        wall = Plane(np.array([1.0, 0.0, 0.0]), 20.0)
        scan = scan_with(turning_pose, wall)
        end_s = SCAN_PERIOD_S
        self.assertGreater(plane_residual_rms_m(scan.points_in_l_m, wall, turning_pose, end_s), 0.01)
        fixed = reference_deskew(scan, turning_pose, end_s)
        self.assertLess(plane_residual_rms_m(fixed, wall, turning_pose, end_s), 1e-9)

    def test_must_fail_model_that_ignores_per_point_time(self):
        scan = scan_with(straight_pose, zero_time=True)
        self.assertTrue(wall_distortion_problems(scan, SPEED_MPS))

    def test_must_fail_deskew_with_wrong_speed(self):
        scan = scan_with(straight_pose)

        def slow_pose(t_s):
            return np.eye(3), np.array([0.5 * SPEED_MPS * t_s, 0.0, 0.0])

        fixed = reference_deskew(scan, slow_pose, SCAN_PERIOD_S)
        self.assertGreater(plane_residual_rms_m(fixed, WALL, straight_pose, SCAN_PERIOD_S), 0.05)


if __name__ == '__main__':
    unittest.main()
