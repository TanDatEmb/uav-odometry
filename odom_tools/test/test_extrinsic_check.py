"""Golden and must-fail tests for odom_tools.extrinsic_check (N7)."""
import pathlib, tempfile, unittest
import numpy as np
from scipy.spatial.transform import Rotation
from odom_tools.extrinsic_check import check_lever_arm, check_rotation_extrinsic, main


class ExtrinsicCheckTest(unittest.TestCase):
    def test_golden_and_must_fail_rotation_extrinsic(self):
        rng = np.random.default_rng(11)
        n = 150
        t = np.linspace(0.0, 15.0, n)
        omega_lidar = np.column_stack([
            0.8 * np.sin(1.1 * t),
            0.6 * np.cos(1.7 * t),
            0.9 * np.sin(2.3 * t + 0.5),
        ])
        r_true = Rotation.from_euler('xyz', [5.0, -3.0, 90.0], degrees=True).as_matrix()
        omega_imu = omega_lidar @ r_true.T + rng.normal(0.0, 1.0e-5, size=omega_lidar.shape)

        res_ok = check_rotation_extrinsic(omega_lidar, omega_imu, r_true, max_err_deg=0.5)
        self.assertTrue(res_ok['passed'], res_ok)
        self.assertLess(res_ok['rot_err_deg'], 0.01)
        self.assertEqual(res_ok['obs_maturity'], 'TREO')
        self.assertTrue(res_ok['obs_diagnostic_only'])

        # Must-fail 1: injected 3.0 deg nominal extrinsic misalignment (> 0.5 deg threshold).
        r_fault = (Rotation.from_euler('z', 3.0, degrees=True) * Rotation.from_matrix(r_true)).as_matrix()
        res_fail = check_rotation_extrinsic(omega_lidar, omega_imu, r_fault, max_err_deg=0.5)
        self.assertFalse(res_fail['passed'])
        self.assertAlmostEqual(res_fail['rot_err_deg'], 3.0, delta=0.03)
        self.assertEqual(res_fail['reason'], 'ROT_ERR_EXCEEDED')

        # Must-fail 2: single-axis excitation is unobservable -> fail closed.
        omega_1axis = np.column_stack([np.sin(t), np.zeros(n), np.zeros(n)])
        res_unobs = check_rotation_extrinsic(omega_1axis, omega_1axis @ r_true.T, r_true, max_err_deg=0.5)
        self.assertFalse(res_unobs['passed'])
        self.assertEqual(res_unobs['reason'], 'UNOBSERVABLE_ROTATION')

        # Must-fail 3 (Codex P2): excited LiDAR + frozen zero IMU + identity nominal must fail closed.
        res_frozen_imu = check_rotation_extrinsic(omega_lidar, np.zeros_like(omega_imu), np.eye(3), max_err_deg=0.5)
        self.assertFalse(res_frozen_imu['passed'])
        self.assertEqual(res_frozen_imu['reason'], 'UNOBSERVABLE_ROTATION')

    def test_golden_and_must_fail_lever_arm(self):
        n = 24
        rots = Rotation.random(n, random_state=19).as_matrix()
        p_body = np.linspace([0.0, 0.0, 0.0], [10.0, 4.0, 2.0], n)
        l_true = np.array([0.08, -0.05, -0.12])
        p_sensor = p_body + np.einsum('nij,j->ni', rots, l_true)

        res_ok = check_lever_arm(rots, p_body, p_sensor, l_true, max_err_m=0.01)
        self.assertTrue(res_ok['passed'], res_ok)
        self.assertLess(res_ok['trans_err_m'], 1.0e-6)

        # Must-fail 1: injected 0.10 m lever-arm error (> 0.01 m threshold).
        l_bad = l_true + np.array([0.10, 0.0, 0.0])
        res_fail = check_lever_arm(rots, p_body, p_sensor, l_bad, max_err_m=0.01)
        self.assertFalse(res_fail['passed'])
        self.assertAlmostEqual(res_fail['trans_err_m'], 0.10, delta=1.0e-3)
        self.assertEqual(res_fail['reason'], 'LEVER_ARM_ERR_EXCEEDED')

        # Must-fail 2: fixed attitude (no rotation) makes lever arm unobservable -> fail closed.
        rots_const = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
        p_sensor_const = p_body + l_true
        res_unobs = check_lever_arm(rots_const, p_body, p_sensor_const, l_true, max_err_m=0.01)
        self.assertFalse(res_unobs['passed'])
        self.assertEqual(res_unobs['reason'], 'UNOBSERVABLE_LEVER_ARM')

    def test_cli_rejects_empty_or_unknown_keys(self):
        with tempfile.TemporaryDirectory() as tmp:
            for payload in ('{}', '{"rotations": {}}'):
                p = pathlib.Path(tmp) / 'bad.json'
                p.write_text(payload)
                self.assertEqual(main(['--input', str(p)]), 1)


if __name__ == '__main__':
    unittest.main()
