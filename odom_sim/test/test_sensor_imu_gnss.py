"""WP-M0-12 child A: truth trajectory, IMU and GNSS models (spec row "Mô phỏng cảm biến", N7).

Noise sigmas and time constants are the PX4 gz values ported by the models, or illustrative
motion and mounting values; the 10 % limit is that spec row's criterion.
"""
import math
import pathlib
import tempfile
import unittest

import numpy as np

from odom_sim.sensors import imu_gnss, stats_check
from odom_sim.sensors.trajectory import Channel, Trajectory

GAMMA = 9.787  # m/s^2, the Ha Noi example of M2
ARM = np.array([0.30, -0.20, 0.10])  # m, illustrative mounting
H = 1e-4  # finite-difference step, s

MOVING = Trajectory(
    x=Channel(rate=2.0, amp=3.0, freq_hz=0.3), y=Channel(amp=2.0, freq_hz=0.4, phase=1.0),
    z=Channel(offset=10.0, amp=1.0, freq_hz=0.5),
    roll=Channel(amp=0.4, freq_hz=0.7), pitch=Channel(amp=0.3, freq_hz=0.6, phase=0.5),
    yaw=Channel(rate=0.8, amp=0.5, freq_hz=0.2))
STILL = Trajectory(z=Channel(offset=10.0))


def times(rate_hz, duration_s):
    return np.arange(int(rate_hz * duration_s)) * int(round(1e9 / rate_hz))


def rotation_to(sensor_to_body_rpy):
    return Trajectory(roll=Channel(offset=sensor_to_body_rpy[0]), pitch=Channel(offset=sensor_to_body_rpy[1]),
                      yaw=Channel(offset=sensor_to_body_rpy[2])).state(np.zeros(1)).r_in_e[0]


def vee(m):
    return np.stack([m[:, 2, 1], m[:, 0, 2], m[:, 1, 0]], axis=1)


class TrajectoryTest(unittest.TestCase):
    t = np.linspace(0.3, 7.7, 40)

    def test_derivatives_match_finite_differences(self):
        mid, lo, hi = (MOVING.state(self.t + d) for d in (0.0, -H, H))
        np.testing.assert_allclose((hi.p_in_e - lo.p_in_e) / (2 * H), mid.v_in_e, atol=1e-6)
        np.testing.assert_allclose((hi.v_in_e - lo.v_in_e) / (2 * H), mid.a_in_e, atol=1e-6)
        r_dot = (hi.r_in_e - lo.r_in_e) / (2 * H)
        np.testing.assert_allclose(vee(np.swapaxes(mid.r_in_e, 1, 2) @ r_dot), mid.w_in_b, atol=1e-6)
        np.testing.assert_allclose((hi.w_in_b - lo.w_in_b) / (2 * H), mid.dw_in_b, atol=1e-6)

    def test_must_fail_flipped_angular_rate(self):
        mid, lo, hi = (MOVING.state(self.t + d) for d in (0.0, -H, H))
        r_dot = (hi.r_in_e - lo.r_in_e) / (2 * H)
        self.assertGreater(np.abs(vee(np.swapaxes(mid.r_in_e, 1, 2) @ r_dot) + mid.w_in_b).max(), 0.1)


class ImuTest(unittest.TestCase):
    t = np.linspace(0.3, 7.7, 40)
    r_bi = rotation_to((0.1, -0.2, 0.3))

    def reference(self, arm):
        """Specific force from the second difference of the sensor position itself."""
        def pos(t):
            s = MOVING.state(t)
            return s.p_in_e + s.r_in_e @ arm
        step = 1e-3
        acc = (pos(self.t + step) - 2 * pos(self.t) + pos(self.t - step)) / step**2
        r = MOVING.state(self.t).r_in_e
        return np.einsum('nij,ni->nj', r, acc + [0.0, 0.0, GAMMA]) @ self.r_bi

    def test_specific_force_includes_both_lever_arm_terms(self):
        _, accel = imu_gnss.imu_truth(MOVING, self.t, ARM, self.r_bi, GAMMA)
        np.testing.assert_allclose(accel, self.reference(ARM), atol=1e-4)

    def test_must_fail_missing_lever_arm_term(self):
        s = MOVING.state(self.t)
        _, full = imu_gnss.imu_truth(MOVING, self.t, ARM, self.r_bi, GAMMA)
        for wrong in (np.cross(s.dw_in_b, ARM), np.cross(s.w_in_b, np.cross(s.w_in_b, ARM))):
            self.assertGreater(np.abs(full - wrong @ self.r_bi - self.reference(ARM)).max(), 0.1)

    def test_still_level_sensor_reads_plus_gamma_up(self):
        gyro, accel = imu_gnss.imu_truth(STILL, self.t, np.zeros(3), np.eye(3), GAMMA)
        np.testing.assert_allclose(gyro, 0.0)
        np.testing.assert_allclose(accel, np.tile([0.0, 0.0, GAMMA], (len(self.t), 1)))

    def test_sample_sigma_conversion_is_exact(self):
        self.assertAlmostEqual(imu_gnss.sample_sigma(1.0, 250.0, 200.0), math.sqrt(0.8), places=12)

    def measured(self, gyro_sigma, accel_sigma, seed=1):
        t_ns = times(200, 1000)
        log = imu_gnss.simulate_imu(STILL, t_ns, np.zeros(3), np.eye(3), GAMMA,
                                    imu_gnss.stream_rng(seed, 'imu'), gyro_sigma, accel_sigma)
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / 'imu.npz'
            np.savez(path, t_ns=t_ns, gyro=log[0], accel=log[1])
            with np.load(path) as data:
                return data['gyro'], data['accel'] - [0.0, 0.0, GAMMA]

    def test_allan_deviation_of_the_log_matches_the_configuration(self):
        gyro, accel = self.measured(None, None)  # the ported PX4 values
        want_g = imu_gnss.sample_sigma(imu_gnss.PX4_GYRO_SIGMA, imu_gnss.PX4_IMU_HZ, 200.0)
        want_a = imu_gnss.sample_sigma(imu_gnss.PX4_ACCEL_SIGMA, imu_gnss.PX4_IMU_HZ, 200.0)
        self.assertEqual(stats_check.check_white_noise(gyro, want_g, 200.0, 1.0), [])
        self.assertEqual(stats_check.check_white_noise(accel, want_a, 200.0, 1.0), [])

    def test_must_fail_density_used_as_sample_sigma(self):
        want = imu_gnss.sample_sigma(imu_gnss.PX4_GYRO_SIGMA, imu_gnss.PX4_IMU_HZ, 200.0)
        gyro, _ = self.measured(want / math.sqrt(200.0), None)
        self.assertEqual(len(stats_check.check_white_noise(gyro, want, 200.0, 1.0)), 3)


class GnssTest(unittest.TestCase):
    ORIGIN = (21.0, 105.8, 12.0)  # deg, deg, m: illustrative

    def errors(self, model, seed=2):
        """ENU position error and NED velocity error of the logged fixes of a still antenna."""
        log = imu_gnss.simulate_gnss(STILL, times(10, 600), np.zeros(3), self.ORIGIN,
                                     imu_gnss.stream_rng(seed, 'gnss'), model)
        lat0, lon0, alt0 = self.ORIGIN
        sin2 = math.sin(math.radians(lat0))**2  # WGS84 radii, written here independently
        meridian = 6378137.0 * (1 - 6.69437999e-3) / (1 - 6.69437999e-3 * sin2)**1.5
        normal = 6378137.0 / math.sqrt(1 - 6.69437999e-3 * sin2)
        east = np.radians(log['longitude_deg'] - lon0) * (normal + alt0) * math.cos(math.radians(lat0))
        north = np.radians(log['latitude_deg'] - lat0) * (meridian + alt0)
        up = log['altitude_msl_m'] - alt0 - 10.0
        return np.stack([east, north, up], axis=1), log

    def check(self, pos, vel, model):
        h, v = model.pos, model.vel
        return (stats_check.check_gauss_markov(pos, (h.sigma_h, h.sigma_h, h.sigma_v), h.tau_s, 10.0)
                + stats_check.check_gauss_markov(vel, (v.sigma_h, v.sigma_h, v.sigma_v), v.tau_s, 10.0))

    def test_ported_model_has_the_px4_time_constants(self):
        model = imu_gnss.PX4_GNSS
        self.assertAlmostEqual(model.pos.tau_s, -1 / 30 / math.log(0.93), places=9)
        self.assertAlmostEqual(model.pos.sigma_h, 0.008 / math.sqrt(1 - 0.93**2), places=9)
        self.assertAlmostEqual(model.pos.sigma_v, 0.012 / math.sqrt(1 - 0.93**2), places=9)
        self.assertAlmostEqual(model.vel.tau_s, -1 / 30 / math.log(0.85), places=9)
        self.assertAlmostEqual(model.vel.sigma_v, 0.012 / math.sqrt(1 - 0.85**2), places=9)

    def test_error_statistics_of_the_log_match_the_configuration(self):
        pos, log = self.errors(imu_gnss.PX4_GNSS)
        vel = np.stack([log['vel_n_m_s'], log['vel_e_m_s'], log['vel_d_m_s']], axis=1)
        self.assertEqual(self.check(pos, vel, imu_gnss.PX4_GNSS), [])
        self.assertEqual({float(log['eph'][0]), float(log['epv'][0])}, {np.float32(0.9), np.float32(1.78)})
        self.assertEqual((log['fix_type'][0], log['s_variance_m_s'][0]), (3, np.float32(0.4)))

    def test_must_fail_white_noise_and_30_hz_coefficients_at_10_hz(self):
        model = imu_gnss.PX4_GNSS
        rng = np.random.default_rng(3)
        white = rng.standard_normal((6000, 3)) * [model.pos.sigma_h, model.pos.sigma_h, model.pos.sigma_v]
        self.assertTrue(stats_check.check_gauss_markov(white, (model.pos.sigma_h,) * 2 + (model.pos.sigma_v,),
                                                       model.pos.tau_s, 10.0))
        copied = imu_gnss.GnssModel(imu_gnss.gm_from_step(0.93, 0.008, 0.012, 10.0),
                                    imu_gnss.gm_from_step(0.85, 0.010, 0.012, 10.0))
        pos, log = self.errors(copied)
        vel = np.stack([log['vel_n_m_s'], log['vel_e_m_s'], log['vel_d_m_s']], axis=1)
        self.assertTrue(self.check(pos, vel, model))

    def test_antenna_arm_moves_position_and_velocity(self):
        model = imu_gnss.GnssModel(imu_gnss.GmAxis(1.0, 0.0, 0.0), imu_gnss.GmAxis(1.0, 0.0, 0.0))
        t_ns = times(10, 3)
        log = imu_gnss.simulate_gnss(MOVING, t_ns, ARM, self.ORIGIN, imu_gnss.stream_rng(1, 'gnss'), model)

        def pos(t):
            s = MOVING.state(t)
            return s.p_in_e + s.r_in_e @ ARM
        t = t_ns * 1e-9
        vel = (pos(t + H) - pos(t - H)) / (2 * H)
        np.testing.assert_allclose(log['vel_n_m_s'], vel[:, 1], atol=1e-5)
        np.testing.assert_allclose(log['vel_d_m_s'], -vel[:, 2], atol=1e-5)
        np.testing.assert_allclose(log['altitude_msl_m'] - self.ORIGIN[2], pos(t)[:, 2], atol=1e-3)


class DeterminismAndInputTest(unittest.TestCase):
    def test_each_stream_has_its_own_repeatable_generator(self):
        first = imu_gnss.stream_rng(5, 'imu').standard_normal(4)
        np.testing.assert_array_equal(first, imu_gnss.stream_rng(5, 'imu').standard_normal(4))
        self.assertFalse(np.allclose(first, imu_gnss.stream_rng(5, 'gnss').standard_normal(4)))

    def test_must_fail_bad_input(self):
        rng = np.random.default_rng(0)
        for bad in (lambda: imu_gnss.sample_sigma(-1.0, 250.0, 200.0),
                    lambda: imu_gnss.sample_sigma(1.0, 0.0, 200.0),
                    lambda: imu_gnss.simulate_imu(STILL, times(200, 1), np.zeros(3), np.eye(3), math.nan, rng),
                    lambda: imu_gnss.gm_from_step(1.0, 0.1, 0.1, 30.0),
                    lambda: stats_check.check_white_noise(np.zeros((100, 3)), 1.0, 200.0, 1.0),
                    lambda: imu_gnss.stream_rng(1, 'unknown')):
            with self.assertRaises(ValueError):
                bad()


if __name__ == '__main__':
    unittest.main()
