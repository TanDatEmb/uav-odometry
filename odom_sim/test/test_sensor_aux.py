"""WP-M0-12 child B: barometer, magnetometer, optical flow and range (spec row "Mô phỏng cảm
biến", N7). Geometry is checked against hand-computed values and against the flow model of PX4
EKF2 (fork 226db56), written here independently. Sigmas of flow and range are illustrative.
"""
import math
import unittest

import numpy as np

from odom_sim.sensors import aux_sensors as aux
from odom_sim.sensors import stats_check
from odom_sim.sensors.imu_gnss import stream_rng
from odom_sim.sensors.trajectory import Channel, Trajectory

NO_ARM = np.zeros(3)
ARM = np.array([0.20, -0.10, -0.08])  # m, body FLU, illustrative
FIELD_E = np.array([0.0, 0.38, -0.22])  # gauss, ENU, illustrative


def times(rate_hz, duration_s, start_s=0.02):
    return (np.arange(int(rate_hz * duration_s)) * int(round(1e9 / rate_hz))) + int(start_s * 1e9)


def pose(z=10.0, yaw=0.0, pitch=0.0, vx=0.0, vy=0.0):
    return Trajectory(x=Channel(rate=vx), y=Channel(rate=vy), z=Channel(offset=z),
                      pitch=Channel(offset=pitch), yaw=Channel(offset=yaw))


MOVING = Trajectory(
    x=Channel(rate=2.0, amp=3.0, freq_hz=0.3), y=Channel(amp=2.0, freq_hz=0.4, phase=1.0),
    z=Channel(offset=10.0, amp=1.0, freq_hz=0.5), roll=Channel(amp=0.3, freq_hz=0.7),
    pitch=Channel(amp=0.2, freq_hz=0.6), yaw=Channel(rate=0.8))


def ekf2_flow_error(log, traj, t_ns, arm):
    """Innovation PX4 EKF2 would see: its prediction minus its compensated flow (NED, FRD)."""
    dt = log['integration_timespan_us'] * 1e-6
    flow_rate = -log['pixel_flow'] / dt[:, None]
    gyro_rate = -log['delta_angle'] / dt[:, None]
    compensated = flow_rate - gyro_rate[:, :2]
    t = t_ns * 1e-9 - dt / 2

    def sensor_pos(at):
        s = traj.state(at)
        return s.p_in_e + s.r_in_e @ arm
    h = 1e-5
    vel_e = (sensor_pos(t + h) - sensor_pos(t - h)) / (2 * h)
    s = traj.state(t)
    vel_flu = np.einsum('nij,ni->nj', s.r_in_e, vel_e)
    vel_frd = vel_flu * [1.0, -1.0, -1.0]
    down = s.r_in_e @ np.array([0.0, 0.0, -1.0])
    rng_m = sensor_pos(t)[:, 2] / -down[:, 2]
    predicted = np.stack([vel_frd[:, 1] / rng_m, -vel_frd[:, 0] / rng_m], axis=1)
    return predicted - compensated


class BaroTest(unittest.TestCase):
    def test_isa_pressure_at_known_altitudes(self):
        log = aux.simulate_baro(pose(z=0.0), times(20, 1), NO_ARM, 1000.0, stream_rng(1, 'baro'), 0.0)
        np.testing.assert_allclose(log['baro_pressure_pa'], 89874.6, atol=1.0)  # ISA table
        np.testing.assert_allclose(log['baro_alt_meter'], 1000.0, atol=1e-2)

    def test_noise_of_the_log_and_lever_arm(self):
        log = aux.simulate_baro(pose(z=2.0), times(20, 100), np.array([0.0, 0.0, -0.5]), 0.0,
                                stream_rng(1, 'baro'))
        self.assertAlmostEqual(float(np.mean(log['baro_alt_meter'])), 1.5, delta=0.02)
        metres = 3.0 / (1.225 * 9.80665)  # 3 Pa at sea level
        err = (log['baro_alt_meter'] - 1.5)[:, None]
        self.assertEqual(stats_check.check_sigma(err, metres), [])
        self.assertTrue(stats_check.check_sigma(err * 1.3, metres))


class MagTest(unittest.TestCase):
    def read(self, yaw, sigma=0.0, duration=1):
        return aux.simulate_mag(pose(yaw=yaw), times(15, duration), FIELD_E, stream_rng(1, 'mag'),
                                sigma)['magnetometer_ga']

    def test_field_in_frd_for_east_and_north_headings(self):
        np.testing.assert_allclose(self.read(0.0)[0], [0.0, -0.38, 0.22], atol=1e-6)
        np.testing.assert_allclose(self.read(math.pi / 2)[0], [0.38, 0.0, 0.22], atol=1e-6)

    def test_must_fail_opposite_yaw_sign(self):
        self.assertGreater(np.abs(self.read(-math.pi / 2)[0] - [0.38, 0.0, 0.22]).max(), 0.5)

    def test_noise_of_the_log(self):
        err = self.read(0.0, None, 100) - [0.0, -0.38, 0.22]
        self.assertEqual(stats_check.check_sigma(err, 0.003), [])  # 3e-7 T
        self.assertTrue(stats_check.check_sigma(err * 1.3, 0.003))


class RangeTest(unittest.TestCase):
    def read(self, traj, arm=NO_ARM, sigma=0.0, duration=1):
        return aux.simulate_range(traj, times(50, duration), arm, 0.0, stream_rng(1, 'range'), sigma)

    def test_level_tilted_and_offset(self):
        self.assertAlmostEqual(float(self.read(pose())['current_distance'][0]), 10.0, places=5)
        tilted = float(self.read(pose(pitch=math.pi / 6))['current_distance'][0])
        self.assertAlmostEqual(tilted, 10.0 / math.cos(math.pi / 6), places=5)
        low = float(self.read(pose(), np.array([0.0, 0.0, -0.1]))['current_distance'][0])
        self.assertAlmostEqual(low, 9.9, places=5)

    def test_out_of_range_is_marked_with_zero_quality(self):
        self.assertEqual(int(self.read(pose())['signal_quality'][0]), -1)
        for traj in (pose(z=150.0), pose(z=0.05), pose(pitch=2.0)):
            self.assertEqual(int(self.read(traj)['signal_quality'][0]), 0)
        self.assertEqual(float(self.read(pose(z=150.0))['current_distance'][0]), math.inf)

    def test_noise_of_the_log(self):
        err = (self.read(pose(), sigma=0.05, duration=100)['current_distance'] - 10.0)[:, None]
        self.assertEqual(stats_check.check_sigma(err, 0.05), [])
        self.assertTrue(stats_check.check_sigma(err * 1.3, 0.05))


class FlowTest(unittest.TestCase):
    def read(self, traj, t_ns, arm=NO_ARM, sigma=0.0):
        return aux.simulate_flow(traj, t_ns, arm, 0.0, stream_rng(1, 'optical_flow'), sigma)

    def compensated(self, log):
        return (log['pixel_flow'] - log['delta_angle'][:, :2]) / (log['integration_timespan_us'][:, None] * 1e-6)

    def test_forward_and_left_motion(self):
        forward = self.compensated(self.read(pose(vx=2.0), times(50, 0.1)))
        left = self.compensated(self.read(pose(vy=2.0), times(50, 0.1)))
        np.testing.assert_allclose(forward[0], [0.0, 0.2], atol=1e-6)
        np.testing.assert_allclose(left[0], [0.2, 0.0], atol=1e-6)

    def test_delta_angle_is_the_body_rotation_in_frd(self):
        spin = Trajectory(z=Channel(offset=10.0), roll=Channel(rate=0.3), yaw=Channel(rate=0.5))
        log = self.read(spin, times(50, 0.1, 0.01))  # first window is centred on roll = 0
        np.testing.assert_allclose(log['delta_angle'][0], [0.3 * 0.02, 0.0, -0.5 * 0.02], atol=1e-12)
        nose = Trajectory(z=Channel(offset=10.0), pitch=Channel(rate=0.2))  # FLU: nose down
        log = self.read(nose, times(50, 0.1, 0.01))
        np.testing.assert_allclose(log['delta_angle'][0], [0.0, -0.2 * 0.02, 0.0], atol=1e-12)

    def test_matches_the_ekf2_model_while_rotating_with_a_lever_arm(self):
        t_ns = times(50, 8)
        log = self.read(MOVING, t_ns, ARM)
        self.assertLess(np.abs(ekf2_flow_error(log, MOVING, t_ns, ARM)).max(), 1e-4)
        self.assertTrue(np.all(log['quality'] == 255))

    def test_must_fail_wrong_sign_or_missing_lever_arm(self):
        t_ns = times(50, 8)
        log = self.read(MOVING, t_ns, ARM)
        flipped = dict(log, pixel_flow=-log['pixel_flow'])
        self.assertGreater(np.abs(ekf2_flow_error(flipped, MOVING, t_ns, ARM)).max(), 0.1)
        no_arm = self.read(MOVING, t_ns, NO_ARM)
        self.assertGreater(np.abs(ekf2_flow_error(no_arm, MOVING, t_ns, ARM)).max(), 0.01)

    def test_noise_of_the_log(self):
        t_ns = times(50, 40)
        err = self.compensated(self.read(pose(), t_ns, sigma=0.01))
        self.assertEqual(stats_check.check_sigma(err, 0.01), [])
        self.assertTrue(stats_check.check_sigma(err * 1.3, 0.01))

    def test_no_ground_in_view_gives_zero_quality(self):
        log = self.read(pose(pitch=2.0), times(50, 0.1))
        self.assertEqual(int(log['quality'][0]), 0)
        self.assertTrue(math.isnan(float(log['distance_m'][0])))


class InputTest(unittest.TestCase):
    def test_must_fail_bad_input(self):
        rng = np.random.default_rng(0)
        for bad in (lambda: aux.simulate_range(pose(), times(50, 1), NO_ARM, 0.0, rng, -1.0),
                    lambda: aux.simulate_flow(pose(), np.array([0, 0]), NO_ARM, 0.0, rng),
                    lambda: aux.simulate_mag(pose(), times(15, 1), np.array([math.nan, 0, 0]), rng),
                    lambda: aux.simulate_baro(pose(), times(20, 1), NO_ARM, math.inf, rng),
                    lambda: stats_check.check_sigma(np.zeros((100, 1)), 1.0)):
            with self.assertRaises(ValueError):
                bad()


if __name__ == '__main__':
    unittest.main()
