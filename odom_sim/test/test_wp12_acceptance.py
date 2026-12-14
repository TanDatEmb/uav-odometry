"""WP-M0-12 child C and combined-head acceptance (issue #39): LiDAR noise against range, all seven
streams in core_sim, and injected loss that must not invalidate a run (spec row "Mô phỏng cảm
biến", F15, N7). `sigma_range` here is illustrative (M15 leaves it unset).
"""
import math
import pathlib
import tempfile
import unittest

import numpy as np
import yaml

from odom_sim.core_sim.lockstep import LockstepDriver
from odom_sim.core_sim.seed_run import RATES_HZ, make_streams, run_seed, trace_digest
from odom_sim.fault_injector.injector import Fault, FaultInjector
from odom_sim.fault_injector.verify import verify_injection
from odom_sim.harness.harness import Harness
from odom_sim.sensors import stats_check
from odom_sim.sensors.mid360_model import Plane, simulate_scan
from odom_tools import require_m15_param

SIGMA_ANG = math.radians(require_m15_param('sigma_ang')[0])
SIGMA_RANGE = 0.02  # m, illustrative
DELAY_NS = int(require_m15_param('t_t2_p99')[0] * 1e6)
S = 1_000_000_000
TOPICS = {'imu': '/livox/imu', 'lidar': '/livox/points', 'gnss': '/fmu/out/vehicle_gps_position',
          'baro': '/fmu/out/vehicle_air_data', 'mag': '/fmu/out/vehicle_magnetometer',
          'optical_flow': '/fmu/out/vehicle_optical_flow', 'range': '/fmu/out/distance_sensor'}


def make_harness():
    return Harness(pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_wp12_')))


def plane_residuals(range_m, sigma_ang, n=2000):
    """Residuals on a plane tilted 45 deg to every ray, hit at `range_m`."""
    normal = np.array([1.0, 1.0, 0.0]) / math.sqrt(2.0)
    plane = Plane(normal, range_m * normal[0])
    dirs = np.tile([1.0, 0.0, 0.0], (n, 1))
    scan = simulate_scan([plane], lambda _: (np.eye(3), np.zeros(3)), 0.0, np.zeros(n, np.int64), dirs,
                         rng=np.random.default_rng(1), sigma_range_m=SIGMA_RANGE, sigma_ang_rad=sigma_ang)
    return (scan.points_in_l_m @ normal - plane.c_m)[:, None]


def m5_sigma(range_m):
    cos2 = 0.5  # M5: sigma_range^2 c^2 + r^2 sigma_ang^2 (1 - c^2)
    return math.sqrt(SIGMA_RANGE**2 * cos2 + (range_m * SIGMA_ANG)**2 * (1.0 - cos2))


class LidarNoiseTest(unittest.TestCase):
    def test_residual_grows_with_range_as_in_m5(self):
        for range_m in (5.0, 20.0, 60.0):
            self.assertEqual(stats_check.check_sigma(plane_residuals(range_m, SIGMA_ANG), m5_sigma(range_m)), [])

    def test_must_fail_model_without_the_angular_term(self):
        self.assertTrue(stats_check.check_sigma(plane_residuals(60.0, 0.0), m5_sigma(60.0)))

    def test_must_fail_noise_without_a_generator_or_negative(self):
        for bad in ({'sigma_range_m': 0.1}, {'rng': np.random.default_rng(0), 'sigma_ang_rad': -1.0}):
            with self.assertRaises(ValueError):
                simulate_scan([], lambda _: (np.eye(3), np.zeros(3)), 0.0, np.zeros(1, np.int64),
                              np.array([[1.0, 0.0, 0.0]]), **bad)


class StreamsTest(unittest.TestCase):
    def test_seven_streams_at_the_topic_rates(self):
        root = pathlib.Path(__file__).resolve().parents[2]
        topics = {t['name']: t['rate_hz'] for t in
                  yaml.safe_load((root / 'docs/icd/topics.yaml').read_text())['topics']}
        self.assertEqual(RATES_HZ, {name: topics[topic] for name, topic in TOPICS.items()})
        streams = make_streams(3)
        self.assertEqual(set(streams), set(TOPICS))
        for name, samples in streams.items():
            self.assertEqual(len(samples), 2 * RATES_HZ[name], name)

    def test_losing_one_sensor_leaves_the_others_unchanged(self):
        full, short = make_streams(3), make_streams(3, lidar_stops_ns=S // 2)
        for name in set(TOPICS) - {'lidar'}:
            np.testing.assert_array_equal(np.array([v for _, v in full[name]]),
                                          np.array([v for _, v in short[name]]))


class InjectedLossTest(unittest.TestCase):
    FAULTS = (Fault('gnss', 'dropout', 1.0, 5.0), Fault('lidar', 'dropout', 2.0, 3.0))

    def run_with_loss(self, **kw):
        return run_seed(make_harness(), 'c0', 1, DELAY_NS, run_ns=7 * S,
                        injector=FaultInjector(self.FAULTS), **kw)

    def test_dropout_longer_than_the_heartbeat_keeps_the_run_valid(self):
        injector = FaultInjector(self.FAULTS)
        run = run_seed(make_harness(), 'c0', 1, DELAY_NS, run_ns=7 * S, injector=injector)
        self.assertEqual(run.verdict, 'PASS_DIAGNOSTIC')
        gnss = [t for t, kind, _ in run.trace if kind == 'gnss']
        self.assertEqual(len(gnss), 70 - 50)
        self.assertFalse([t for t in gnss if 1 * S <= t < 6 * S])
        self.assertEqual(sum(kind == 'lidar' for _, kind, _ in run.trace), 70 - 30)
        for fault in self.FAULTS:
            rows = [r for r in injector.log if r.stream == fault.stream]
            self.assertEqual(verify_injection(rows, [fault], 1.0 / RATES_HZ[fault.stream]), [])
        self.assertEqual(trace_digest(run), trace_digest(self.run_with_loss()))

    def test_must_fail_heartbeat_taken_after_the_injector(self):
        class HeartbeatAfterInjector(LockstepDriver):
            def run(self, streams, on_event):
                super().run({n: [s for s in v if s[1] is not None] for n, v in streams.items()}, on_event)

        self.assertEqual(self.run_with_loss(driver_type=HeartbeatAfterInjector).verdict, 'INVALID')

    def test_dead_source_is_still_invalid(self):
        harness = make_harness()
        run = run_seed(harness, 'c0', 1, DELAY_NS, lidar_stops_ns=S // 2)
        self.assertEqual(run.verdict, 'INVALID')
        self.assertIn('lidar', harness.reason)

    def test_only_dropout_faults_are_accepted(self):
        with self.assertRaises(ValueError):
            run_seed(make_harness(), 'c0', 1, DELAY_NS,
                     injector=FaultInjector([Fault('gnss', 'offset', 0.5, 0.5, 1.0)]))


if __name__ == '__main__':
    unittest.main()
