"""Golden and must-fail tests for the core_sim lockstep driver (F15, N7, spec rows L1 and L3)."""
import pathlib
import tempfile
import time
import unittest

from odom_sim.core_sim.lockstep import LockstepDriver, check_lockstep
from odom_sim.core_sim.seed_run import required_seeds, run_batch, run_seed, trace_digest
from odom_sim.core_sim.stub_estimator import StubEstimator
from odom_sim.harness.harness import Harness
from odom_tools import require_m15_param

DELAY_NS = int(require_m15_param('t_t2_p99')[0] * 1e6)  # TREO stand-in for the fixed T2 delay
MS = 1_000_000


def make_harness():
    return Harness(pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_core_')))


class ZeroDelayDriver(LockstepDriver):  # broken: T1 sees the packet before T2 could have made it
    def _due_ns(self, t_end_ns):
        return t_end_ns


class WallClockEstimator(StubEstimator):  # broken: output depends on the host, not on the inputs
    def on_sample(self, t_ns, stream, value):
        super().on_sample(t_ns, stream, value + time.perf_counter_ns())


class DriverTest(unittest.TestCase):
    STREAMS = {'imu': [(0, 1.0), (60 * MS, 2.0)], 'lidar': [(0, []), (100 * MS, [])]}

    def test_events_in_time_order_and_packets_after_the_fixed_delay(self):
        stub = StubEstimator()
        LockstepDriver(stub, 50 * MS).run(self.STREAMS)
        self.assertEqual([(t // MS, kind) for t, kind, _ in stub.trace], [
            (0, 'imu'), (0, 'lidar'), (50, 'packet'), (60, 'imu'), (100, 'lidar'), (150, 'packet')])
        self.assertEqual(check_lockstep(stub.trace, 50 * MS, 2), [])

    def test_must_fail_driver_that_ignores_the_delay(self):
        stub = StubEstimator()
        ZeroDelayDriver(stub, 50 * MS).run(self.STREAMS)
        self.assertTrue(check_lockstep(stub.trace, 50 * MS, 2))

    def test_must_fail_lost_packet_and_time_going_backwards(self):
        stub = StubEstimator()
        LockstepDriver(stub, 50 * MS).run(self.STREAMS)
        self.assertTrue(check_lockstep(stub.trace[:-1], 50 * MS, 2))
        self.assertTrue(check_lockstep(stub.trace[::-1], 50 * MS, 2))

    def test_must_fail_reused_scan_id_and_vanished_scans(self):
        reused = [(0, 'lidar', (0,)), (10, 'lidar', (0,)), (60, 'packet', (0,))]
        self.assertTrue(check_lockstep(reused, 50, 2))
        self.assertTrue(check_lockstep([], 50, 2))  # a trace that recorded nothing is not a pass

    def test_unsorted_or_non_integer_stamps_are_rejected(self):
        for bad in ([(10, 0.0), (5, 0.0)], [(0.5, 0.0)]):
            with self.assertRaises(ValueError):
                LockstepDriver(StubEstimator(), 0).run({'imu': bad})


class SeedRunTest(unittest.TestCase):
    def test_same_seed_is_bit_identical_and_seeds_differ(self):
        first = trace_digest(run_seed(make_harness(), 'c0', 3, DELAY_NS))
        self.assertEqual(first, trace_digest(run_seed(make_harness(), 'c0', 3, DELAY_NS)))
        self.assertNotEqual(first, trace_digest(run_seed(make_harness(), 'c0', 4, DELAY_NS)))

    def test_must_fail_wall_clock_estimator_is_not_repeatable(self):
        runs = [run_seed(make_harness(), 'c0', 3, DELAY_NS, estimator=WallClockEstimator())
                for _ in range(2)]
        self.assertNotEqual(trace_digest(runs[0]), trace_digest(runs[1]))
        verdict = run_batch(make_harness, 'c0', [3], DELAY_NS,
                            estimator_factory=WallClockEstimator, expected=1)
        self.assertEqual(verdict, 'FAIL_DIAGNOSTIC')

    def test_golden_batch_of_22_seeds(self):
        self.assertEqual(required_seeds(), 22)
        verdict = run_batch(make_harness, 'c0', range(required_seeds()), DELAY_NS)
        self.assertEqual(verdict, 'PASS_DIAGNOSTIC')  # diagnostic while timeouts are TREO

    def test_too_few_seeds_is_not_a_pass(self):
        self.assertEqual(run_batch(make_harness, 'c0', [0], DELAY_NS, expected=22), 'INVALID')

    def test_duplicate_or_default_short_seed_lists_are_not_a_pass(self):
        self.assertEqual(run_batch(make_harness, 'c0', [0] * 22, DELAY_NS), 'INVALID')
        self.assertEqual(run_batch(make_harness, 'c0', [0], DELAY_NS), 'INVALID')

    def test_estimator_crash_makes_the_run_invalid_and_frees_the_lock(self):
        class Crashing(StubEstimator):
            def on_packet(self, t_ns, packet):
                raise RuntimeError('boom')

        harness = make_harness()
        run = run_seed(harness, 'c0', 1, DELAY_NS, estimator=Crashing())
        self.assertEqual((run.verdict, harness.state), ('INVALID', 'INVALID'))
        self.assertEqual(run_seed(harness, 'c0', 2, DELAY_NS).verdict, 'PASS_DIAGNOSTIC')

    def test_dead_lidar_stream_makes_the_run_invalid(self):
        harness = make_harness()
        run = run_seed(harness, 'c0', 1, DELAY_NS, lidar_stops_ns=500 * MS)
        self.assertEqual((run.verdict, harness.state), ('INVALID', 'INVALID'))
        self.assertIn('lidar', harness.reason)


if __name__ == '__main__':
    unittest.main()
