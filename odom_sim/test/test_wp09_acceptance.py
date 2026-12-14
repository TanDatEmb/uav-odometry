"""Combined-head acceptance of WP-M0-09 (issue #32): M1–M5 end to end on core_sim, golden seed."""
import errno
import json
import pathlib
import tempfile
import unittest

from odom_sim.core_sim.seed_run import required_seeds, run_batch, run_seed, trace_digest
from odom_sim.harness.harness import Harness, HarnessRefused, write_json

DELAY_NS = 50_000_000


def make_harness(root=None, **kw):
    return Harness(root or pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_accept_')), **kw)


def disk_full(path, obj):
    raise OSError(errno.ENOSPC, 'No space left on device')


def factory_with_fault(nth, writer):
    """Harness factory whose nth harness writes through `writer`."""
    made = [0]

    def make():
        made[0] += 1
        return make_harness(writer=writer if made[0] == nth else write_json)
    return make


def fails_at(state):
    def writer(path, obj):
        if obj.get('state') == state:
            disk_full(path, obj)
        write_json(path, obj)
    return writer


class AcceptanceTest(unittest.TestCase):
    def test_golden_seed_is_repeatable_and_the_batch_passes(self):
        first, second = (run_seed(make_harness(), 'c0', 0, DELAY_NS) for _ in range(2))
        self.assertEqual(first.verdict, 'PASS_DIAGNOSTIC')
        self.assertEqual(trace_digest(first), trace_digest(second))
        verdict = run_batch(make_harness, 'c0', range(required_seeds()), DELAY_NS)
        self.assertEqual(verdict, 'PASS_DIAGNOSTIC')

    def test_m1_overlap_refuses_the_second_run(self):
        root = pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_accept_'))
        holder = make_harness(root)
        holder.start('c0', 1, 0.0)
        with self.assertRaises(HarnessRefused):
            run_seed(make_harness(root), 'c0', 2, DELAY_NS)
        self.assertEqual(run_batch(lambda: make_harness(root), 'c0', [2], DELAY_NS, expected=1), 'INVALID')
        holder.finish(True)

    def test_m3_dead_stream_is_invalid(self):
        run = run_seed(make_harness(), 'c0', 1, DELAY_NS, lidar_stops_ns=500_000_000)
        self.assertEqual(run.verdict, 'INVALID')

    def test_m5_disk_full_anywhere_in_the_batch_is_invalid(self):
        for writer in (disk_full, fails_at('PRECHECK'), fails_at('DRAINING'), fails_at('UNLOCKED')):
            make = factory_with_fault(7, writer)
            self.assertEqual(run_batch(make, 'c0', range(22), DELAY_NS), 'INVALID')

    def test_run_record_holds_commit_seed_and_tool_versions(self):
        harness = make_harness()
        run_dir = harness.start('abc123', 7, 0.0, versions={'extra': '1'})
        harness.finish(True)
        record = json.loads((run_dir / 'run.json').read_text())
        self.assertEqual((record['commit'], record['seed']), ('abc123', 7))
        self.assertEqual(set(record['versions']), {'python', 'numpy', 'extra'})


if __name__ == '__main__':
    unittest.main()
