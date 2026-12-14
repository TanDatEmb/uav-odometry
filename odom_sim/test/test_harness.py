"""Golden and must-fail tests for the odom_sim harness (F15, N7, WP-M0-09 cases M1-M3, M5)."""
import json
import pathlib
import tempfile
import unittest
from unittest import mock

import yaml

from odom_sim.harness import self_check
from odom_sim.harness.harness import Harness, HarnessRefused, batch_verdict, write_json
from odom_sim.harness.prechecks import param_readback_check, stale_process_check
from odom_sim.harness.run_lock import RunLock, RunLockBusy


class NoLock:
    """Broken variant: never refuses."""

    def __init__(self, path) -> None:
        pass

    def acquire(self, run_id):
        return None

    def release(self) -> None:
        pass


class ReuseDirHarness(Harness):
    """Broken variant: writes the new run into the previous run directory."""
    _prev = None

    def _recover_unfinished(self):
        runs = sorted((self.root / 'runs').glob('*'))
        self._prev = runs[-1] if runs else None

    def _new_run_dir(self, run_id):
        return self._prev if self._prev else super()._new_run_dir(run_id)


class DeafHarness(Harness):
    """Broken variant: never notices a silent stream."""

    def check(self, sim_s, wall_s):
        return True


class SwallowHarness(Harness):
    """Broken variant: hides write errors."""

    def _save(self):
        try:
            super()._save()
        except OSError:
            pass


def make(cls=Harness, **fixed):
    return lambda root, **kw: cls(root, **{**fixed, **kw})


class SelfCheckTest(unittest.TestCase):
    def test_real_harness_passes_every_check(self):
        for check in (self_check.check_overlap, self_check.check_crash_restart,
                      self_check.check_dead_stream, self_check.check_batch_write_error):
            with self.subTest(check=check.__name__):
                self.assertEqual(check(make()), [])

    def test_overlap_check_fails_without_lock(self):
        self.assertTrue(self_check.check_overlap(make(lock_factory=NoLock)))

    def test_crash_check_fails_when_directory_reused(self):
        self.assertTrue(self_check.check_crash_restart(make(ReuseDirHarness)))

    def test_dead_stream_check_fails_without_heartbeat_check(self):
        self.assertTrue(self_check.check_dead_stream(make(DeafHarness)))

    def test_batch_check_fails_when_write_error_swallowed(self):
        self.assertTrue(self_check.check_batch_write_error(make(SwallowHarness)))


class HarnessTest(unittest.TestCase):
    def setUp(self):
        self.root = pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_test_'))

    def test_run_records_seed_commit_versions_and_walks_states(self):
        harness = Harness(self.root)
        run_dir = harness.start('abc', 7, 0.0, versions={'px4': 'deadbeef'})
        meta = json.loads((run_dir / 'run.json').read_text())
        self.assertEqual((meta['state'], meta['seed'], meta['commit']), ('RUNNING', 7, 'abc'))
        self.assertEqual(meta['versions']['px4'], 'deadbeef')  # added to the tool versions
        self.assertEqual(harness.finish(True), 'PASS_DIAGNOSTIC')  # both timeouts are TREO
        saved = json.loads((run_dir / 'run.json').read_text())
        self.assertEqual((saved['state'], saved['diagnostic']), ('UNLOCKED', True))

    def test_failed_criterion_gives_fail_not_invalid(self):
        harness = Harness(self.root)
        harness.start('abc', 1, 0.0)
        self.assertEqual(harness.finish(False), 'FAIL_DIAGNOSTIC')

    def test_heartbeat_timeout_boundary_in_sim_time(self):
        harness = Harness(self.root)
        harness.start('abc', 1, 0.0)
        harness.add_stream('ev', 0.0)
        self.assertTrue(harness.check(1.0, 0.0))  # exactly harness_heartbeat_timeout: still valid
        self.assertFalse(harness.check(1.01, 0.0))
        self.assertEqual(harness.state, 'INVALID')
        self.assertEqual(harness.finish(True), 'INVALID')

    def test_px4_hang_timeout_counts_from_process_start(self):
        harness = Harness(self.root)
        harness.start('abc', 1, 100.0)
        self.assertTrue(harness.check(0.0, 160.0))
        self.assertFalse(harness.check(0.0, 160.5))
        harness = Harness(self.root)
        harness.start('abc', 2, 100.0)
        harness.px4_response(150.0)
        self.assertTrue(harness.check(0.0, 209.0))

    def test_invalid_run_releases_lock_for_next_run(self):
        harness = Harness(self.root)
        harness.start('abc', 1, 0.0)
        harness.invalidate('test')
        nxt = Harness(self.root)
        nxt.start('abc', 2, 0.0)
        self.assertEqual(nxt.finish(True), 'PASS_DIAGNOSTIC')

    def test_precheck_failure_refuses_and_marks_invalid(self):
        harness = Harness(self.root, prechecks=[lambda: 'px4 running'])
        with self.assertRaises(HarnessRefused):
            harness.start('abc', 1, 0.0)
        self.assertEqual(harness.state, 'INVALID')
        Harness(self.root).start('abc', 2, 0.0)  # lock was released

    def test_failed_recovery_is_retried_by_the_next_start(self):
        old = self.root / 'runs' / 'old'
        old.mkdir(parents=True)
        (old / 'run.json').write_text(json.dumps({'state': 'RUNNING'}))

        def full_disk(path, obj):
            raise OSError(28, 'ENOSPC')

        with self.assertRaises(HarnessRefused):
            Harness(self.root, writer=full_disk).start('abc', 1, 0.0)
        self.assertEqual(json.loads((old / 'run.json').read_text())['state'], 'RUNNING')
        Harness(self.root).start('abc', 2, 0.0)
        self.assertEqual(json.loads((old / 'run.json').read_text())['state'], 'INVALID')

    def test_run_left_in_verdict_state_is_recovered_as_invalid(self):
        old = self.root / 'runs' / 'old'
        old.mkdir(parents=True)
        (old / 'run.json').write_text(json.dumps({'state': 'VERDICT', 'verdict': 'PASS'}))
        Harness(self.root).start('abc', 1, 0.0)
        saved = json.loads((old / 'run.json').read_text())
        self.assertEqual((saved['state'], saved['verdict']), ('INVALID', 'INVALID'))

    def test_failed_unlock_write_leaves_invalid_verdict_in_record(self):
        def no_unlock(path, obj):
            if obj['state'] == 'UNLOCKED':
                raise OSError(5, 'EIO')
            write_json(path, obj)

        harness = Harness(self.root, writer=no_unlock)
        run_dir = harness.start('abc', 1, 0.0)
        self.assertEqual(harness.finish(True), 'INVALID')
        saved = json.loads((run_dir / 'run.json').read_text())
        self.assertEqual((saved['state'], saved['verdict']), ('INVALID', 'INVALID'))

    def test_malformed_record_refuses_start_and_releases_lock(self):
        bad = self.root / 'runs' / 'old'
        bad.mkdir(parents=True)
        (bad / 'run.json').write_text('{')
        with self.assertRaises(HarnessRefused):
            Harness(self.root).start('abc', 1, 0.0)
        (bad / 'run.json').write_text(json.dumps({'state': 'UNLOCKED'}))
        Harness(self.root).start('abc', 2, 0.0)  # repaired record, lock was released

    def test_raising_precheck_refuses_and_releases_lock(self):
        def broken():
            raise RuntimeError('probe crashed')

        with self.assertRaises(HarnessRefused):
            Harness(self.root, prechecks=[broken]).start('abc', 1, 0.0)
        Harness(self.root).start('abc', 2, 0.0)

    def test_finish_without_a_running_run_is_invalid(self):
        self.assertEqual(Harness(self.root).finish(True), 'INVALID')

    def test_writer_failing_at_every_step_never_leaves_a_contradiction(self):
        """Sweep the failure point: each nth write fails; invariants must hold for every n."""
        for nth in range(10):
            with self.subTest(failing_write=nth):
                root = pathlib.Path(tempfile.mkdtemp(prefix='odom_sim_sweep_'))
                calls = []

                def flaky(path, obj, nth=nth, calls=calls):
                    calls.append(1)
                    if len(calls) - 1 == nth:
                        raise OSError(5, 'EIO')
                    write_json(path, obj)

                harness = Harness(root, writer=flaky)
                try:
                    harness.start('abc', 1, 0.0)
                    outcome = harness.finish(True)
                except HarnessRefused:
                    outcome = 'REFUSED'
                if nth >= len(calls):
                    self.assertEqual(outcome, 'PASS_DIAGNOSTIC')  # the fault never fired
                else:
                    self.assertIn(outcome, ('INVALID', 'REFUSED'))
                Harness(root).start('abc', 2, 0.0)  # lock free and recovery succeeds
                for run_file in (root / 'runs').glob('*/run.json'):
                    rec = json.loads(run_file.read_text())
                    if run_file.parent != max((root / 'runs').iterdir(), key=lambda d: d.name):
                        self.assertIn(rec['state'], ('UNLOCKED', 'INVALID'))
                        if rec['state'] == 'INVALID':
                            self.assertNotIn(rec.get('verdict', 'INVALID'), ('PASS', 'PASS_DIAGNOSTIC'))

    def test_reused_instance_does_not_carry_stream_times(self):
        harness = Harness(self.root)
        harness.start('abc', 1, 0.0, streams=['ev'])
        harness.heartbeat('ev', 100.0)
        harness.finish(True)
        harness.start('abc', 2, 0.0, streams=['ev'], sim_s=0.0)
        self.assertFalse(harness.check(2.0, 0.0))  # ev never beat in this run
        self.assertEqual(harness.finish(True), 'INVALID')

    def test_verdict_is_plain_only_when_both_timeouts_are_approved(self):
        path = self.root / 'params.yaml'
        path.write_text(yaml.safe_dump({'params': [
            {'name': n, 'value': 1.0, 'status': 'DUYET'}
            for n in ('harness_heartbeat_timeout', 'px4_hang_timeout')]}))
        harness = Harness(self.root, params_path=path)
        harness.start('abc', 1, 0.0)
        self.assertEqual(harness.finish(True), 'PASS')

    def test_failed_start_of_second_run_leaves_first_run_record(self):
        harness = Harness(self.root)
        first_dir = harness.start('abc', 1, 0.0)
        self.assertEqual(harness.finish(True), 'PASS_DIAGNOSTIC')
        with mock.patch.object(Harness, '_new_run_dir', side_effect=OSError(5, 'EIO')):
            with self.assertRaises(HarnessRefused):
                harness.start('abc', 2, 0.0)
        saved = json.loads((first_dir / 'run.json').read_text())
        self.assertEqual((saved['state'], saved['verdict']), ('UNLOCKED', 'PASS_DIAGNOSTIC'))

    def test_lock_released_and_verdict_returned_when_release_fails(self):
        harness = Harness(self.root)
        harness.start('abc', 1, 0.0)
        with mock.patch('odom_sim.harness.run_lock.os.ftruncate', side_effect=OSError(5, 'EIO')):
            self.assertEqual(harness.finish(True), 'PASS_DIAGNOSTIC')
        Harness(self.root).start('abc', 2, 0.0)  # the lock was not retained

    def test_stale_process_probe(self):
        proc = self.root / 'proc'
        (proc / '123').mkdir(parents=True)
        (proc / '123' / 'comm').write_text('px4\n')
        (proc / '124').mkdir()
        (proc / '124' / 'comm').write_text('bash\n')
        self.assertIn('px4(123)', stale_process_check(proc_root=proc)())
        (proc / '123' / 'comm').write_text('bash\n')
        self.assertIsNone(stale_process_check(proc_root=proc)())

    def test_param_readback_mismatch_and_unreadable(self):
        self.assertIsNone(param_readback_check({'A': 1.0}, lambda k: 1.0)())
        self.assertIn('A', param_readback_check({'A': 1.0}, lambda k: 2.0)())
        self.assertIn('A', param_readback_check({'A': 1.0}, lambda k: None)())

    def test_timeout_params_fail_closed_when_unset(self):
        path = self.root / 'params.yaml'
        path.write_text(yaml.safe_dump({'params': [
            {'name': 'harness_heartbeat_timeout', 'value': None, 'status': 'TREO'}]}))
        with self.assertRaises(ValueError):
            Harness(self.root, params_path=path)


class BatchAndLockTest(unittest.TestCase):
    def test_batch_verdicts(self):
        self.assertEqual(batch_verdict(['PASS'] * 22, 22), 'PASS')
        self.assertEqual(batch_verdict(['PASS'] * 21 + ['FAIL'], 22), 'FAIL')
        self.assertEqual(batch_verdict(['PASS'] * 21 + ['INVALID'], 22), 'INVALID')
        self.assertEqual(batch_verdict(['PASS'] * 21, 22), 'INVALID')  # a missing run
        self.assertEqual(batch_verdict(['PASS_DIAGNOSTIC'] * 22, 22), 'PASS_DIAGNOSTIC')
        self.assertEqual(batch_verdict(['PASS'] * 21 + ['FAIL_DIAGNOSTIC'], 22), 'FAIL_DIAGNOSTIC')

    def test_lock_closed_when_record_write_fails(self):
        path = pathlib.Path(tempfile.mkdtemp()) / 'x.lock'
        first = RunLock(path)
        with mock.patch('odom_sim.harness.run_lock.os.pwrite', side_effect=OSError(28, 'ENOSPC')):
            with self.assertRaises(OSError):
                first.acquire('r1')
        RunLock(path).acquire('r2')  # not wedged by the failed attempt

    def test_lock_busy_then_free(self):
        path = pathlib.Path(tempfile.mkdtemp()) / 'x.lock'
        first, second = RunLock(path), RunLock(path)
        first.acquire('r1')
        with self.assertRaises(RunLockBusy):
            second.acquire('r2')
        first.release()
        second.acquire('r2')


if __name__ == '__main__':
    unittest.main()
