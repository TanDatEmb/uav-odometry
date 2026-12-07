"""Golden and must-fail tests for the fault injector and its checker (F15, N7, case M4)."""
import time
import unittest

from odom_sim.fault_injector.injector import Fault, FaultInjector
from odom_sim.fault_injector.verify import verify_injection

CYCLE_S = 0.01
JUMP = Fault('gnss_n', 'offset', start_s=0.5, duration_s=0.3, magnitude=5.0)


def run(injector, steps=100, stall_s=0.0, clock=None):
    """Drive one stream at CYCLE_S in sim time; a slow consumer stalls each step in wall time."""
    for step in range(steps):
        sim_s = round(step * CYCLE_S, 9)
        injector.apply('gnss_n', sim_s if clock is None else clock(sim_s), 100.0 + sim_s)
        time.sleep(stall_s)


class WallClockInjector(FaultInjector):
    """Broken variant: decides from wall time since construction instead of sim time."""

    def __init__(self, schedule):
        super().__init__(schedule)
        self._t0 = time.monotonic()

    def apply(self, stream, sim_s, value):
        wall_s = time.monotonic() - self._t0
        out = super().apply(stream, wall_s, value)
        row = self.log.pop()
        self.log.append(type(row)(row.stream, sim_s, row.value_in, out))
        return out


class InjectorTest(unittest.TestCase):
    def test_golden_offset_jump_passes_the_checker(self):
        injector = FaultInjector([JUMP])
        run(injector)
        self.assertEqual(verify_injection(injector.log, injector.schedule, CYCLE_S), [])

    def test_dropout_removes_samples(self):
        fault = Fault('imu', 'dropout', 0.2, 0.1)
        injector = FaultInjector([fault])
        for step in range(50):
            injector.apply('imu', round(step * CYCLE_S, 9), 1.0)
        self.assertEqual(verify_injection(injector.log, [fault], CYCLE_S), [])
        self.assertTrue(any(r.value_out is None for r in injector.log))

    def test_case_m4_stalled_consumer_does_not_move_injection(self):
        injector = FaultInjector([JUMP])
        run(injector, stall_s=0.015)  # wall time runs 1.5x ahead of sim time
        self.assertEqual(verify_injection(injector.log, injector.schedule, CYCLE_S), [])

    def test_case_m4_wall_clock_variant_is_caught(self):
        injector = WallClockInjector([JUMP])
        run(injector, stall_s=0.015)
        problems = verify_injection(injector.log, injector.schedule, CYCLE_S)
        self.assertTrue(any('no scheduled fault' in p for p in problems), problems)  # fires 17 cycles early

    def test_checker_catches_wrong_magnitude(self):
        injector = FaultInjector([Fault('gnss_n', 'offset', 0.5, 0.3, magnitude=5.06)])
        run(injector)  # injected 5.06 where 5.0 was scheduled: 1.2 % off
        self.assertTrue(verify_injection(injector.log, [JUMP], CYCLE_S))

    def test_one_cycle_timing_error_is_allowed_but_wrong_values_in_the_margin_are_not(self):
        shifted = FaultInjector([Fault('gnss_n', 'offset', 0.51, 0.3, 5.0)])
        run(shifted)  # one cycle late, the allowed limit
        self.assertEqual(verify_injection(shifted.log, [JUMP], CYCLE_S), [])
        early = FaultInjector([Fault('gnss_n', 'offset', 0.49, 0.3, 5.0)])
        run(early)  # one cycle early, also allowed
        self.assertEqual(verify_injection(early.log, [JUMP], CYCLE_S), [])
        for bad_out in (float('nan'), 999.0, None):
            with self.subTest(margin_output=bad_out):
                injector = FaultInjector([JUMP])
                run(injector)
                row = next(r for r in injector.log if r.sim_s == 0.49)
                injector.log[injector.log.index(row)] = type(row)(row.stream, 0.49, row.value_in, bad_out)
                self.assertTrue(verify_injection(injector.log, [JUMP], CYCLE_S))

    def test_unaligned_samples_one_and_a_half_cycles_before_the_end_must_be_faulted(self):
        injector = FaultInjector([JUMP])
        for step in range(100):
            sim_s = round(0.005 + step * CYCLE_S, 9)
            injector.apply('gnss_n', sim_s, 100.0 + sim_s)
        row = next(r for r in injector.log if r.sim_s == 0.785)
        self.assertEqual(verify_injection(injector.log, [JUMP], CYCLE_S), [])
        injector.log[injector.log.index(row)] = type(row)(row.stream, 0.785, row.value_in, row.value_in)
        self.assertTrue(verify_injection(injector.log, [JUMP], CYCLE_S))

    def test_sweep_grid_offsets_and_single_sample_removals(self):
        """On-time injection passes for any sample grid; removing any single core sample fails."""
        for grid_offset in (0.0, 0.25, 0.5, 0.75):
            injector = FaultInjector([JUMP])
            for step in range(100):
                sim_s = round((step + grid_offset) * CYCLE_S, 9)
                injector.apply('gnss_n', sim_s, 100.0 + sim_s)
            with self.subTest(grid_offset=grid_offset):
                self.assertEqual(verify_injection(injector.log, [JUMP], CYCLE_S), [])
            core = [i for i, r in enumerate(injector.log)
                    if JUMP.start_s + CYCLE_S <= r.sim_s < JUMP.end_s - CYCLE_S - 1e-9]
            self.assertGreater(len(core), 20)
            for index in core:
                row = injector.log[index]
                broken = list(injector.log)
                broken[index] = type(row)(row.stream, row.sim_s, row.value_in, row.value_in)
                with self.subTest(grid_offset=grid_offset, removed=row.sim_s):
                    self.assertTrue(verify_injection(broken, [JUMP], CYCLE_S))

    def test_faults_exactly_two_cycles_apart_are_reported(self):
        faults = [Fault('gnss_n', 'offset', 0.2, 0.1, 5.0), Fault('gnss_n', 'offset', 0.32, 0.1, 5.0)]
        injector = FaultInjector(faults)
        run(injector)
        self.assertTrue(any('apart' in p for p in verify_injection(injector.log, faults, CYCLE_S)))

    def test_faults_too_close_together_are_reported(self):
        faults = [Fault('gnss_n', 'offset', 0.2, 0.1, 5.0), Fault('gnss_n', 'offset', 0.31, 0.1, 5.0)]
        injector = FaultInjector(faults)
        run(injector)
        self.assertTrue(any('apart' in p for p in verify_injection(injector.log, faults, CYCLE_S)))

    def test_checker_catches_late_onset_and_early_end(self):
        late = FaultInjector([Fault('gnss_n', 'offset', 0.52, 0.3, 5.0)])
        run(late)
        self.assertTrue(any('onset' in p for p in verify_injection(late.log, [JUMP], CYCLE_S)))
        short = FaultInjector([Fault('gnss_n', 'offset', 0.5, 0.2, 5.0)])
        run(short)
        self.assertTrue(any('end' in p for p in verify_injection(short.log, [JUMP], CYCLE_S)))

    def test_checker_catches_change_outside_window_and_missing_coverage(self):
        injector = FaultInjector([JUMP, Fault('gnss_n', 'offset', 0.9, 0.05, 1.0)])
        run(injector)
        self.assertTrue(any('no scheduled fault' in p for p in verify_injection(injector.log, [JUMP], CYCLE_S)))
        self.assertTrue(verify_injection([], [JUMP], CYCLE_S))

    def test_two_faults_on_one_stream_are_checked_separately(self):
        faults = [Fault('gnss_n', 'offset', 0.2, 0.1, 5.0), Fault('gnss_n', 'offset', 0.6, 0.1, 5.0)]
        injector = FaultInjector(faults)
        run(injector)
        self.assertEqual(verify_injection(injector.log, faults, CYCLE_S), [])
        late = FaultInjector([faults[0], Fault('gnss_n', 'offset', 0.62, 0.1, 5.0)])
        run(late)  # the second fault starts 2 cycles late: still reported per fault
        self.assertTrue(any('onset' in p for p in verify_injection(late.log, faults, CYCLE_S)))

    def test_change_on_an_unscheduled_stream_is_caught(self):
        injector = FaultInjector([JUMP])
        run(injector)
        injector.apply('imu', 0.1, 1.0)
        injector.log.append(type(injector.log[0])('imu', 0.2, 1.0, 999.0))
        problems = verify_injection(injector.log, injector.schedule, CYCLE_S)
        self.assertTrue(any('imu@0.2' in p for p in problems))

    def test_truncated_log_cannot_certify_an_injection(self):
        injector = FaultInjector([Fault('gnss_n', 'offset', 0.2, 0.1, 5.0)])
        run(injector)
        fault = injector.schedule[0]
        kept = [r for r in injector.log if r.sim_s in (0.0, 0.2, 0.29)]  # no recovery observed
        self.assertTrue(verify_injection(kept, [fault], CYCLE_S))
        gappy = [r for r in injector.log if not 0.22 < r.sim_s < 0.28]  # samples missing inside
        self.assertTrue(any('gap' in p for p in verify_injection(gappy, [fault], CYCLE_S)))

    def test_checker_fails_on_nan_output(self):
        injector = FaultInjector([JUMP])
        run(injector)
        row = next(r for r in injector.log if r.sim_s == 0.6)
        injector.log[injector.log.index(row)] = type(row)(row.stream, row.sim_s, row.value_in, float('nan'))
        self.assertTrue(verify_injection(injector.log, injector.schedule, CYCLE_S))

    def test_bad_schedules_are_rejected(self):
        with self.assertRaises(ValueError):
            FaultInjector([Fault('a', 'scramble', 0.0, 1.0)])
        with self.assertRaises(ValueError):
            FaultInjector([Fault('a', 'offset', 0.0, 0.0)])
        with self.assertRaises(ValueError):
            FaultInjector([Fault('a', 'offset', 0.0, 1.0), Fault('a', 'dropout', 0.5, 1.0)])


if __name__ == '__main__':
    unittest.main()
