"""Timeline boundary checks for the FAIL entry and exit rule of M13 (ADR-0006).
Times are integer milliseconds. FRESH and DEB only shape the timelines; they are not thresholds
(the parameters are TREO with no value). Run: python3 -m unittest discover -s ci/scripts/tests"""
import unittest

FRESH, DEB, IMU = 300, 100, 5


class FailState:
    """The rule written in M13: fused measurement times only, no timers."""

    def __init__(self, fresh=FRESH, deb=DEB):
        self.fresh, self.deb = fresh, deb
        self.last = self.run_start = None
        self.failed = True  # before the first fused measurement

    def fuse(self, t_m):
        if self.last is not None and t_m <= self.last:
            return  # a late measurement changes nothing
        if self.last is None or t_m - self.last > self.fresh:
            self.run_start = t_m
        self.last = t_m

    def step(self, now):
        if self.last is None:
            return self.failed
        age = now - self.last
        if not self.failed and age > self.fresh + self.deb:
            self.failed = True
            self.run_start = self.last = None
        elif self.failed and age <= self.fresh and self.last - self.run_start >= self.deb:
            self.failed = False
        return self.failed


def healthy(state, until):
    for t in range(0, until + 1, 100):
        state.fuse(t)
        state.step(t)
    return until


def first_fail(state, start):
    return next(t for t in range(start, start + 5000, IMU) if state.step(t))


class EntryTest(unittest.TestCase):
    def test_alert_comes_fresh_plus_debounce_after_the_last_measurement(self):
        state = FailState()
        last = healthy(state, 1000)
        self.assertFalse(state.step(last + FRESH + DEB))
        self.assertTrue(state.step(last + FRESH + DEB + IMU))

    def test_must_fail_one_window_for_both_is_twice_as_slow(self):
        shared = FailState(fresh=FRESH, deb=FRESH)
        last = healthy(shared, 1000)
        self.assertGreater(first_fail(shared, last) - last, FRESH + DEB + IMU)

    def test_must_fail_evaluating_only_when_a_measurement_is_fused(self):
        state = FailState()
        healthy(state, 1000)  # step() runs only next to fuse(), then every source goes silent
        self.assertFalse(state.failed)  # still publishing, however much time passes

    def test_gap_shorter_than_the_limit_keeps_ev(self):
        state = FailState()
        last = healthy(state, 1000)
        state.step(last + FRESH + DEB)
        state.fuse(last + FRESH + DEB)
        self.assertFalse(state.step(last + FRESH + DEB))


class ExitTest(unittest.TestCase):
    def failed_state(self):
        state = FailState()
        last = healthy(state, 1000)
        first_fail(state, last)
        return state

    def test_one_measurement_never_restores_ev(self):
        state = self.failed_state()
        state.fuse(5000)
        self.assertTrue(all(state.step(t) for t in range(5000, 6000, IMU)))

    def test_measurements_spanning_the_debounce_restore_ev(self):
        state = self.failed_state()
        state.fuse(5000)
        state.fuse(5000 + DEB - 1)
        self.assertTrue(state.step(5000 + DEB - 1))
        state.fuse(5000 + DEB)
        self.assertFalse(state.step(5000 + DEB))

    def test_gap_above_fresh_restarts_the_run(self):
        state = self.failed_state()
        state.fuse(5000)
        state.fuse(5000 + FRESH + 1)
        self.assertTrue(state.step(5000 + FRESH + 1))

    def test_late_measurement_does_not_count(self):
        state = self.failed_state()
        state.fuse(5000)
        state.fuse(5000 - DEB)
        self.assertTrue(state.step(5000))

    def test_must_fail_availability_held_for_debounce_exits_on_one_sample(self):
        since = None
        for t in range(5000, 6000, IMU):  # ADR-0001 wording: any source available for DEB
            available = t - 5000 <= FRESH
            since = (t if since is None else since) if available else None
            if available and t - since >= DEB:
                break
        self.assertTrue(available and t - since >= DEB)

    def test_startup_needs_the_same_run(self):
        state = FailState()
        state.fuse(0)
        self.assertTrue(state.step(0))
        state.fuse(DEB)
        self.assertFalse(state.step(DEB))


if __name__ == '__main__':
    unittest.main()
