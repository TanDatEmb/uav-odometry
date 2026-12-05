"""Logic check for M14 (F_PX4 tracking) of docs/spec/architecture_rev126.md: PX4 resets to the EV
sample it consumes ~150 ms after sending; counter-bearing frame events are queued so each PX4
counter increment maps to exactly one candidate. Run: python3 -m unittest discover -s ci/scripts/tests
"""
import unittest

DT = 10          # ms per step
DELAY = 150      # EKF2 consumes the EV sample sent DELAY ms earlier


def simulate(requests, px4_own_resets, queued=True, steps=60):
    """requests: times (ms) at which odom wants a counter-bearing frame change.
    px4_own_resets: times at which PX4 resets on its own (EV return after a gap).
    Returns list of (t, F_PX4 tracked by odom, frame PX4 really uses)."""
    version, counter = 0, 0
    sent = []                 # (t, version, counter) of every EV sample
    px4_frame, px4_count, last_ev_counter = 0, 0, 0
    tracked, pending, pending_t, seen_count = 0, None, None, 0
    wanted = sorted(requests)
    out = []
    for step in range(steps):
        t = step * DT
        # odom: apply a requested counter event when allowed
        if wanted and wanted[0] <= t and (not queued or pending is None):
            wanted.pop(0)
            version, counter = version + 1, counter + 1
            pending, pending_t = version, t
        sent.append((t, version, counter))
        # PX4 consumes the sample sent DELAY ago
        consumed = [s for s in sent if s[0] == t - DELAY]
        if consumed:
            _, v, c = consumed[0]
            if c != last_ev_counter or (t in px4_own_resets):
                px4_frame, px4_count, last_ev_counter = v, px4_count + 1, c
        # odom: track by increments
        if px4_count != seen_count:
            seen_count = px4_count
            if queued:
                if pending is not None:
                    tracked, pending = pending, None
            else:  # previous rule: newest EV sample sent before the reset time
                tracked = max(s for s in sent if s[0] <= t)[1]
        out.append((t, tracked, px4_frame))
    return out


class M14Tracking(unittest.TestCase):
    def test_two_events_within_delay_are_queued_and_tracked(self):
        out = simulate([0, 50], [])
        self.assertTrue(all(tr == px for _, tr, px in out))
        self.assertEqual(out[-1][2], 2)

    def test_px4_own_reset_keeps_frame(self):
        out = simulate([], [300])
        self.assertTrue(all(tr == px == 0 for _, tr, px in out))

    def test_must_fail_timestamp_rule_selects_unconsumed_frame(self):
        out = simulate([0, 50], [], queued=False)
        self.assertTrue(any(tr != px for _, tr, px in out))


if __name__ == '__main__':
    unittest.main()
