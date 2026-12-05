"""Logic check for M14 (F_PX4 tracking) of docs/spec/architecture_rev126.md. PX4 resets to the EV
sample it consumes ~150 ms after sending. Counter-bearing frame events are queued; F_PX4 is the
newest F version carrying the counter PX4 has acknowledged (c_ack), so non-counter changes
(re-entry, (c, q+1)) apply at once, also while a counter event is pending.
Run: python3 -m unittest discover -s ci/scripts/tests"""
import unittest

DT = 10          # ms per step
DELAY = 150      # EKF2 consumes the EV sample sent DELAY ms earlier


def simulate(counter_events, plain_events, px4_own_resets, rule='c_ack', steps=60):
    """Returns per step: (tracked (c, q), counter PX4 really uses, newest q for that counter)."""
    c, q = 0, 0
    newest_q = {0: 0}
    sent = []
    px4_c, px4_count, last_ev_c = 0, 0, 0
    c_ack, pending, seen, snapshot = 0, None, 0, (0, 0)
    wanted, plain = sorted(counter_events), sorted(plain_events)
    out = []
    for step in range(steps):
        t = step * DT
        if wanted and wanted[0] <= t and pending is None:
            wanted.pop(0)
            c, q = c + 1, q + 1
            pending, snapshot = c, (c, q)
        elif plain and plain[0] <= t:
            plain.pop(0)
            q += 1  # non-counter change (c, q+1)
        newest_q[c] = q
        sent.append((t, c))
        consumed = [s for s in sent if s[0] == t - DELAY]
        if consumed and (consumed[0][1] != last_ev_c or t in px4_own_resets):
            px4_c, px4_count, last_ev_c = consumed[0][1], px4_count + 1, consumed[0][1]
        if px4_count != seen:
            seen = px4_count
            if pending is not None:
                c_ack, pending = pending, None
        tracked = (c_ack, newest_q[c_ack]) if rule == 'c_ack' else (
            snapshot if snapshot[0] == c_ack else (c_ack, newest_q[c_ack]))
        out.append((tracked, px4_c, newest_q[px4_c]))
    return out


def consistent(out):
    return all(tr == (pc, nq) for tr, pc, nq in out)


class M14Tracking(unittest.TestCase):
    def test_two_counter_events_within_delay(self):
        out = simulate([0, 50], [], [])
        self.assertTrue(consistent(out))
        self.assertEqual(out[-1][1], 2)

    def test_reentry_while_counter_event_pending(self):
        out = simulate([0], [60], [])
        self.assertTrue(consistent(out))
        self.assertEqual(out[-1][0], (1, 2))

    def test_px4_own_reset_keeps_frame(self):
        self.assertTrue(consistent(simulate([], [100], [300])))

    def test_must_fail_pending_snapshot_overwrites_reentry(self):
        self.assertFalse(consistent(simulate([0], [60], [], rule='snapshot')))


if __name__ == '__main__':
    unittest.main()
