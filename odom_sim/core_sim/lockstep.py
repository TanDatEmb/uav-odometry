"""Single-thread lockstep driver on sim time with a fixed T2 delay (spec CI row L1).

Stamps are int64 ns of sim time; wall time is never read. Events are delivered in stamp order; at
equal stamps a due T2 packet comes first, then streams in name order. A scan stamped at its end
time is processed by T2 at once and its packet reaches T1 exactly `t2_delay_ns` later.
A sample whose value is None was lost on the way (injected): the source still counts as alive, the
estimator does not see it.
"""
import heapq

SCAN_STREAM = 'lidar'
_PACKET, _SAMPLE = 0, 1  # order of delivery at equal stamps


class LockstepDriver:
    def __init__(self, estimator, t2_delay_ns: int) -> None:
        self.estimator = estimator
        self.t2_delay_ns = t2_delay_ns

    def _due_ns(self, t_end_ns: int) -> int:
        return t_end_ns + self.t2_delay_ns

    def run(self, streams: dict, on_event=lambda t_ns, name: True) -> None:
        """Deliver `{name: [(t_ns, value), ...]}`; stop when `on_event` returns False."""
        queue = []
        for name, samples in streams.items():
            stamps = [t for t, _ in samples]
            if any(not isinstance(t, int) for t in stamps) or stamps != sorted(stamps):
                raise ValueError(f'stream {name}: stamps must be ascending integers (ns)')
            queue += [(t, _SAMPLE, name, i, value) for i, (t, value) in enumerate(samples)]
        heapq.heapify(queue)
        scan_id = 0
        while queue:
            t_ns, kind, name, _, value = heapq.heappop(queue)
            if kind == _PACKET:
                self.estimator.on_packet(t_ns, value)
                continue
            if value is None:
                pass
            elif name == SCAN_STREAM:
                packet = self.estimator.on_scan(t_ns, scan_id, value)
                heapq.heappush(queue, (self._due_ns(t_ns), _PACKET, name, scan_id, packet))
                scan_id += 1
            else:
                self.estimator.on_sample(t_ns, name, value)
            if not on_event(t_ns, name):
                return


def check_lockstep(trace: list, t2_delay_ns: int, n_scans: int) -> list[str]:
    """Problems in a trace of `(t_ns, kind, data)`: order, one packet per scan, fixed delay."""
    problems = []
    if any(b[0] < a[0] for a, b in zip(trace, trace[1:])):
        problems.append('time went backwards')
    scan_events = [(data[0], t) for t, kind, data in trace if kind == SCAN_STREAM]
    scans = dict(scan_events)
    if len(scan_events) != n_scans or len(scans) != len(scan_events):
        problems.append(f'{n_scans} scans sent, {len(scan_events)} recorded, {len(scans)} distinct ids')
    packets = [(data[0], t) for t, kind, data in trace if kind == 'packet']
    if sorted(i for i, _ in packets) != sorted(i for i, _ in scan_events):
        problems.append(f'{len(scan_events)} scans but {len(packets)} packets')
    late = [i for i, t in packets if i in scans and t - scans[i] != t2_delay_ns]
    if late:
        problems.append(f'packet delay differs from {t2_delay_ns} ns for scans {late[:5]}')
    return problems
