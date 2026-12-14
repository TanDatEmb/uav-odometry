"""Stand-in for the estimator until M1: it records what it was given, in order (M0 scope)."""
import numpy as np

from odom_sim.core_sim.lockstep import SCAN_STREAM


class StubEstimator:
    def __init__(self) -> None:
        self.trace: list = []  # (t_ns, kind, data)

    def on_sample(self, t_ns: int, stream: str, value) -> None:
        self.trace.append((t_ns, stream, [float(v) for v in np.ravel(value)]))

    def on_scan(self, t_ns: int, scan_id: int, points) -> tuple:
        packet = (scan_id, len(points), float(sum(float(v) for p in points for v in p)))
        self.trace.append((t_ns, SCAN_STREAM, packet))
        return packet

    def on_packet(self, t_ns: int, packet: tuple) -> None:
        self.trace.append((t_ns, 'packet', packet))
