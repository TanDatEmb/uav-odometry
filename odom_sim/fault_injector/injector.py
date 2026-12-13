"""Fault injector. It reads sim time only, never the wall clock, so a stalled consumer cannot move
the injection (WP-M0-09 case M4). Every call logs input and output for `verify.verify_injection`.
"""
from collections.abc import Iterable
from dataclasses import dataclass

KINDS = ('offset', 'dropout')


@dataclass(frozen=True)
class Fault:
    stream: str
    kind: str  # offset: add magnitude; dropout: sample removed (output None)
    start_s: float
    duration_s: float
    magnitude: float = 0.0

    @property
    def end_s(self) -> float:
        return self.start_s + self.duration_s

    def active_at(self, sim_s: float) -> bool:
        return self.start_s <= sim_s < self.end_s


@dataclass(frozen=True)
class LogRow:
    stream: str
    sim_s: float
    value_in: float
    value_out: float | None


class FaultInjector:
    def __init__(self, schedule: Iterable[Fault]) -> None:
        self.schedule = tuple(schedule)
        for fault in self.schedule:
            if fault.kind not in KINDS or fault.duration_s <= 0.0:
                raise ValueError(f'bad fault {fault}')
        for i, one in enumerate(self.schedule):
            for two in self.schedule[i + 1:]:
                if one.stream == two.stream and one.start_s < two.end_s and two.start_s < one.end_s:
                    raise ValueError(f'overlapping faults on stream {one.stream}')
        self.log: list[LogRow] = []

    def apply(self, stream: str, sim_s: float, value: float) -> float | None:
        out: float | None = value
        for fault in self.schedule:
            if fault.stream == stream and fault.active_at(sim_s):
                out = None if fault.kind == 'dropout' else value + fault.magnitude
        self.log.append(LogRow(stream, sim_s, value, out))
        return out
