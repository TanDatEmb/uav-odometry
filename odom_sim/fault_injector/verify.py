"""Independent check of an injector log against its schedule (spec row "Bộ tiêm lỗi", N7).

Uses only the log rows and the schedule, never the injector code. The tolerances are the criteria
of that spec row (not M15 parameters): magnitude within 1 %, timing within 1 cycle.
"""
from collections.abc import Sequence

from odom_sim.fault_injector.injector import Fault, LogRow

MAGNITUDE_REL_TOL = 0.01
EPS_S = 1.0e-9


def _changed(row: LogRow) -> bool:
    return row.value_out is None or row.value_out != row.value_in


def verify_injection(log: Sequence[LogRow], schedule: Sequence[Fault], cycle_s: float) -> list[str]:
    problems = []
    for fault in schedule:
        rows = sorted((r for r in log if r.stream == fault.stream), key=lambda r: r.sim_s)
        active = [r for r in rows if fault.active_at(r.sim_s)]
        if not active or not any(r.sim_s < fault.start_s for r in rows):
            problems.append(f'{fault.stream}: log does not cover the fault window and the time before it')
            continue
        for row in active:
            if fault.kind == 'dropout' and row.value_out is not None:
                problems.append(f'{fault.stream}@{row.sim_s}: sample not removed')
            elif fault.kind == 'offset':
                got = None if row.value_out is None else row.value_out - row.value_in
                if got is None or not abs(got - fault.magnitude) <= MAGNITUDE_REL_TOL * abs(fault.magnitude):
                    problems.append(f'{fault.stream}@{row.sim_s}: offset {got} want {fault.magnitude}')
        changed = [r for r in rows if _changed(r)]
        if not changed:
            problems.append(f'{fault.stream}: no sample was changed')
            continue
        onset, last = changed[0].sim_s, changed[-1].sim_s
        if abs(onset - fault.start_s) > cycle_s + EPS_S:
            problems.append(f'{fault.stream}: onset {onset} s, scheduled {fault.start_s} s')
        if abs(last + cycle_s - fault.end_s) > cycle_s + EPS_S:
            problems.append(f'{fault.stream}: last changed sample {last} s, scheduled end {fault.end_s} s')
    scheduled = {r.stream for r in log if any(r.stream == f.stream for f in schedule)}
    for row in log:
        if row.stream in scheduled and not any(
                f.stream == row.stream and f.active_at(row.sim_s) for f in schedule) and _changed(row):
            problems.append(f'{row.stream}@{row.sim_s}: changed outside any fault window')
    return problems
