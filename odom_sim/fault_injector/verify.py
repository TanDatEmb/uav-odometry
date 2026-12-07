"""Independent check of an injector log against its schedule (spec row "Bộ tiêm lỗi", N7).

Uses only the log rows and the schedule, never the injector code. The tolerances are the criteria
of that spec row (not M15 parameters): magnitude within 1 %, timing within 1 cycle, judged on
the logged samples (an injection that is exactly on time passes for any sample grid). A log must
cover each fault completely: samples every cycle from one cycle before the fault until one sample
after it, otherwise the run cannot certify the injection.
"""
from collections.abc import Sequence

from odom_sim.fault_injector.injector import Fault, LogRow

MAGNITUDE_REL_TOL = 0.01
EPS_S = 1.0e-9


def _changed(row: LogRow) -> bool:
    return row.value_out is None or row.value_out != row.value_in


def _valid(fault: Fault, row: LogRow) -> bool:
    if fault.kind == 'dropout':
        return row.value_out is None
    if row.value_out is None:
        return False
    return abs(row.value_out - row.value_in - fault.magnitude) <= MAGNITUDE_REL_TOL * abs(fault.magnitude)


def _in_band(fault: Fault, sim_s: float, cycle_s: float) -> bool:
    return fault.start_s - cycle_s - EPS_S <= sim_s <= fault.end_s + cycle_s + EPS_S


def _check_values(fault: Fault, rows: Sequence[LogRow], cycle_s: float) -> list[str]:
    """Core samples must be faulted; samples in the one-cycle bands at either edge may be clean or
    faulted (timing tolerance), but if changed they must carry the scheduled kind and magnitude."""
    problems = []
    for row in rows:
        if not _in_band(fault, row.sim_s, cycle_s):
            continue
        core = fault.start_s + cycle_s - EPS_S <= row.sim_s < fault.end_s - cycle_s - EPS_S
        if (core or _changed(row)) and not _valid(fault, row):
            problems.append(f'{fault.stream}@{row.sim_s}: output {row.value_out} not the scheduled fault')
    return problems


def _check_coverage(fault: Fault, rows: Sequence[LogRow], cycle_s: float) -> list[str]:
    span = [r for r in rows if fault.start_s - cycle_s - EPS_S <= r.sim_s]
    span = [r for r in span if r.sim_s <= fault.end_s + cycle_s + EPS_S]
    before = [r for r in rows if r.sim_s < fault.start_s]
    after = [r for r in rows if r.sim_s >= fault.end_s]
    if not before or not after or not any(fault.active_at(r.sim_s) for r in rows):
        return [f'{fault.stream}: log lacks samples before, inside or after fault {fault.start_s} s']
    times = [r.sim_s for r in span]
    gaps = [b - a for a, b in zip(times, times[1:]) if b - a > cycle_s + 1.0e-6]
    return [f'{fault.stream}: sampling gap {max(gaps):.4f} s around fault {fault.start_s} s'] if gaps else []


def _check_timing(fault: Fault, rows: Sequence[LogRow], cycle_s: float) -> list[str]:
    near = [r for r in rows if fault.start_s - cycle_s - EPS_S <= r.sim_s <= fault.end_s + cycle_s + EPS_S]
    changed = [r for r in near if _changed(r)]
    if not changed:
        return [f'{fault.stream}: no sample was changed for fault {fault.start_s} s']
    problems = []
    if abs(changed[0].sim_s - fault.start_s) > cycle_s + EPS_S:
        problems.append(f'{fault.stream}: onset {changed[0].sim_s} s, scheduled {fault.start_s} s')
    if abs(changed[-1].sim_s + cycle_s - fault.end_s) > cycle_s + EPS_S:
        problems.append(f'{fault.stream}: last changed {changed[-1].sim_s} s, scheduled end {fault.end_s} s')
    return problems


def verify_injection(log: Sequence[LogRow], schedule: Sequence[Fault], cycle_s: float) -> list[str]:
    problems = []
    for i, one in enumerate(schedule):
        for two in schedule[i + 1:]:
            gap_s = max(two.start_s - one.end_s, one.start_s - two.end_s)
            if one.stream == two.stream and gap_s <= 2 * cycle_s + EPS_S:  # bands must not touch
                problems.append(f'{one.stream}: faults not more than two cycles apart cannot be told apart')
    for fault in schedule:
        rows = sorted((r for r in log if r.stream == fault.stream), key=lambda r: r.sim_s)
        found = _check_coverage(fault, rows, cycle_s)
        problems += found
        if not found:
            problems += _check_values(fault, rows, cycle_s)
            problems += _check_timing(fault, rows, cycle_s)
    for row in log:  # every changed row, on any stream, must be explained by a scheduled fault
        allowed = any(
            f.stream == row.stream and f.start_s - cycle_s - EPS_S <= row.sim_s <= f.end_s + cycle_s + EPS_S
            for f in schedule)
        if _changed(row) and not allowed:
            problems.append(f'{row.stream}@{row.sim_s}: changed with no scheduled fault')
    return problems
