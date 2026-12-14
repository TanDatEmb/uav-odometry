# ADR-0006: separate FAIL freshness from debounce; split S24

- Status: Accepted (owner, project thread 2026-12-14)
- Date: 2026-12-14
- Items: M13 (FAIL), M15 (`t_source_fresh`, `t_fail_debounce`), S21, S24; amends ADR-0001 decisions 3-4

## Context
ESER-001-F04: one window `T_fail` served as measurement age and as loss duration, so detection
could take about `2 T_fail`. With two windows and `t_source_fresh > t_fail_debounce`, the old exit
rule ("available for the debounce time") would also be met by one single measurement.
ESER-001-F15: S24 expected uninterrupted EV after `kill -9`, which holds for the logger but not for
the estimator (QD-18, S16).
Checks: `ci/scripts/tests/test_spec_numeric_m13_fail.py`.

## Decision
1. `t_source_fresh` is the age limit of a fused measurement; `t_fail_debounce` is the loss time
   before the alert. Enter FAIL when `t - t_last > t_source_fresh + t_fail_debounce`.
2. Leave FAIL when a run of fused measurements (gaps at most `t_source_fresh`) spans at least
   `t_fail_debounce` and the newest is still fresh. A single measurement never leaves FAIL.
3. Before the first fused measurement the state is FAIL (no EV).
4. Entry and exit are evaluated on every live IMU step of T1, also when nothing arrives. Only
   `t_last` and `t_run` change at the first fusion of a measurement; a measurement older than
   `t_last` changes nothing, and OOSM replay changes neither them nor the FAIL state.
5. S24 becomes S24a (logger or auxiliary process killed, EV uninterrupted) and S24b (estimator
   killed, EV stops, PX4 behaves as in S16).
6. New TREO row `t_source_fresh` with `value: null`.

## Consequences
- The T1 health code of M1 implements M13 with timeline tests; SITL and HIL evidence stay open.
- The alert time is bounded by `t_source_fresh + t_fail_debounce + dt_IMU`, but has no number until
  both values are set (REQ-05).
- Not covered: position integrity while optical flow keeps FAIL inactive (#16). ADR-0005 decision 3
  (EV after a long IMU gap) applies in addition to this rule.
