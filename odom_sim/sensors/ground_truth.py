"""Ground-truth recorder and its checks (spec row "Ghi ground truth (gz)", N7).

Frame: world FrameE (ENU), position `p_in_e_m` = (east, north, up), yaw `yaw_rad` about up,
counter-clockwise positive from east, so a right turn (clockwise seen from above) is negative.
Time is int64 nanoseconds. The 1 ms limit is that spec row's criterion, not an M15 parameter.
"""
import math
from dataclasses import dataclass

import numpy as np

MAX_TIME_OFFSET_MS = 1.0


def angle_diff_rad(a_rad: float, b_rad: float) -> float:
    """a - b wrapped to (-pi, pi]."""
    diff = math.fmod(a_rad - b_rad, 2.0 * math.pi)
    if diff <= -math.pi:
        diff += 2.0 * math.pi
    elif diff > math.pi:
        diff -= 2.0 * math.pi
    return diff


@dataclass(frozen=True)
class GtSample:
    t_ns: int
    p_in_e_m: tuple[float, float, float]
    yaw_rad: float


class GroundTruthRecorder:
    def __init__(self) -> None:
        self.samples: list[GtSample] = []

    def record(self, t_ns: int, p_in_e_m: tuple[float, float, float], yaw_rad: float) -> None:
        if self.samples and t_ns <= self.samples[-1].t_ns:
            raise ValueError('ground-truth time must increase')
        if not all(math.isfinite(v) for v in (*p_in_e_m, yaw_rad)):
            raise ValueError('ground-truth sample must be finite')
        self.samples.append(GtSample(t_ns, p_in_e_m, yaw_rad))


def check_known_motion(
    samples: list[GtSample], d_p_in_e_m: tuple[float, float, float], d_yaw_rad: float,
    tol_m: float, tol_rad: float,
) -> list[str]:
    """Net motion between first and last sample must match a motion known in advance."""
    if len(samples) < 2:
        return ['need at least two samples']
    first, last = samples[0], samples[-1]
    problems = []
    for axis, want in zip('ENU', d_p_in_e_m):
        got = last.p_in_e_m['ENU'.index(axis)] - first.p_in_e_m['ENU'.index(axis)]
        if not abs(got - want) <= tol_m:  # written so that NaN fails
            problems.append(f'{axis}: moved {got:.3f} m, expected {want:.3f} m')
    got_yaw = angle_diff_rad(last.yaw_rad, first.yaw_rad)
    if not abs(angle_diff_rad(got_yaw, d_yaw_rad)) <= tol_rad:
        problems.append(f'yaw: turned {got_yaw:.4f} rad, expected {d_yaw_rad:.4f} rad')
    return problems


def check_time_alignment(
    gt_t_ns: list[int], sensor_t_ns: list[int], max_offset_ms: float = MAX_TIME_OFFSET_MS,
) -> list[str]:
    """Samples of the same instants must be stamped within max_offset_ms in both streams."""
    if len(gt_t_ns) != len(sensor_t_ns) or not gt_t_ns:
        return [f'stream lengths differ or empty: {len(gt_t_ns)} vs {len(sensor_t_ns)}']
    worst_ms = max(abs(g - s) for g, s in zip(gt_t_ns, sensor_t_ns)) / 1.0e6
    return [f'time offset {worst_ms:.3f} ms exceeds {max_offset_ms} ms'] if worst_ms > max_offset_ms else []


def estimate_lag_ms(
    gt_t_ns: list[int], gt_yaw_rad: list[float], gyro_t_ns: list[int], gyro_z_radps: list[float],
    search_ms: float = 50.0, step_ms: float = 0.1, rule: str = 'end_of_step',
) -> float:
    """Stamp lag of the gyro stream behind ground truth, from content and not from stamps.

    Finds tau for which the integrated level-flight yaw rate, read at t + tau, differs from
    ground-truth yaw by the most nearly constant offset. Needs a yaw rate that varies.
    Gazebo only. `rule` is how a sample is integrated: 'end_of_step' is what Gazebo does (the
    sample stamped t drives the step ENDING at t, measured by `step_convention_errors`);
    'trapezoid' treats samples as instantaneous, as an estimator would, and reads half a world
    step later on the same data (the gate verdict uses this reading).
    """
    gt_t = np.array(gt_t_ns, dtype=np.int64)
    gyro_t = np.array(gyro_t_ns, dtype=np.int64)
    rate = np.array(gyro_z_radps, dtype=float)
    reach_ns = int(search_ms * 1.0e6)
    inside = (gt_t - reach_ns >= gyro_t[0]) & (gt_t + reach_ns <= gyro_t[-1])
    if inside.sum() < 10:
        raise ValueError('gyro stream does not cover the ground-truth window')
    held = rate[1:] if rule == 'end_of_step' else 0.5 * (rate[1:] + rate[:-1])
    turned = np.concatenate(([0.0], np.cumsum(held * np.diff(gyro_t) * 1.0e-9)))
    yaw = np.unwrap(np.array(gt_yaw_rad, dtype=float))[inside]
    lags_ms = np.arange(-search_ms, search_ms + step_ms / 2, step_ms)
    spread = [np.var(yaw - np.interp(gt_t[inside] + lag * 1.0e6, gyro_t, turned)) for lag in lags_ms]
    return float(lags_ms[int(np.argmin(spread))])


def step_convention_errors(
    t_ns: list[int], yaw_rad: list[float], rate_z_radps: list[float],
) -> dict[str, float]:
    """Largest per-step yaw mismatch (rad) of three readings of a gyro sample."""
    worst = {'end_of_step': 0.0, 'start_of_step': 0.0, 'trapezoid': 0.0}
    for k in range(1, len(t_ns)):
        dt = (t_ns[k] - t_ns[k - 1]) * 1.0e-9
        turned = angle_diff_rad(yaw_rad[k], yaw_rad[k - 1])
        now, before = rate_z_radps[k], rate_z_radps[k - 1]
        for name, rate in (('end_of_step', now), ('start_of_step', before),
                           ('trapezoid', 0.5 * (now + before))):
            worst[name] = max(worst[name], abs(turned - rate * dt))
    return worst
