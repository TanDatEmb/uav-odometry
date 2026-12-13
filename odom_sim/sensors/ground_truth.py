"""Ground-truth recorder and its checks (spec row "Ghi ground truth (gz)", N7).

Frame: world FrameE (ENU), position `p_in_e_m` = (east, north, up), yaw `yaw_rad` about up,
counter-clockwise positive from east, so a right turn (clockwise seen from above) is negative.
Time is int64 nanoseconds. The 1 ms limit is that spec row's criterion, not an M15 parameter.
"""
import math
from dataclasses import dataclass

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
