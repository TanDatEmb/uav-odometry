"""Simulated Mid-360S scan with a time stamp for every point (spec row "Khử méo của mô phỏng", N7).

Each point is measured at its own time `t_start + offset_time`, from the sensor pose at that time,
and reported in the sensor frame {L} of that instant, as the real sensor does. Rays are cast against
planes only. Pattern: seeded pseudo-random directions over the Mid-360S field of view (a stand-in
for the non-repetitive pattern; golden tests use planes, which do not depend on the pattern).
Range limits come from M15 (`r_min`, `r_max`). Scan period and point rate are the spec's
10 Hz and 200 000 points/s (single return, ADR-0003 basis).
"""
import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from odom_tools import require_m15_param

SCAN_PERIOD_S = 0.1
POINTS_PER_SCAN = 20_000
ELEVATION_MIN_RAD, ELEVATION_MAX_RAD = math.radians(-7.0), math.radians(52.0)  # spec: -7 to +52 deg

Pose = Callable[[float], tuple[np.ndarray, np.ndarray]]  # t_s -> (R_world_from_sensor, o_world_m)


@dataclass(frozen=True)
class Plane:
    n_in_w: np.ndarray  # unit normal
    c_m: float  # points x with n . x = c


@dataclass(frozen=True)
class Scan:
    offset_time_ns: np.ndarray  # int64, ascending, within [0, period)
    points_in_l_m: np.ndarray  # (N, 3), each in {L} at its own measurement time
    t_start_s: float


def make_pattern(seed: int, n_points: int = POINTS_PER_SCAN) -> tuple[np.ndarray, np.ndarray]:
    """Return (offset_time_ns, unit directions in {L})."""
    rng = np.random.default_rng(seed)
    offsets = np.sort(rng.integers(0, int(SCAN_PERIOD_S * 1e9), n_points, dtype=np.int64))
    az = rng.uniform(-math.pi, math.pi, n_points)
    el = rng.uniform(ELEVATION_MIN_RAD, ELEVATION_MAX_RAD, n_points)
    dirs = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)
    return offsets, dirs


def simulate_scan(
    planes: list[Plane], pose: Pose, t_start_s: float, offsets_ns: np.ndarray, dirs: np.ndarray,
    params_path=None,
) -> Scan:
    r_min, _ = require_m15_param('r_min', params_path)
    r_max, _ = require_m15_param('r_max', params_path)
    kept_t, kept_p = [], []
    for t_ns, d in zip(offsets_ns, dirs):
        rot, origin = pose(t_start_s + float(t_ns) * 1e-9)
        d_w = rot @ d
        best = None
        for plane in planes:
            denom = float(plane.n_in_w @ d_w)
            if abs(denom) < 1e-12:
                continue
            rng_m = (plane.c_m - float(plane.n_in_w @ origin)) / denom
            if rng_m > 0.0 and (best is None or rng_m < best):
                best = rng_m
        if best is not None and r_min <= best <= r_max:  # the nearest surface hides those behind it
            kept_t.append(t_ns)
            kept_p.append(best * d)  # range along the ray, in {L} at that instant
    return Scan(np.array(kept_t, dtype=np.int64), np.array(kept_p).reshape(-1, 3), t_start_s)


def reference_deskew(scan: Scan, pose: Pose, t_end_s: float) -> np.ndarray:
    """Bring every point to {L} at t_end using the true pose (test reference, not the M4 code)."""
    rot_e, o_e = pose(t_end_s)
    out = np.empty_like(scan.points_in_l_m)
    for i, (t_ns, p) in enumerate(zip(scan.offset_time_ns, scan.points_in_l_m)):
        rot_i, o_i = pose(scan.t_start_s + float(t_ns) * 1e-9)
        out[i] = rot_e.T @ (rot_i @ p + o_i - o_e)
    return out


def plane_residual_rms_m(points_in_l_m: np.ndarray, plane: Plane, pose: Pose, t_s: float) -> float:
    """RMS distance of points (in {L} at t_s) from the plane expressed in that frame."""
    rot, origin = pose(t_s)
    n_l = rot.T @ plane.n_in_w
    c_l = plane.c_m - float(plane.n_in_w @ origin)
    return float(np.sqrt(np.mean((points_in_l_m @ n_l - c_l) ** 2)))
