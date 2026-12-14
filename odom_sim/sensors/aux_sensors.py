"""Simulated barometer, magnetometer, optical flow and range from the truth trajectory
(spec row "Mô phỏng cảm biến", WP-M0-12). Inputs are FrameE and body FLU; outputs are arrays named
after the PX4 message fields, in body FRD as PX4 publishes them.

PX4 fork 226db56, `Tools/simulation/gz` a15af96:
- Baro 3 Pa and magnetometer 3e-7 T white noise from `models/x500_base/model.sdf`, applied to each
  published sample (no averaging modelled).
- Flow signs from `EKF2.cpp` and `optical_flow_fusion.cpp`: (pixel_flow - delta_angle) / dt =
  (-v_y, v_x) / range at the sensor, in body FRD. `timestamp_sample` is the end of the integration
  window (`VehicleOpticalFlow.cpp`); `max_flow_rate` and ground limits from `GZBridge.cpp`.
- Range limits of `LW20`; outside them `signal_quality` is 0 (`PX4Rangefinder.cpp`).
PX4 adds no noise to flow or range, so their sigma is 0 unless a caller sets it.
The ground is a flat plane at `ground_z_m` of FrameE; the flow and range axis is body down.
"""
import math

import numpy as np

from odom_sim.sensors.trajectory import State, Trajectory

PX4_BARO_SIGMA_PA = 3.0
PX4_MAG_SIGMA_GA = 0.003  # 3e-7 T
LW20_MIN_M, LW20_MAX_M = 0.1, 100.0
PX4_MAX_FLOW_RATE, PX4_MAX_GROUND_M = 7.4, 30.0
_FRD_FROM_FLU = np.array([1.0, -1.0, -1.0])
_P0_PA, _LAPSE, _EXP = 101325.0, 2.25577e-5, 5.25588  # ISA troposphere


def _require(ok, what: str) -> None:
    if not ok:
        raise ValueError(what)


def _state(traj: Trajectory, t_ns: np.ndarray, offset_s: float = 0.0) -> State:
    _require(len(t_ns) > 1 and np.all(np.diff(t_ns) > 0), 'stamps must be ascending')
    return traj.state(t_ns * 1e-9 - offset_s)


def _sigma(value: float) -> float:
    _require(math.isfinite(value) and value >= 0.0, 'bad sigma')
    return value


def simulate_baro(
    traj: Trajectory, t_ns: np.ndarray, arm_in_b: np.ndarray, origin_alt_m: float,
    rng: np.random.Generator, sigma_pa: float = PX4_BARO_SIGMA_PA,
) -> dict:
    _require(math.isfinite(origin_alt_m), 'bad origin altitude')
    s = _state(traj, t_ns)
    alt = origin_alt_m + (s.p_in_e + s.r_in_e @ arm_in_b)[:, 2]
    pressure = _P0_PA * (1.0 - _LAPSE * alt)**_EXP + rng.standard_normal(len(t_ns)) * _sigma(sigma_pa)
    return {'timestamp_sample': t_ns // 1000, 'baro_pressure_pa': pressure,
            'baro_alt_meter': (1.0 - (pressure / _P0_PA)**(1.0 / _EXP)) / _LAPSE}


def simulate_mag(
    traj: Trajectory, t_ns: np.ndarray, field_in_e_ga: np.ndarray, rng: np.random.Generator,
    sigma_ga: float | None = None,
) -> dict:
    """`field_in_e_ga` is the earth field (east, north, up) at the site, from a cited source."""
    _require(np.all(np.isfinite(field_in_e_ga)), 'bad field')
    s = _state(traj, t_ns)
    field = np.einsum('nij,i->nj', s.r_in_e, field_in_e_ga) * _FRD_FROM_FLU
    noise = rng.standard_normal(field.shape) * _sigma(PX4_MAG_SIGMA_GA if sigma_ga is None else sigma_ga)
    return {'timestamp_sample': t_ns // 1000, 'magnetometer_ga': field + noise}


def _ground_range(s: State, arm_in_b: np.ndarray, ground_z_m: float) -> np.ndarray:
    """Distance from the sensor along body down to the ground; inf if the ray does not reach it."""
    _require(math.isfinite(ground_z_m), 'bad ground height')
    height = (s.p_in_e + s.r_in_e @ arm_in_b)[:, 2] - ground_z_m
    cos_tilt = s.r_in_e[:, 2, 2]
    hit = (cos_tilt > 0.0) & (height > 0.0)
    return np.where(hit, height / np.where(hit, cos_tilt, 1.0), np.inf)


def simulate_range(
    traj: Trajectory, t_ns: np.ndarray, arm_in_b: np.ndarray, ground_z_m: float,
    rng: np.random.Generator, sigma_m: float = 0.0,
) -> dict:
    distance = _ground_range(_state(traj, t_ns), arm_in_b, ground_z_m)
    distance = distance + rng.standard_normal(len(t_ns)) * _sigma(sigma_m)
    inside = (distance >= LW20_MIN_M) & (distance <= LW20_MAX_M)
    return {
        'timestamp': t_ns // 1000,
        'current_distance': np.where(distance > LW20_MAX_M, np.inf, distance),
        'min_distance': np.full(len(t_ns), LW20_MIN_M), 'max_distance': np.full(len(t_ns), LW20_MAX_M),
        'signal_quality': np.where(inside, -1, 0).astype(np.int8),  # -1: unknown, as PX4 publishes
    }


def simulate_flow(
    traj: Trajectory, t_ns: np.ndarray, arm_in_b: np.ndarray, ground_z_m: float,
    rng: np.random.Generator, sigma_rad_s: float = 0.0,
) -> dict:
    """Each sample integrates the window that ends at its stamp, using the middle of the window."""
    _require(len(t_ns) > 1 and np.all(np.diff(t_ns) > 0), 'stamps must be ascending')
    dt_s = float(np.median(np.diff(t_ns))) * 1e-9
    s = _state(traj, t_ns, dt_s / 2.0)
    vel = (np.einsum('nij,ni->nj', s.r_in_e, s.v_in_e) + np.cross(s.w_in_b, arm_in_b)) * _FRD_FROM_FLU
    distance = _ground_range(s, arm_in_b, ground_z_m)
    seen = np.isfinite(distance)
    safe = np.where(seen, distance, 1.0)
    rate = np.stack([-vel[:, 1] / safe, vel[:, 0] / safe], axis=1)
    rate += rng.standard_normal(rate.shape) * _sigma(sigma_rad_s)
    delta_angle = s.w_in_b * _FRD_FROM_FLU * dt_s
    n = len(t_ns)
    return {
        'timestamp_sample': t_ns // 1000,
        'pixel_flow': np.where(seen[:, None], delta_angle[:, :2] + rate * dt_s, 0.0),
        'delta_angle': delta_angle,
        'distance_m': np.where(seen & (distance <= LW20_MAX_M) & (distance >= LW20_MIN_M), distance, np.nan),
        'integration_timespan_us': np.full(n, round(dt_s * 1e6), dtype=np.uint32),
        'quality': np.where(seen, 255, 0).astype(np.uint8),
        'max_flow_rate': np.full(n, PX4_MAX_FLOW_RATE), 'min_ground_distance': np.zeros(n),
        'max_ground_distance': np.full(n, PX4_MAX_GROUND_M),
    }
