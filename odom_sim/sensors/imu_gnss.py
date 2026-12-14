"""Simulated IMU and GNSS from the truth trajectory (spec row "Mô phỏng cảm biến", WP-M0-12).

Noise is ported from the PX4 fork at 226db56 with `Tools/simulation/gz` at a15af96:
IMU white noise from `models/x500_base/model.sdf` (250 Hz, modelled on the FC's IIM42653, used for
the Mid-360S IMU only as a stand-in until its Allan variance is measured); GNSS error from
`src/modules/simulation/gz_bridge/GZBridge.cpp` (`addGpsNoise`, `navSatCallback`). PX4 steps its
GNSS model at the 30 Hz navsat rate, so it is converted to a time constant and a stationary sigma.
"""
import math
from dataclasses import dataclass

import numpy as np

from odom_sim.sensors.trajectory import Trajectory

STREAMS = ('imu', 'lidar', 'gnss', 'baro', 'mag', 'optical_flow', 'range')  # order fixes each rng
PX4_IMU_HZ = 250.0
PX4_GYRO_SIGMA = 0.0008726646  # rad/s per sample
PX4_ACCEL_SIGMA = (0.00637, 0.00637, 0.00686)  # m/s^2 per sample
PX4_NAVSAT_HZ = 30.0
# WGS84
_A_M, _E2 = 6378137.0, 6.69437999014e-3


def stream_rng(seed: int, stream: str) -> np.random.Generator:
    """Independent generator per stream: enabling one sensor changes no other."""
    if stream not in STREAMS:
        raise ValueError(f'unknown stream {stream!r}')
    return np.random.default_rng(np.random.SeedSequence(seed).spawn(len(STREAMS))[STREAMS.index(stream)])


def _require(ok, what: str) -> None:
    if not ok:
        raise ValueError(what)


def _non_negative(value) -> bool:
    return bool(np.all(np.isfinite(value)) and np.all(np.asarray(value) >= 0.0))


def sample_sigma(sigma, from_hz: float, to_hz: float):
    """Per-sample sigma of the same white noise density at another rate."""
    _require(_non_negative(sigma) and from_hz > 0.0 and to_hz > 0.0, 'bad sigma or rate')
    return np.asarray(sigma) * math.sqrt(to_hz / from_hz)


def imu_truth(
    traj: Trajectory, t_s: np.ndarray, arm_in_b: np.ndarray, r_b_from_i: np.ndarray, gamma: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Noise-free angular rate and specific force in {I}, for an IMU at `arm_in_b` from the origin
    of the body; both lever-arm terms, `dw x l` and `w x (w x l)`, are included."""
    _require(math.isfinite(gamma) and gamma > 0.0, 'gamma must be positive')
    s = traj.state(t_s)
    f_b = np.einsum('nij,ni->nj', s.r_in_e, s.a_in_e + [0.0, 0.0, gamma])
    f_b += np.cross(s.dw_in_b, arm_in_b) + np.cross(s.w_in_b, np.cross(s.w_in_b, arm_in_b))
    return s.w_in_b @ r_b_from_i, f_b @ r_b_from_i


def simulate_imu(
    traj: Trajectory, t_ns: np.ndarray, arm_in_b: np.ndarray, r_b_from_i: np.ndarray, gamma: float,
    rng: np.random.Generator, gyro_sigma=None, accel_sigma=None,
) -> tuple[np.ndarray, np.ndarray]:
    """(gyro, accel) samples at the rate of `t_ns`; sigmas are per sample, PX4 values if None."""
    _require(len(t_ns) > 1 and np.all(np.diff(t_ns) > 0), 'stamps must be ascending')
    rate_hz = 1e9 / float(np.median(np.diff(t_ns)))
    if gyro_sigma is None:
        gyro_sigma = sample_sigma(PX4_GYRO_SIGMA, PX4_IMU_HZ, rate_hz)
    if accel_sigma is None:
        accel_sigma = sample_sigma(PX4_ACCEL_SIGMA, PX4_IMU_HZ, rate_hz)
    _require(_non_negative(gyro_sigma) and _non_negative(accel_sigma), 'bad sigma')
    gyro, accel = imu_truth(traj, t_ns * 1e-9, arm_in_b, r_b_from_i, gamma)
    return (gyro + rng.standard_normal(gyro.shape) * gyro_sigma,
            accel + rng.standard_normal(accel.shape) * accel_sigma)


@dataclass(frozen=True)
class GmAxis:
    """First-order Gauss-Markov error: time constant and stationary sigmas."""
    tau_s: float
    sigma_h: float
    sigma_v: float


@dataclass(frozen=True)
class GnssModel:
    pos: GmAxis  # m
    vel: GmAxis  # m/s


def gm_from_step(a: float, drive_h: float, drive_v: float, step_hz: float) -> GmAxis:
    """Continuous form of `x_k = a x_(k-1) + drive w_k` stepped at `step_hz`."""
    _require(0.0 < a < 1.0 and step_hz > 0.0 and _non_negative((drive_h, drive_v)), 'bad step model')
    gain = 1.0 / math.sqrt(1.0 - a * a)
    return GmAxis(-1.0 / (step_hz * math.log(a)), drive_h * gain, drive_v * gain)


# a = 0.95 - 0.02; drive = 0.01 * 0.8 (vertical 1.5x). Velocity: a = 0.85; 0.2 * 0.05 (vertical 1.2x).
PX4_GNSS = GnssModel(gm_from_step(0.93, 0.008, 0.012, PX4_NAVSAT_HZ),
                     gm_from_step(0.85, 0.010, 0.012, PX4_NAVSAT_HZ))


def _gm_series(axis: GmAxis, n: int, dt_s: float, rng: np.random.Generator) -> np.ndarray:
    _require(axis.tau_s > 0.0 and _non_negative((axis.sigma_h, axis.sigma_v)), 'bad Gauss-Markov axis')
    a = math.exp(-dt_s / axis.tau_s)
    white = rng.standard_normal((n, 3))
    out = np.empty((n, 3))
    out[0] = white[0]  # stationary start (PX4 starts at zero)
    for k in range(1, n):
        out[k] = a * out[k - 1] + math.sqrt(1.0 - a * a) * white[k]
    return out * [axis.sigma_h, axis.sigma_h, axis.sigma_v]


def _enu_to_lla(enu_m: np.ndarray, origin_lla: tuple[float, float, float]):
    lat0, lon0 = math.radians(origin_lla[0]), math.radians(origin_lla[1])
    sl, cl, so, co = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    n0 = _A_M / math.sqrt(1.0 - _E2 * sl * sl)
    ecef0 = np.array([(n0 + origin_lla[2]) * cl * co, (n0 + origin_lla[2]) * cl * so,
                      (n0 * (1.0 - _E2) + origin_lla[2]) * sl])
    enu_axes = np.array([[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]])
    x, y, z = (ecef0 + enu_m @ enu_axes).T
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1.0 - _E2))
    for _ in range(5):
        n = _A_M / np.sqrt(1.0 - _E2 * np.sin(lat)**2)
        alt = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1.0 - _E2 * n / (n + alt)))
    return np.degrees(lat), np.degrees(np.arctan2(y, x)), alt


def simulate_gnss(
    traj: Trajectory, t_ns: np.ndarray, arm_in_b: np.ndarray, origin_lla: tuple[float, float, float],
    rng: np.random.Generator, model: GnssModel = PX4_GNSS,
) -> dict:
    """Arrays named after `SensorGps` fields for an antenna at `arm_in_b`; `origin_lla` is the
    geodetic position (deg, deg, m) of the FrameE origin and must not be at a pole."""
    _require(len(t_ns) > 1 and np.all(np.diff(t_ns) > 0), 'stamps must be ascending')
    _require(abs(origin_lla[0]) < 89.0 and all(math.isfinite(v) for v in origin_lla), 'bad origin')
    dt_s = float(np.median(np.diff(t_ns))) * 1e-9
    s = traj.state(t_ns * 1e-9)
    n = len(t_ns)
    pos = s.p_in_e + s.r_in_e @ arm_in_b + _gm_series(model.pos, n, dt_s, rng)
    vel = (s.v_in_e + np.einsum('nij,nj->ni', s.r_in_e, np.cross(s.w_in_b, arm_in_b))
           + _gm_series(model.vel, n, dt_s, rng))
    lat, lon, alt = _enu_to_lla(pos, origin_lla)

    def full(value, dtype=np.float32):
        return np.full(n, value, dtype=dtype)

    vn, ve, vd = vel[:, 1], vel[:, 0], -vel[:, 2]
    return {
        'timestamp_sample': t_ns // 1000, 'latitude_deg': lat, 'longitude_deg': lon,
        'altitude_msl_m': alt, 'altitude_ellipsoid_m': alt,
        'vel_n_m_s': vn, 'vel_e_m_s': ve, 'vel_d_m_s': vd, 'vel_m_s': np.hypot(vn, ve),
        'cog_rad': np.arctan2(ve, vn), 'vel_ned_valid': full(True, bool),
        'fix_type': full(3, np.uint8), 'eph': full(0.9), 'epv': full(1.78), 'hdop': full(0.7),
        'vdop': full(1.1), 's_variance_m_s': full(0.4), 'c_variance_rad': full(0.1),
        'jamming_state': full(0, np.uint8), 'spoofing_state': full(0, np.uint8),
    }
