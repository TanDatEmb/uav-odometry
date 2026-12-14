"""One seeded core_sim run under the harness, and the 22-seed batch (spec row "Tính tái lập", F15).

The seed sets the flight speed, the Mid-360S ray pattern and the noise of every sensor. The site
(origin, earth field, gravity) is illustrative. core_sim has no
PX4 process and reads no wall clock, so the harness gets a frozen wall time of 0.
"""
import hashlib
import json
import math
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np

from odom_sim.core_sim.lockstep import SCAN_STREAM, LockstepDriver, check_lockstep
from odom_sim.core_sim.stub_estimator import StubEstimator
from odom_sim.fault_injector.injector import FaultInjector
from odom_sim.harness.harness import HarnessRefused, batch_verdict
from odom_sim.sensors import aux_sensors, imu_gnss
from odom_sim.sensors.mid360_model import SCAN_PERIOD_S, Plane, make_pattern, simulate_scan
from odom_sim.sensors.trajectory import Channel, Trajectory
from odom_tools import require_m15_param

# docs/icd/topics.yaml rates
RATES_HZ = {'imu': 200, SCAN_STREAM: 10, 'gnss': 10, 'baro': 20, 'mag': 15, 'optical_flow': 50, 'range': 50}
ORIGIN_LLA = (21.0, 105.8, 12.0)  # illustrative site
FIELD_IN_E_GA = np.array([0.0, 0.38, -0.22])  # illustrative, not a cited WMM value
GAMMA = 9.787  # m/s^2, the Ha Noi example of M2
HEIGHT_M = 10.0
SCAN_PERIOD_NS = int(SCAN_PERIOD_S * 1e9)
RUN_NS = 2_000_000_000  # length of one scaffold run, long enough to lose a stream
RAYS_PER_SCAN = 100  # the stub only needs data that depends on the seed


@dataclass(frozen=True)
class SeedRun:
    trace: list
    verdict: str


def required_seeds(p_fail: float = 0.1, beta: float = 0.1) -> int:
    """Zero-failure rule of the spec: n = ceil(ln beta / ln(1 - p))."""
    return math.ceil(math.log(beta) / math.log(1.0 - p_fail))


def trace_digest(run: SeedRun) -> str:
    return hashlib.sha256(json.dumps(run.trace).encode()).hexdigest()


def _rows(t_ns: np.ndarray, *columns) -> list:
    values = np.column_stack(columns).astype(float)
    return [(int(t), row) for t, row in zip(t_ns, values)]


def make_streams(seed: int, lidar_stops_ns: int | None = None, run_ns: int = RUN_NS) -> dict:
    """All seven streams of one straight, level flight over flat ground towards a wall."""
    speed = np.random.default_rng(seed).uniform(1.0, 10.0)
    traj = Trajectory(x=Channel(rate=speed), z=Channel(offset=HEIGHT_M))
    stamps = {name: np.arange(run_ns * rate // 1_000_000_000) * 1_000_000_000 // rate
              for name, rate in RATES_HZ.items()}
    rng = {name: imu_gnss.stream_rng(seed, name) for name in RATES_HZ}
    arm = np.zeros(3)

    t = stamps['imu']
    streams = {'imu': _rows(t, *imu_gnss.simulate_imu(traj, t, arm, np.eye(3), GAMMA, rng['imu']))}
    t = stamps['gnss']
    fix = imu_gnss.simulate_gnss(traj, t, arm, ORIGIN_LLA, rng['gnss'])
    streams['gnss'] = _rows(t, *(fix[k] for k in ('latitude_deg', 'longitude_deg', 'altitude_msl_m',
                                                  'vel_n_m_s', 'vel_e_m_s', 'vel_d_m_s')))
    t = stamps['baro']
    air = aux_sensors.simulate_baro(traj, t, arm, ORIGIN_LLA[2], rng['baro'])
    streams['baro'] = _rows(t, air['baro_pressure_pa'], air['baro_alt_meter'])
    t = stamps['mag']
    streams['mag'] = _rows(t, aux_sensors.simulate_mag(traj, t, FIELD_IN_E_GA, rng['mag'])['magnetometer_ga'])
    t = stamps['optical_flow']
    flow = aux_sensors.simulate_flow(traj, t, arm, 0.0, rng['optical_flow'])
    streams['optical_flow'] = _rows(t, flow['pixel_flow'], flow['delta_angle'], flow['quality'])
    t = stamps['range']
    beam = aux_sensors.simulate_range(traj, t, arm, 0.0, rng['range'])
    streams['range'] = _rows(t, beam['current_distance'], beam['signal_quality'])

    planes = [Plane(np.array([1.0, 0.0, 0.0]), 40.0), Plane(np.array([0.0, 0.0, 1.0]), 0.0)]
    sigma_ang = math.radians(require_m15_param('sigma_ang')[0])

    def pose(t_s):
        return np.eye(3), np.array([speed * t_s, 0.0, HEIGHT_M])  # `traj`, one instant at a time

    lidar = []
    stop_ns = run_ns if lidar_stops_ns is None else min(run_ns, lidar_stops_ns)
    for t_start in range(0, stop_ns, SCAN_PERIOD_NS):
        offsets, dirs = make_pattern(int(rng[SCAN_STREAM].integers(2**32)), RAYS_PER_SCAN)
        scan = simulate_scan(planes, pose, t_start * 1e-9, offsets, dirs,
                             rng=rng[SCAN_STREAM], sigma_ang_rad=sigma_ang)
        lidar.append((t_start + SCAN_PERIOD_NS, scan.points_in_l_m.tolist()))  # stamped at the end
    streams[SCAN_STREAM] = lidar
    return streams


def _inject(streams: dict, injector: FaultInjector) -> dict:
    """Mark lost samples with None; they stay in the stream so the source heartbeat is kept."""
    if any(f.kind != 'dropout' or f.stream not in streams for f in injector.schedule):
        raise ValueError('core_sim injects only dropout, on a stream it has')
    events = sorted((t, name, i) for name, samples in streams.items() for i, (t, _) in enumerate(samples))
    out = {name: list(samples) for name, samples in streams.items()}
    for t, name, i in events:
        if injector.apply(name, t * 1e-9, 0.0) is None:
            out[name][i] = (t, None)
    return out


def run_seed(
    harness, commit: str, seed: int, t2_delay_ns: int, *, estimator=None,
    lidar_stops_ns: int | None = None, run_ns: int = RUN_NS, injector: FaultInjector | None = None,
    driver_type=LockstepDriver,
) -> SeedRun:
    """Run one seed; the verdict is FAIL if the lockstep contract or repeatability is broken."""
    estimator = estimator or StubEstimator()
    streams = make_streams(seed, lidar_stops_ns, run_ns)
    if injector is not None:
        streams = _inject(streams, injector)
    run_dir = harness.start(commit, seed, 0.0, streams=streams)

    def alive(t_ns, name):
        harness.heartbeat(name, t_ns * 1e-9)
        return harness.check(t_ns * 1e-9, 0.0)

    try:
        driver_type(estimator, t2_delay_ns).run(streams, alive)
        if harness.state != 'RUNNING':
            return SeedRun(estimator.trace, 'INVALID')
        (run_dir / 'trace.json').write_text(json.dumps(estimator.trace))
        scans = sum(value is not None for _, value in streams[SCAN_STREAM])
        passed = not check_lockstep(estimator.trace, t2_delay_ns, scans)
    except Exception as err:  # estimator crash or write error: never leave the run RUNNING
        harness.invalidate(f'run failed: {err}')
        return SeedRun(estimator.trace, 'INVALID')
    return SeedRun(estimator.trace, harness.finish(passed))


def run_batch(
    make_harness, commit: str, seeds: Iterable[int], t2_delay_ns: int, *,
    estimator_factory=StubEstimator, expected: int | None = None,
) -> str:
    """Run every seed twice; a seed passes only if both runs pass and are bit-identical.

    The batch needs `expected` distinct seeds, by default at least the zero-failure count.
    """
    seeds = list(seeds)
    if len(set(seeds)) != len(seeds):
        return 'INVALID'  # a repeated seed adds no coverage
    verdicts = []
    for seed in seeds:
        try:
            first, second = (
                run_seed(make_harness(), commit, seed, t2_delay_ns, estimator=estimator_factory())
                for _ in range(2))
        except HarnessRefused:  # a seed that could not start is missing evidence, not a skip
            verdicts.append('INVALID')
            continue
        pair = (first.verdict, second.verdict)
        verdict = 'INVALID' if 'INVALID' in pair else max(pair, key=lambda v: v.startswith('FAIL'))
        if verdict != 'INVALID' and trace_digest(first) != trace_digest(second):
            verdict = verdict.replace('PASS', 'FAIL')
        verdicts.append(verdict)
    return batch_verdict(verdicts, max(required_seeds(), len(seeds)) if expected is None else expected)
