"""One seeded core_sim run under the harness, and the 22-seed batch (spec row "Tính tái lập", F15).

The seed sets the flight speed, the Mid-360S ray pattern and the IMU-rate samples. core_sim has no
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
from odom_sim.harness.harness import HarnessRefused, batch_verdict
from odom_sim.sensors.mid360_model import SCAN_PERIOD_S, Plane, make_pattern, simulate_scan

IMU_PERIOD_NS = 5_000_000  # 200 Hz, spec T1 rate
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


def make_streams(seed: int, lidar_stops_ns: int = RUN_NS) -> dict:
    rng = np.random.default_rng(seed)
    speed = rng.uniform(1.0, 10.0)
    wall = Plane(np.array([1.0, 0.0, 0.0]), 40.0)

    def pose(t_s):
        return np.eye(3), np.array([speed * t_s, 0.0, 0.0])

    imu = [(t, float(rng.standard_normal())) for t in range(0, RUN_NS, IMU_PERIOD_NS)]
    lidar = []
    for k, t_start in enumerate(range(0, min(RUN_NS, lidar_stops_ns), SCAN_PERIOD_NS)):
        offsets, dirs = make_pattern(int(rng.integers(2**32)) + k, RAYS_PER_SCAN)
        scan = simulate_scan([wall], pose, t_start * 1e-9, offsets, dirs)
        lidar.append((t_start + SCAN_PERIOD_NS, scan.points_in_l_m.tolist()))  # stamped at the end
    return {'imu': imu, SCAN_STREAM: lidar}


def run_seed(
    harness, commit: str, seed: int, t2_delay_ns: int, *, estimator=None,
    lidar_stops_ns: int = RUN_NS,
) -> SeedRun:
    """Run one seed; the verdict is FAIL if the lockstep contract or repeatability is broken."""
    estimator = estimator or StubEstimator()
    streams = make_streams(seed, lidar_stops_ns)
    run_dir = harness.start(commit, seed, 0.0, streams=streams)

    def alive(t_ns, name):
        harness.heartbeat(name, t_ns * 1e-9)
        return harness.check(t_ns * 1e-9, 0.0)

    try:
        LockstepDriver(estimator, t2_delay_ns).run(streams, alive)
        if harness.state != 'RUNNING':
            return SeedRun(estimator.trace, 'INVALID')
        (run_dir / 'trace.json').write_text(json.dumps(estimator.trace))
        passed = not check_lockstep(estimator.trace, t2_delay_ns, len(streams[SCAN_STREAM]))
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
