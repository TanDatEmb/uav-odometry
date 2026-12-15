"""Gate Bac 2 checks on one PX4 SITL gz x500: ground truth and parameter read-back (M0).

Run `make sitl` first, then `python3 -m odom_sim.harness.sitl_gate <new output dir>`.
Exits 0 only if every check passes and every must-fail case fails.
The flight uses the stock x500 parameters: it checks the recorder, not an estimator.
"""
import importlib.util
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import threading
import time

from odom_sim.harness.harness import Harness, HarnessRefused
from odom_sim.harness.world_step import observed_step_ns, world_step_s, write_gate_world
from odom_sim.harness.prechecks import param_readback_check, stale_process_check
from odom_sim.sensors.ground_truth import (
    MAX_TIME_OFFSET_MS, GroundTruthRecorder, angle_diff_rad, check_known_motion, estimate_lag_ms,
    step_convention_errors)

REPO = pathlib.Path(__file__).resolve().parents[2]
PX4_WORLD = REPO / 'third_party/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf'
GATE_STEP_S = 0.001  # 1 ms: half a step, 0.5 ms, is under the 1 ms limit
STEP_WORLD = REPO / 'odom_sim/worlds/imu_step.sdf'
GAZEBO_START_STEPS, STEP_TORQUE_RADPS2 = 2, 0.5  # torque 0.5, unit inertia (imu_step.sdf)
BUILD = REPO / 'third_party/PX4-Autopilot/build/px4_sitl_default'
CONFIG = REPO / 'px4_config/1.18'
MODEL = 'x500_0'
NORTH_M, EAST_M = 10.0, 5.0  # unequal, so a swapped or mirrored horizontal axis shows
# Margins that separate a right axis and sign from a wrong one (5 m, 90 deg); not an accuracy
# requirement on anything.
TOL_M, TOL_RAD = 1.0, math.radians(10.0)
M_PER_DEG_LAT = 111320.0


def px4(wd: pathlib.Path, tool: str, *args: str) -> str:
    done = subprocess.run(
        [BUILD / 'bin' / f'px4-{tool}', *args], cwd=wd, capture_output=True, text=True, timeout=30)
    return done.stdout + done.stderr


def start_sitl(wd: pathlib.Path) -> subprocess.Popen:
    worlds = write_gate_world(PX4_WORLD, wd, GATE_STEP_S)
    script = (f'. "{BUILD}/rootfs/gz_env.sh" && export PX4_GZ_WORLDS="{worlds}" && '
              f'exec "{BUILD}/bin/px4" -d "{BUILD}/etc" -w "{wd}"')
    env = {**os.environ, 'HEADLESS': '1', 'PX4_SIM_MODEL': 'gz_x500', 'GZ_IP': '127.0.0.1'}
    log = open(wd / 'px4.log', 'w')
    proc = subprocess.Popen(
        ['bash', '-c', script], cwd=wd, env=env, stdin=subprocess.DEVNULL, stdout=log,
        stderr=subprocess.STDOUT, start_new_session=True)
    deadline = time.monotonic() + 120.0
    while 'Startup script returned successfully' not in (wd / 'px4.log').read_text(errors='ignore'):
        if proc.poll() is not None or time.monotonic() > deadline:
            stop_sitl(wd, proc)
            raise RuntimeError(f'PX4 SITL did not start, see {wd / "px4.log"}')
        time.sleep(0.5)
    return proc


def stop_sitl(wd: pathlib.Path, proc: subprocess.Popen) -> None:
    """Ask PX4 to stop, then end only the process group this run started (PX4 and gz)."""
    try:
        px4(wd, 'shutdown')
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        time.sleep(2.0)


class Streams:
    """Ground-truth pose and IMU yaw rate from Gazebo, both on sim time."""

    def __init__(self) -> None:
        from gz.msgs10.imu_pb2 import IMU
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node

        self.gt = GroundTruthRecorder()
        self.gyro_t_ns: list[int] = []
        self.gyro_z: list[float] = []
        self.on_sample = lambda name, sim_s: None
        self._lock = threading.Lock()
        self._node = Node()
        self._node.subscribe(Pose_V, '/world/default/dynamic_pose/info', self._pose)
        self._node.subscribe(
            IMU, f'/world/default/model/{MODEL}/link/base_link/sensor/imu_sensor/imu', self._imu)

    @staticmethod
    def _t_ns(msg) -> int:
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec

    def _pose(self, msg) -> None:
        for pose in msg.pose:
            if pose.name == MODEL:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                t_ns = self._t_ns(msg)
                with self._lock:
                    if not self.gt.samples or t_ns > self.gt.samples[-1].t_ns:
                        p = pose.position
                        self.gt.record(t_ns, (p.x, p.y, p.z), yaw)
                self.on_sample('gt', t_ns * 1.0e-9)

    def _imu(self, msg) -> None:
        t_ns = self._t_ns(msg)
        with self._lock:
            if not self.gyro_t_ns or t_ns > self.gyro_t_ns[-1]:
                self.gyro_t_ns.append(t_ns)
                self.gyro_z.append(msg.angular_velocity.z)
        self.on_sample('imu', t_ns * 1.0e-9)

    def sim_s(self) -> float:
        """Newest stamp of either stream, so that one dead stream cannot freeze the clock."""
        newest = [self.gt.samples[-1].t_ns] if self.gt.samples else []
        newest += self.gyro_t_ns[-1:]
        return max(newest, default=0) * 1.0e-9

    def gyro(self) -> tuple[list[int], list[float]]:
        with self._lock:
            return list(self.gyro_t_ns), list(self.gyro_z)


class Gcs:
    """The ground-station link: heartbeat, state read-back and reposition commands."""

    def __init__(self) -> None:
        from pymavlink import mavutil

        self.mavlink = mavutil.mavlink
        self.link = mavutil.mavlink_connection('udpin:127.0.0.1:14550')
        if self.link.wait_heartbeat(timeout=20) is None:
            raise RuntimeError('no MAVLink heartbeat from PX4')
        self.state: dict = {}
        self._beat_s = 0.0

    def poll(self) -> bool:
        if time.monotonic() - self._beat_s > 0.5:
            self.link.mav.heartbeat_send(
                self.mavlink.MAV_TYPE_GCS, self.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self._beat_s = time.monotonic()
        msg = self.link.recv_match(blocking=True, timeout=0.1)
        if msg is not None:
            self.state[msg.get_type()] = msg
        return msg is not None

    def reposition(self, lat_deg: float, lon_deg: float, yaw_ned_rad: float) -> None:
        # PX4 reads param4 of DO_REPOSITION in radians (navigator_main.cpp); z NaN keeps altitude.
        self.link.mav.command_int_send(
            self.link.target_system, self.link.target_component, self.mavlink.MAV_FRAME_GLOBAL,
            self.mavlink.MAV_CMD_DO_REPOSITION, 0, 0, -1.0, 1.0, 0.0, yaw_ned_rad,
            int(round(lat_deg * 1e7)), int(round(lon_deg * 1e7)), float('nan'))


def fly(harness: Harness, gcs: Gcs, streams: Streams, seconds: float, until=lambda: False) -> bool:
    """Keep the link and the harness alive for `seconds` of sim time; True once `until` holds."""
    end = streams.sim_s() + seconds
    wall_end = time.monotonic() + 10 * seconds + 30
    while streams.sim_s() < end and time.monotonic() < wall_end:
        if gcs.poll():
            harness.px4_response(time.monotonic())
        if not harness.check(streams.sim_s(), time.monotonic()):
            raise RuntimeError(f'run invalid: {harness.reason}')
        if until():
            return True
    if streams.sim_s() < end:
        raise RuntimeError('sim time stopped advancing')
    return False


def silent_stream_check(out: pathlib.Path, gcs: Gcs, streams: Streams, commit: str) -> str:
    """Must-fail: a run that expects a stream nobody feeds has to become INVALID on live data."""
    harness = Harness(out)
    harness.start(
        commit, 0, time.monotonic(), streams=('gt', 'imu', 'silent'), sim_s=streams.sim_s())
    streams.on_sample = harness.heartbeat
    try:
        fly(harness, gcs, streams, 5.0)
    except RuntimeError:
        return harness.reason or ''
    harness.invalidate('silent stream not noticed')
    return ''


def ground_truth_run(wd: pathlib.Path, out: pathlib.Path, commit: str) -> dict:
    streams = Streams()
    gcs = Gcs()
    deadline = time.monotonic() + 30
    while not streams.gt.samples or not streams.gyro_t_ns:
        if time.monotonic() > deadline:
            raise RuntimeError('no Gazebo pose or IMU messages')
        gcs.poll()
    harness = Harness(out)
    harness.start(commit, 0, time.monotonic(), streams=('gt', 'imu'), sim_s=streams.sim_s())
    streams.on_sample = harness.heartbeat
    try:
        ground_z = streams.gt.samples[-1].p_in_e_m[2]
        for _ in range(30):
            px4(wd, 'commander', 'arm')
            px4(wd, 'commander', 'takeoff')
            if fly(harness, gcs, streams, 3.0,
                   until=lambda: streams.gt.samples[-1].p_in_e_m[2] - ground_z > 1.0):
                break
        else:
            raise RuntimeError('vehicle did not take off')
        fly(harness, gcs, streams, 10.0)
        here = gcs.state['GLOBAL_POSITION_INT']
        lat, lon = here.lat * 1e-7, here.lon * 1e-7
        yaw = gcs.state['ATTITUDE'].yaw + math.pi / 2  # NED yaw: plus is a right turn
        first = len(streams.gt.samples) - 1
        gcs.reposition(lat, lon, yaw)
        fly(harness, gcs, streams, 10.0)
        turn_end = len(streams.gt.samples)
        north = lat + NORTH_M / M_PER_DEG_LAT
        gcs.reposition(north, lon, yaw)
        fly(harness, gcs, streams, 12.0)
        gcs.reposition(
            north, lon + EAST_M / (M_PER_DEG_LAT * math.cos(math.radians(lat))), yaw)
        fly(harness, gcs, streams, 10.0)
    except BaseException:
        harness.invalidate('flight aborted')
        raise
    samples = streams.gt.samples[first:]
    turn = streams.gt.samples[first:turn_end]
    gyro_t, gyro_z = streams.gyro()
    (out / 'streams.json').write_text(json.dumps({
        'gt': [[g.t_ns, g.yaw_rad] for g in samples], 'turn_samples': turn_end - first,
        'gyro': list(zip(gyro_t, gyro_z))}))
    gt_t, gt_yaw = [s.t_ns for s in turn], [s.yaw_rad for s in turn]
    # The verdict reads the gyro as instantaneous samples, as an estimator reads a Mid-360S IMU.
    # The per-step reading (a Gazebo sample is the rate of the step ending at its stamp) is only
    # exact when the IMU period equals the world step, so it stays a diagnostic.
    lag_ms = estimate_lag_ms(gt_t, gt_yaw, gyro_t, gyro_z, rule='trapezoid')
    step_s = world_step_s((wd / 'worlds/default.sdf').read_text())
    gaps = [b - a for a, b in zip(gt_t, gt_t[1:])] + [b - a for a, b in zip(gyro_t, gyro_t[1:])]
    seen_step_ns = observed_step_ns(gaps)
    # A sample stamped t is the rate of the step ending at t: half a step late, taken out here.
    stamp_error_ms = lag_ms - 0.5e3 * step_s
    shifted_ms = estimate_lag_ms(
        gt_t, gt_yaw, [t + 20_000_000 for t in gyro_t], gyro_z, rule='trapezoid')
    moved = (EAST_M, NORTH_M, 0.0)
    result = {
        'gt_samples': len(samples),
        'moved_e_n_u_m': [samples[-1].p_in_e_m[i] - samples[0].p_in_e_m[i] for i in range(3)],
        'climbed_m': samples[0].p_in_e_m[2] - ground_z,
        'turned_deg': math.degrees(angle_diff_rad(samples[-1].yaw_rad, samples[0].yaw_rad)),
        'motion_problems': check_known_motion(samples, moved, -math.pi / 2, TOL_M, TOL_RAD),
        'lag_ms': lag_ms,
        'world_step_s': step_s,
        'observed_step_ns': seen_step_ns,
        'stamp_error_ms': stamp_error_ms,
        'lag_ms_if_gyro_were_held_per_step': estimate_lag_ms(gt_t, gt_yaw, gyro_t, gyro_z),
        'must_fail_swapped_axis': check_known_motion(
            samples, (NORTH_M, EAST_M, 0.0), -math.pi / 2, TOL_M, TOL_RAD),
        'must_fail_mirrored_east': check_known_motion(
            samples, (-EAST_M, NORTH_M, 0.0), -math.pi / 2, TOL_M, TOL_RAD),
        'must_fail_wrong_turn': check_known_motion(samples, moved, math.pi / 2, TOL_M, TOL_RAD),
        'must_fail_lag_20ms_ms': shifted_ms,
    }
    motion_ok = bool(
        not result['motion_problems'] and result['climbed_m'] > TOL_M
        and result['must_fail_swapped_axis'] and result['must_fail_mirrored_east']
        and result['must_fail_wrong_turn'])
    result['passed'] = bool(
        motion_ok and abs(lag_ms) <= MAX_TIME_OFFSET_MS
        and abs(stamp_error_ms) <= MAX_TIME_OFFSET_MS and seen_step_ns == round(step_s * 1.0e9)
        and abs(shifted_ms - lag_ms - 20.0) <= MAX_TIME_OFFSET_MS)
    result['verdict'] = harness.finish(result['passed'])  # INVALID if the record cannot be written
    result['must_fail_silent_stream'] = silent_stream_check(out, gcs, streams, commit)
    result['passed'] = bool(
        result['passed'] and result['verdict'].startswith('PASS')
        and 'stream silent' in result['must_fail_silent_stream'])
    return result


def step_run(out: pathlib.Path) -> dict:
    """Measure in a one-body world what `estimate_lag_ms` assumes about a Gazebo gyro sample."""
    from gz.msgs10.imu_pb2 import IMU
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node

    yaw: dict[int, float] = {}
    rate: dict[int, float] = {}

    def on_pose(msg) -> None:
        q = msg.orientation
        yaw[Streams._t_ns(msg)] = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_imu(msg) -> None:
        rate[Streams._t_ns(msg)] = msg.angular_velocity.z

    node = Node()
    node.subscribe(Pose, '/model/body/pose', on_pose)
    node.subscribe(IMU, '/imu_step/imu', on_imu)
    with open(out / 'imu_step.log', 'w') as log:
        subprocess.run(
            ['gz', 'sim', '-s', '-r', '--iterations', '500', STEP_WORLD],
            stdout=log, stderr=subprocess.STDOUT, timeout=60, check=True)
    time.sleep(1.0)  # let the last messages arrive
    step_s = world_step_s(STEP_WORLD.read_text())
    step_ns = round(step_s * 1.0e9)
    # Raw messages (3 of 16 runs): Gazebo's pose publisher sent the same yaw at iterations 1 and 2;
    # from iteration 3 on, pose and rate match every step. Stamps up to the first
    # GAZEBO_START_STEPS iterations are left out; a stale pose later in the run still fails.
    times = [t for t in sorted(set(yaw) & set(rate)) if t > GAZEBO_START_STEPS * step_ns]
    if len(times) < 100 or times[-1] - times[0] != step_ns * (len(times) - 1):
        return {'steps': len(times), 'step_s': step_s, 'passed': False}
    worst = step_convention_errors(times, [yaw[t] for t in times], [rate[t] for t in times])
    # The rate grows alpha * step per step: start-of-step is off by alpha * step^2 per step and
    # the trapezoid by half of that (8 and 4 urad at 4 ms). The sample period equals the step here.
    start_err = STEP_TORQUE_RADPS2 * step_s * step_s
    passed = (worst['end_of_step'] < 0.05 * start_err
              and min(worst['start_of_step'], worst['trapezoid']) > 0.3 * start_err)
    return {'steps': len(times), 'step_s': step_s, 'worst_rad': worst, 'passed': passed}


def load_verifier():
    spec = importlib.util.spec_from_file_location('verify_fc_params', CONFIG / 'verify_fc_params.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def param_run(wd: pathlib.Path, out: pathlib.Path, commit: str) -> dict:
    verifier = load_verifier()
    _, expected = verifier.load_expected(CONFIG / 'params.yaml', 'sitl')
    for name, spec in expected.items():
        px4(wd, 'param', 'set', name, str(spec['value']))

    def read(name: str) -> float | None:
        words = px4(wd, 'param', 'show', '-q', name).split()
        return float(words[-1]) if words else None

    def verify(label: str) -> dict:
        dump = wd / f'readback_{label}.txt'
        dump.write_text(px4(wd, 'ver', 'all') + px4(wd, 'param', 'show', '-a'))
        return verifier.verify(CONFIG / 'params.yaml', dump, 'sitl', fw_info_path=None)

    want = {name: float(spec['value']) for name, spec in expected.items()}

    def attempt() -> str:
        harness = Harness(out, prechecks=[param_readback_check(want, read)])
        try:
            harness.start(commit, 0, time.monotonic())
        except HarnessRefused as err:
            return f'refused: {err}'
        return harness.finish(True)

    good = verify('good')
    result = {'checked': good['checked'], 'failures': good['failures'], 'harness': attempt()}
    px4(wd, 'param', 'set', 'EKF2_HGT_REF', '3')  # M14/F12 forbids vision as height reference
    result['must_fail_verifier'] = verify('bad')['failures']
    result['must_fail_harness'] = attempt()
    result['passed'] = bool(
        good['status'] == 'PASS' and result['harness'].startswith('PASS')
        and any('EKF2_HGT_REF' in f for f in result['must_fail_verifier'])
        and result['must_fail_harness'].startswith('refused'))
    return result


def main() -> int:
    if len(sys.argv) != 2:
        print('usage: python3 -m odom_sim.harness.sitl_gate <new output dir>', file=sys.stderr)
        return 2
    os.environ.setdefault('GZ_IP', '127.0.0.1')
    stale = stale_process_check()()
    if stale:
        print(stale, file=sys.stderr)
        return 2
    out = pathlib.Path(sys.argv[1]).resolve()
    wd = out / 'px4'
    wd.mkdir(parents=True, exist_ok=False)
    commit = subprocess.run(
        ['git', 'rev-parse', '--short', 'HEAD'], cwd=REPO, capture_output=True, text=True,
        check=True).stdout.strip()
    proc = start_sitl(wd)
    try:
        report = {'commit': commit, 'ground_truth': ground_truth_run(wd, out, commit),
                  'params': param_run(wd, out, commit)}
    finally:
        stop_sitl(wd, proc)
    # After the flight: in gz-transport13 Python, loading this world's message types first makes the
    # later Pose_V subscription raise "No message class registered for 'gz.msgs.Pose'".
    report['gyro_step'] = step_run(out)
    report['passed'] = all(report[k]['passed'] for k in ('gyro_step', 'ground_truth', 'params'))
    (out / 'report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
