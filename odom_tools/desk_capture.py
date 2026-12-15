"""Record a real Mid-360S on a desk and check the recording (WP-M0-14, D-c).

The driver and ptp4l run separately. With ROS 2 and the workspace sourced, and in the driver's
terminal too: export FASTRTPS_DEFAULT_PROFILES_FILE=$PWD/odom_tools/fastdds_large_messages.xml
    python3 -m odom_tools.desk_capture record <new dir> --seconds 600 --still
    python3 -m odom_tools.desk_capture check <bag dir> [--still]
`record` writes a bag (IMU and health; add --points for point clouds) and checks it.
Exit code 0 pass, 1 fail, 2 wrong use. FAIL is a structural fault. FAIL_DIAGNOSTIC rests only on
`livox_stale_timeout`, which is TREO until the hardware bench. Rates and noise are only reported,
because no threshold for them exists yet.
"""
import argparse
import json
import math
import os
import pathlib
import re
import shutil
import signal
import subprocess
import sys
import time

import numpy as np

from odom_tools import require_m15_param

GAMMA_MPS2 = 9.80665  # the livox_driver default
IMU_PERIOD_NS = 5_000_000  # ICD: Livox IMU 200 Hz
SCAN_PERIOD_NS = 100_000_000  # the livox_driver default scan_period_ms
FAULT_COUNTERS = ('udp_breaks', 'dropped_non_ptp', 'wrong_type_pkts', 'scan_overflows',
                  'accel_unit_faults')
REPO = pathlib.Path(__file__).resolve().parents[1]
DDS_PROFILE = pathlib.Path(__file__).resolve().with_name('fastdds_large_messages.xml')


def recorder_lost(log: str) -> int:
    """Messages the recorder itself dropped, so that they are not blamed on the sensor."""
    return sum(int(n) for n in re.findall(r'messages lost on the transport layer: (\d+)', log, re.I))


DIAG_ERROR = 2  # diagnostic_msgs/DiagnosticStatus.ERROR


def health_entry(message) -> dict:
    """One /livox/health message as a flat dict, keeping the driver's own level and reason."""
    entry: dict = {}
    for status in message.status:
        level = status.level[0] if isinstance(status.level, bytes) else int(status.level)
        entry.update({kv.key: kv.value for kv in status.values})
        entry.update(level=level, message=status.message)
    return entry


def stop_recorder(proc: subprocess.Popen, timeout_s: float = 60.0) -> None:
    """SIGINT lets the bag close cleanly; a recorder that will not stop is killed and reported."""
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
        raise RuntimeError('recorder did not stop and was killed; the bag may be incomplete')


def timing(t_ns: np.ndarray, period_ns: int) -> dict:
    """Rate, jitter and lost periods of one stream, from its own stamps.

    Losses are counted against the nominal period: one estimated from the stream itself hides
    drops that happen often. `rate_hz` is what was seen.
    """
    dt = np.diff(np.asarray(t_ns, dtype=np.int64))
    if len(dt) == 0:
        return {'count': len(t_ns), 'not_increasing': 0, 'missing': 0}
    lost = np.round(dt[dt > 0] / period_ns).astype(np.int64) - 1
    span = int(np.sum(dt))
    return {
        'count': len(t_ns), 'not_increasing': int((dt <= 0).sum()),
        'missing': int(lost[lost > 0].sum()), 'rate_hz': 1e9 * len(dt) / span if span > 0 else 0.0,
        'dt_min_ms': float(dt.min()) / 1e6, 'dt_max_ms': float(dt.max()) / 1e6,
        'dt_std_ms': float(dt.std()) / 1e6,
    }


LEAD_STILL_S = 3.0  # inside the 5 s of stillness the turn procedure asks for; a report window, not a limit


def still_window_z(t_ns: np.ndarray, gyro_z: np.ndarray, lead: bool) -> tuple[float, float] | None:
    """Mean and std of gyro z over the first (lead) or last LEAD_STILL_S seconds of a recording.

    None unless the lead and tail windows are disjoint and hold at least 2 samples. A large std
    tells the reader the window was not still; nothing is judged here.
    """
    span_s = (t_ns[-1] - t_ns[0]) * 1e-9
    edge = (t_ns - t_ns[0]) * 1e-9 <= LEAD_STILL_S if lead else (t_ns[-1] - t_ns) * 1e-9 <= LEAD_STILL_S
    if span_s < 2.0 * LEAD_STILL_S or edge.sum() < 2:
        return None
    return float(gyro_z[edge].mean()), float(gyro_z[edge].std())


def check(imu: dict, health: list[dict], clouds: list[dict] | None, still: bool,
          end_ns: int | None = None) -> dict:
    """imu: t_ns, gyro (n x 3, rad/s), accel (n x 3, m/s^2). health: one dict per message.

    clouds: per scan t_ns, points, max_offset_ms, non_finite; None when points were not asked for.
    end_ns: host time the recording was stopped; with imu['last_recv_ns'] it shows a stream that
    stopped early, which gaps between samples cannot show.
    """
    fails: list[str] = []
    stale: list[str] = []  # judged with a TREO timeout: diagnostic only
    report: dict = {'imu': timing(imu['t_ns'], IMU_PERIOD_NS), 'failures': fails, 'diagnostic_failures': stale}
    temps = []
    for h in health:
        try:
            temps.append(float(h['core_temp_c']))
        except (KeyError, ValueError):
            pass  # an old driver, or the sensor has not answered yet ("unknown")
    report['core_temp_c'] = {'max': max(temps), 'last': temps[-1], 'samples': len(temps)} if temps else None
    if report['imu']['count'] < 2:
        fails.append('no IMU messages')
    else:
        gyro, accel = np.asarray(imu['gyro']), np.asarray(imu['accel'])
        norm = float(np.linalg.norm(accel.mean(axis=0)))
        report['imu'].update(
            gyro_mean_radps=gyro.mean(axis=0).tolist(), gyro_std_radps=gyro.std(axis=0).tolist(),
            # Net rotation about z: one quarter turn counter-clockwise from above reads +90.
            turned_z_deg=math.degrees(float(np.sum(
                gyro[1:, 2] * np.diff(np.asarray(imu['t_ns'], dtype=np.int64)) * 1e-9))),
            span_s=float(imu['t_ns'][-1] - imu['t_ns'][0]) * 1e-9,
            accel_mean_mps2=accel.mean(axis=0).tolist(), accel_std_mps2=accel.std(axis=0).tolist(),
            accel_norm_mps2=norm)
        # Gyro z bias from the still lead removes bias * span from the angle; the tail bias shows
        # whether it drifted during the run (the angle is untrusted if it did).
        t_i64 = np.asarray(imu['t_ns'], dtype=np.int64)
        lead_w, tail_w = still_window_z(t_i64, gyro[:, 2], True), still_window_z(t_i64, gyro[:, 2], False)
        report['imu'].update(
            bias_z_radps=lead_w[0] if lead_w else None, bias_window_std_radps=lead_w[1] if lead_w else None,
            bias_tail_z_radps=tail_w[0] if tail_w else None,
            turned_z_bias_corrected_deg=report['imu']['turned_z_deg']
            - math.degrees(lead_w[0] * report['imu']['span_s']) if lead_w else None)
        if not (np.isfinite(gyro).all() and np.isfinite(accel).all()):
            fails.append('non-finite IMU values')
        band = require_m15_param('accel_unit_band')[0]
        if still and not abs(norm - GAMMA_MPS2) <= band:  # NaN fails
            fails.append(f'accel norm at rest {norm:.3f} m/s^2 is outside {GAMMA_MPS2} +/- {band}')
    for name in ('not_increasing', 'missing'):
        if report['imu'][name]:
            fails.append(f'IMU {name}: {report["imu"][name]}')

    if end_ns is not None and imu.get('last_recv_ns') is not None:
        silent_s = (end_ns - imu['last_recv_ns']) * 1e-9
        if silent_s > require_m15_param('livox_stale_timeout')[0]:
            stale.append(f'IMU stopped {silent_s:.1f} s before the end of the recording')

    # Counters are cumulative since driver start: only what rises after PTP lock counts.
    locked = [i for i, h in enumerate(health) if h.get('ptp_locked') == 'true']
    if len(locked) < 2:  # one locked message gives no interval to judge the counters over
        fails.append('PTP never locked (or fewer than two locked health messages)')
    else:
        after = health[locked[0]:]
        errors = sorted({h.get('message', '?') for h in after if h.get('level') == DIAG_ERROR})
        if errors:
            fails.append(f'driver reported ERROR: {", ".join(errors)}')
        if after[-1].get('config_ready') == 'false':
            fails.append('driver never finished configuring the sensor')
        if any(h.get('ptp_locked') != 'true' for h in after):
            fails.append('PTP lock lost during the recording')
        absent = [k for k in FAULT_COUNTERS if k not in after[0] or k not in after[-1]]
        if absent:
            fails.append(f'health lacks counters: {", ".join(absent)}')
        report['driver_counters'] = {
            k: int(after[-1][k]) - int(after[0][k]) for k in FAULT_COUNTERS if k not in absent}
        if any(h.get('stale') == 'true' for h in after[1:]):
            stale.append('driver reported a stale stream')
        fails += [f'driver {k} rose by {v}' for k, v in report['driver_counters'].items() if v]

    if clouds is not None:
        if len(clouds) < 2:
            fails.append('no point clouds')
        else:
            report['points'] = timing([c['t_ns'] for c in clouds], SCAN_PERIOD_NS) | {
                'per_scan_min': min(c['points'] for c in clouds),
                'per_scan_max': max(c['points'] for c in clouds),
                'max_point_offset_ms': max(c['max_offset_ms'] for c in clouds),
                'non_finite_points': sum(c['non_finite'] for c in clouds)}
            for name in ('not_increasing', 'missing', 'non_finite_points'):
                if report['points'][name]:
                    fails.append(f'points {name}: {report["points"][name]}')
            fails += coverage(imu['t_ns'], [c['t_ns'] for c in clouds])
    return judge(report)


def coverage(imu_t_ns, cloud_t_ns) -> list[str]:
    """Scans must span the IMU stream; both are on the sensor clock.

    A scan is stamped at its start and published when complete, so up to two periods may be
    open at either end.
    """
    if len(imu_t_ns) == 0:
        return []
    ends = (('start', cloud_t_ns[0] - imu_t_ns[0]), ('end', imu_t_ns[-1] - cloud_t_ns[-1]))
    return [f'no point clouds for {gap * 1e-9:.1f} s at the {name} of the recording'
            for name, gap in ends if int(gap / SCAN_PERIOD_NS) > 2]


def judge(report: dict) -> dict:
    if report['failures']:
        report['verdict'] = 'FAIL'
    else:
        report['verdict'] = 'FAIL_DIAGNOSTIC' if report['diagnostic_failures'] else 'PASS'
    report['passed'] = report['verdict'] == 'PASS'
    return report


def cloud_summary(t_ns: int, width: int, point_step: int, data: bytes) -> dict:
    """PointCloud2 layout of livox_driver: x, y, z float32 at 0, t_ns uint32 at 24."""
    raw = np.frombuffer(data, dtype=np.uint8, count=width * point_step).reshape(width, point_step)
    xyz = raw[:, :12].copy().view('<f4')
    offset = raw[:, 24:28].copy().view('<u4')
    return {'t_ns': t_ns, 'points': width, 'non_finite': int((~np.isfinite(xyz).all(axis=1)).sum()),
            'max_offset_ms': float(offset.max()) / 1e6 if width else 0.0}


def read_bag(path: pathlib.Path) -> tuple[dict, list[dict], list[dict] | None]:
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    imu: dict = {'t_ns': [], 'gyro': [], 'accel': []}
    health: list[dict] = []
    clouds: list[dict] = []
    while reader.has_next():
        topic, raw, recv_ns = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if topic == '/livox/health':
            health.append(health_entry(msg))
            continue
        t_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if topic == '/livox/imu':
            w, a = msg.angular_velocity, msg.linear_acceleration
            imu['t_ns'].append(t_ns)
            imu['last_recv_ns'] = recv_ns
            imu['gyro'].append((w.x, w.y, w.z))
            imu['accel'].append((a.x, a.y, a.z))
        elif topic == '/livox/points':
            clouds.append(cloud_summary(t_ns, msg.width, msg.point_step, bytes(msg.data)))
    return imu, health, clouds if '/livox/points' in types else None


def record(out: pathlib.Path, seconds: float, points: bool) -> pathlib.Path:
    out = out.resolve()
    if out == REPO or REPO in out.parents:
        raise ValueError('record outside the repository: bags are never committed')
    out.mkdir(parents=True, exist_ok=False)
    print(f'free disk: {shutil.disk_usage(out).free / 1e9:.1f} GB'
          + (' (points are about 6 MB/s)' if points else ''))
    topics = ['/livox/imu', '/livox/health'] + (['/livox/points'] if points else [])
    bag = out / 'bag'
    env = {'FASTRTPS_DEFAULT_PROFILES_FILE': str(DDS_PROFILE), **os.environ}
    with open(out / 'record.log', 'w') as log:
        proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(bag), '--topics', *topics],
            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            end = time.monotonic() + seconds
            while time.monotonic() < end and proc.poll() is None:
                time.sleep(0.5)
            if proc.poll() is not None:
                raise RuntimeError(f'recorder stopped early, see {out / "record.log"}')
            meta = {'end_ns': time.time_ns(), 'points': points}
            (out / 'record.json').write_text(json.dumps(meta))
        finally:
            stop_recorder(proc)
    return bag


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('command', choices=['record', 'check'])
    parser.add_argument('path', type=pathlib.Path)
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--still', action='store_true', help='the sensor does not move: check |a|')
    parser.add_argument('--points', action='store_true', help='also record point clouds')
    args = parser.parse_args(argv)
    try:
        if args.command == 'record':
            if not args.seconds or not math.isfinite(args.seconds) or args.seconds <= 0:
                raise ValueError('record needs --seconds > 0')
            bag = record(args.path, args.seconds, args.points)
        else:
            bag = args.path
        meta_file = bag.parent / 'record.json'
        meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
        imu, health, clouds = read_bag(bag)
        if clouds is None and (args.points or meta.get('points')):
            clouds = []  # asked for and never seen: must not pass
        report = check(imu, health, clouds, still=args.still, end_ns=meta.get('end_ns'))
        log = bag.parent / 'record.log'
        lost = recorder_lost(log.read_text(errors='ignore')) if log.exists() else 0
        if lost:
            report['failures'].append(f'the recorder lost {lost} messages (see record.log)')
            judge(report)
    except (OSError, ValueError, RuntimeError) as err:
        print(f'ERROR: {err}', file=sys.stderr)
        return 2
    (bag.parent / 'report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
