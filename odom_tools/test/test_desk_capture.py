"""Golden and must-fail tests for the desk-capture checks, on synthetic data (WP-M0-14)."""
import pathlib
import struct
import subprocess
import sys
import time
import types
import unittest

import numpy as np

from odom_tools.desk_capture import (
    FAULT_COUNTERS, REPO, check, cloud_summary, health_entry, record, recorder_lost, stop_recorder)

N = 400


def imu(t_ns=None, accel_z=9.81):
    t = np.arange(N) * 5_000_000 if t_ns is None else t_ns
    return {'t_ns': t, 'gyro': np.zeros((len(t), 3)), 'accel': np.tile((0.0, 0.0, accel_z), (len(t), 1))}


def health(**last):
    base = {'ptp_locked': 'true', 'stale': 'false', **{k: '3' for k in FAULT_COUNTERS}}
    return [{'ptp_locked': 'false', 'dropped_non_ptp': '1'}, base, {**base, **last}]


def clouds(n=20):
    return [{'t_ns': i * 100_000_000, 'points': 20000, 'max_offset_ms': 99.0, 'non_finite': 0}
            for i in range(n)]


class DeskCaptureTest(unittest.TestCase):
    def test_golden_and_counters_before_ptp_lock_are_ignored(self):
        report = check(imu(), health(), clouds(), still=True)
        self.assertEqual(report['failures'], [])
        self.assertAlmostEqual(report['imu']['rate_hz'], 200.0)
        self.assertAlmostEqual(report['points']['rate_hz'], 10.0)

    def test_must_fail_each_structural_fault(self):
        t = np.arange(N) * 5_000_000
        back = t.copy()
        back[100] = back[99]
        nan = imu()
        nan['gyro'][3, 0] = np.nan
        dropped_scan = clouds()
        del dropped_scan[4]
        for name, args, text in (
            ('lost IMU sample', (imu(np.delete(t, 100)), health(), None), 'IMU missing: 1'),
            ('every other sample pair lost', (imu(np.cumsum([5_000_000, 10_000_000] * 200)), health(), None),
             'IMU missing: 200'),
            ('time stands still', (imu(back), health(), None), 'IMU not_increasing'),
            ('no IMU', (imu(t[:0]), health(), None), 'no IMU messages'),
            ('NaN gyro', (nan, health(), None), 'non-finite'),
            ('driver drops packets', (imu(), health(udp_breaks='4'), None), 'udp_breaks rose by 1'),
            ('one locked message', (imu(), health()[:2], None), 'fewer than two'),
            ('counter missing', (imu(), [{'ptp_locked': 'true'}] * 2, None), 'health lacks'),
            ('clouds stop half way', (imu(), health(), clouds(8)), 'at the end'),
            ('clouds start late', (imu(), health(), clouds()[10:]), 'at the start'),
            ('driver ERROR', (imu(), health(level=2, message='config_failed'), None), 'config_failed'),
            ('never configured', (imu(), health(config_ready='false'), None), 'finished configuring'),
            ('never locked', (imu(), [{'ptp_locked': 'false'}], None), 'PTP never locked'),
            ('lock lost', (imu(), health() + [{**health()[-1], 'ptp_locked': 'false'}], None), 'PTP lock lost'),
            ('accel still in g', (imu(accel_z=1.0), health(), None), 'accel norm at rest'),
            ('lost scan', (imu(), health(), dropped_scan), 'points missing: 1'),
            ('no scans', (imu(), health(), []), 'no point clouds'),
        ):
            with self.subTest(case=name):
                failures = check(*args, still=True)['failures']
                self.assertTrue(any(text in f for f in failures), failures)

    def test_must_fail_stream_stopping_early(self):
        stream = {**imu(), 'last_recv_ns': 10_000_000_000}
        self.assertEqual(check(stream, health(), None, False, end_ns=10_100_000_000)['verdict'], 'PASS')
        for report in (check(stream, health(), None, False, end_ns=15_000_000_000),
                       check(imu(), health(stale='true'), None, False)):
            # The timeout is TREO: never a structural failure, never a pass.
            self.assertEqual((report['verdict'], report['failures'], report['passed']),
                             ('FAIL_DIAGNOSTIC', [], False))

    def test_net_turn_has_the_sign_of_gyro_z(self):
        turn = imu()
        turn['gyro'][:, 2] = np.pi / 2 / ((N - 1) * 0.005)
        self.assertAlmostEqual(check(turn, health(), None, False)['imu']['turned_z_deg'], 90.0, 6)

    def test_accel_norm_is_not_judged_while_moving(self):
        self.assertTrue(check(imu(accel_z=12.0), health(), None, still=False)['passed'])

    def test_cloud_summary_reads_the_driver_layout(self):
        data = b''.join(
            struct.pack('<6fI4B', x, 0.0, 0.0, 1.0, 0.0, 0.0, t, 0, 0, 0, 0)
            for x, t in ((1.0, 0), (float('nan'), 50_000_000)))
        got = cloud_summary(7, 2, 32, data)
        self.assertEqual((got['points'], got['non_finite'], got['max_offset_ms']), (2, 1, 50.0))

    def test_core_temperature_is_reported_and_unknown_is_ignored(self):
        hs = health(core_temp_c='41.5')
        hs[1]['core_temp_c'] = '47.25'
        hs.append({**hs[1], 'core_temp_c': 'unknown'})
        got = check(imu(), hs, None, still=True)['core_temp_c']
        self.assertEqual(got, {'max': 47.25, 'last': 41.5, 'samples': 2})
        self.assertIsNone(check(imu(), health(), None, still=True)['core_temp_c'])

    def test_health_entry_keeps_level_and_reason(self):
        status = types.SimpleNamespace(
            level=b'\x02', message='sdk_error', values=[types.SimpleNamespace(key='k', value='v')])
        got = health_entry(types.SimpleNamespace(status=[status]))
        self.assertEqual(got, {'k': 'v', 'level': 2, 'message': 'sdk_error'})

    def test_must_fail_recorder_that_ignores_sigint_is_killed(self):
        code = 'import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); time.sleep(60)'
        proc = subprocess.Popen([sys.executable, '-c', code], start_new_session=True)
        time.sleep(0.5)
        with self.assertRaises(RuntimeError):
            stop_recorder(proc, timeout_s=0.5)
        self.assertIsNotNone(proc.poll())

    def test_recorder_losses_are_counted(self):
        self.assertEqual(recorder_lost('Recording stopped'), 0)
        line = '[WARN] [rosbag2_recorder]: Number of messages lost on the transport layer: 137'
        self.assertEqual(recorder_lost(line), 137)

    def test_must_fail_record_inside_the_repository(self):
        with self.assertRaises(ValueError):
            record(pathlib.Path(REPO) / 'datasets' / 'x', 1.0, False)


if __name__ == '__main__':
    unittest.main()
