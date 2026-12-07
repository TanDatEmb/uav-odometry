"""Golden and must-fail tests for odom_tools.timesync_check (N7, M13, M15)."""
import unittest

import numpy as np

from odom_tools.timesync_check import (
    check_ptp_offsets,
    check_tau_li,
    check_timesync_offsets,
    estimate_tau_li_s,
)


def _signal(t: np.ndarray) -> np.ndarray:
    return np.column_stack([
        0.9 * np.sin(2.1 * t) + 0.4 * np.cos(4.7 * t),
        0.7 * np.cos(1.8 * t + 0.3),
        0.5 * np.sin(3.3 * t),
    ])


class TimesyncCheckTest(unittest.TestCase):
    def test_golden_and_must_fail_ptp_and_px4_timesync(self):
        ptp_ok = check_ptp_offsets([0.01, -0.04, 0.08])
        self.assertTrue(ptp_ok['passed'], ptp_ok)
        self.assertEqual(ptp_ok['maturity'], 'DUYET')

        # Must-fail: exceeds t08_ptp_max (0.1 ms).
        ptp_bad = check_ptp_offsets([0.02, 0.25, -0.01])
        self.assertFalse(ptp_bad['passed'])

        ts_ok = check_timesync_offsets([0.5, 0.8, 1.1, 0.9])
        self.assertTrue(ts_ok['passed'], ts_ok)
        self.assertFalse(ts_ok['tsd_triggered'])

        # Must-fail: timesync exceeds t09_timesync_max (5.0 ms).
        ts_bad = check_timesync_offsets([1.0, 2.0, 6.2])
        self.assertFalse(ts_bad['passed'])

        # Must-fail: sudden jump > tsd_jump_enter (5.0 ms) even with small magnitude.
        ts_jump = check_timesync_offsets([-3.0, 3.0])
        self.assertFalse(ts_jump['passed'])
        self.assertTrue(ts_jump['tsd_triggered'])

    def test_golden_and_must_fail_tau_li_cross_correlation(self):
        t_gyro = np.arange(0.0, 10.0, 0.005)
        t_scan = np.arange(0.1, 9.9, 0.1)
        omega_gyro = _signal(t_gyro)

        for injected_ms in (0.0, 15.0, -12.5):
            tau_s = injected_ms * 1.0e-3
            omega_scan = _signal(t_scan + tau_s)
            est = estimate_tau_li_s(t_scan, omega_scan, t_gyro, omega_gyro)
            self.assertTrue(est['ok'], est)
            err_ms = abs(est['tau_li_ms'] - injected_ms)
            bound_ms = max(0.2, 0.10 * abs(injected_ms))
            self.assertLessEqual(err_ms, bound_ms, f'injected={injected_ms}, got={est}')

        diag_ok = check_tau_li(0.4)
        self.assertTrue(diag_ok['passed'])
        self.assertTrue(diag_ok['diagnostic_only'])
        self.assertEqual(diag_ok['maturity'], 'TREO')

        # Must-fail: tau_li > tau_li_max (1.0 ms).
        diag_bad = check_tau_li(5.0)
        self.assertFalse(diag_bad['passed'])
        self.assertEqual(diag_bad['maturity'], 'TREO')

        # Must-fail: stationary/unexcited signal rejected.
        flat = np.zeros_like(omega_gyro)
        flat_scan = np.zeros((len(t_scan), 3))
        unobs = estimate_tau_li_s(t_scan, flat_scan, t_gyro, flat)
        self.assertFalse(unobs['ok'])
        self.assertEqual(unobs['reason'], 'UNOBSERVABLE_SIGNAL')


if __name__ == '__main__':
    unittest.main()
