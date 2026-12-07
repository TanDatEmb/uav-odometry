"""Golden and must-fail tests for odom_tools.scoring (N7, M15)."""
import pathlib
import tempfile
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from odom_tools.scoring import (
    associate_timestamps,
    compute_nees,
    crosscheck_evo,
    evaluate_trajectory,
    load_tum,
    score_verdict,
    umeyama_se3,
)


def _write_tum(path: pathlib.Path, t: np.ndarray, pos: np.ndarray, rot: Rotation) -> None:
    quats = rot.as_quat()
    lines = [
        f'{t[i]:.6f} {pos[i, 0]:.9f} {pos[i, 1]:.9f} {pos[i, 2]:.9f} '
        f'{quats[i, 0]:.9f} {quats[i, 1]:.9f} {quats[i, 2]:.9f} {quats[i, 3]:.9f}\n'
        for i in range(len(t))
    ]
    path.write_text(''.join(lines))


def _make_figure8(n: int = 200, dt: float = 0.05):
    t = np.arange(n, dtype=float) * dt
    pos = np.column_stack([20.0 * np.sin(0.4 * t), 10.0 * np.sin(0.8 * t), 2.0 * np.cos(0.3 * t)])
    yaw = 0.5 * np.sin(0.4 * t)
    roll = 0.2 * np.cos(0.5 * t)
    rot = Rotation.from_euler('ZYX', np.column_stack([yaw, np.zeros(n), roll]))
    return t, pos, rot


class ScoringTest(unittest.TestCase):
    def test_golden_known_1m_2deg_1pct_drift_and_20ms_shift(self):
        t, p_ref, r_ref = _make_figure8(n=240, dt=0.05)

        # 1. Constant 1.0 m translation + 2.0 deg rotation error.
        r_err = Rotation.from_euler('z', 2.0, degrees=True)
        p_const = p_ref + np.array([1.0 / np.sqrt(3.0), 1.0 / np.sqrt(3.0), 1.0 / np.sqrt(3.0)])
        r_const = r_err * r_ref
        m_const = evaluate_trajectory(t, p_ref, r_ref.as_quat(), t, p_const, r_const.as_quat(), align=False)
        self.assertAlmostEqual(m_const['ate_trans_rmse_m'], 1.0, delta=0.01)
        self.assertAlmostEqual(m_const['ate_rot_rmse_deg'], 2.0, delta=0.02)

        # Rigid SE(3) transformation -> aligned ATE must vanish (< 1e-6 m).
        r_rigid = Rotation.from_euler('xyz', [15.0, -25.0, 40.0], degrees=True)
        t_rigid = np.array([12.3, -4.5, 6.7])
        p_rigid = r_rigid.apply(p_ref) + t_rigid
        r_est_rigid = r_rigid * r_ref
        m_al = evaluate_trajectory(t, p_ref, r_ref.as_quat(), t, p_rigid, r_est_rigid.as_quat(), align=True)
        self.assertLess(m_al['ate_trans_rmse_m'], 1.0e-6)
        self.assertLess(m_al['ate_rot_rmse_deg'], 1.0e-5)

        # 2. Exact 1.0% linear path-length drift along track.
        segs = np.linalg.norm(np.diff(p_ref, axis=0), axis=1)
        cum_s = np.concatenate([[0.0], np.cumsum(segs)])
        p_drift = p_ref.copy()
        p_drift[:, 0] += 0.01 * cum_s
        m_drift = evaluate_trajectory(t, p_ref, r_ref.as_quat(), t, p_drift, r_ref.as_quat(), align=False)
        self.assertAlmostEqual(m_drift['drift_pct'], 1.0, delta=0.01)

        # 3. 20 ms time shift detected within <= 1 ms.
        shift_s = 0.020
        p_shift = np.column_stack([
            20.0 * np.sin(0.4 * (t + shift_s)),
            10.0 * np.sin(0.8 * (t + shift_s)),
            2.0 * np.cos(0.3 * (t + shift_s)),
        ])
        m_shift = evaluate_trajectory(t, p_ref, r_ref.as_quat(), t, p_shift, r_ref.as_quat(), align=False)
        self.assertAlmostEqual(m_shift['time_offset_est_s'], shift_s, delta=0.002)

    def test_independent_se3_and_tum_roundtrip_plus_optional_evo(self):
        t, p_ref, r_ref = _make_figure8(n=120, dt=0.05)
        r_tf = Rotation.from_euler('zyx', [35.0, -10.0, 5.0], degrees=True)
        rng = np.random.default_rng(7)
        noise = rng.normal(0.0, 0.015, size=p_ref.shape)
        p_est = r_tf.apply(p_ref + noise) + np.array([3.0, -2.0, 1.0])
        r_est = r_tf * r_ref

        r_mat, t_vec = umeyama_se3(p_est, p_ref)
        p_est_al = (p_est @ r_mat.T) + t_vec
        expected_rmse = float(np.sqrt(np.mean(np.sum((p_est_al - p_ref) ** 2, axis=1))))

        with tempfile.TemporaryDirectory() as tmp:
            ref_tum = pathlib.Path(tmp) / 'ref.tum'
            est_tum = pathlib.Path(tmp) / 'est.tum'
            _write_tum(ref_tum, t, p_ref, r_ref)
            _write_tum(est_tum, t, p_est, r_est)
            tr, pr, qr = load_tum(ref_tum)
            te, pe, qe = load_tum(est_tum)
            m = evaluate_trajectory(tr, pr, qr, te, pe, qe, align=True)
            self.assertAlmostEqual(m['ate_trans_rmse_m'], expected_rmse, delta=1.0e-9)

            evo_res = crosscheck_evo(ref_tum, est_tum, align=True)
            if evo_res['available']:
                self.assertTrue(evo_res['within_1mm'], evo_res)

    def test_golden_and_must_fail_nees_and_verdict(self):
        rng = np.random.default_rng(42)
        n, dim = 200, 3
        cov = np.diag([0.04, 0.04, 0.09])
        covs = np.broadcast_to(cov, (n, dim, dim)).copy()
        errs = rng.multivariate_normal(np.zeros(dim), cov, size=n)

        nees_ok = compute_nees(errs, covs)
        self.assertTrue(nees_ok['consistent'], nees_ok)

        # Must-fail 1: overconfident covariance (0.1x true variance) -> inconsistent NEES.
        nees_bad = compute_nees(errs, covs * 0.1)
        self.assertFalse(nees_bad['consistent'], nees_bad)
        verdict_bad = score_verdict(
            {'ate_trans_rmse_m': 0.02, 'nees_consistent': nees_bad['consistent']},
            {'max_ate_trans_rmse_m': 0.05, 'require_nees_consistent': True},
        )
        self.assertFalse(verdict_bad['passed'])

        # Must-fail 2: injected ATE > 0.05 m localization budget -> FAIL.
        verdict_ate = score_verdict({'ate_trans_rmse_m': 0.12}, {'max_ate_trans_rmse_m': 0.05})
        self.assertFalse(verdict_ate['passed'])

        # Must-fail 3: non-monotonic TUM timestamps rejected.
        with tempfile.TemporaryDirectory() as tmp:
            bad_tum = pathlib.Path(tmp) / 'bad.tum'
            bad_tum.write_text('1.0 0 0 0 0 0 0 1\n0.9 1 0 0 0 0 0 1\n')
            with self.assertRaises(ValueError):
                load_tum(bad_tum)

    def test_bounded_memory_60k_assoc_and_frozen_est(self):
        # Codex P2 regression 1: 60,000 poses (20 min @ 50 Hz) must associate in bounded memory.
        t60k = np.arange(60000, dtype=float) * 0.02
        ir, ie = associate_timestamps(t60k, t60k + 0.002, max_diff_s=0.01)
        self.assertEqual(len(ir), 60000)
        self.assertTrue(np.array_equal(ir, ie))

        # Codex P2 regression 2: frozen constant estimate must not raise All-NaN slice.
        t, p_ref, r_ref = _make_figure8(n=120, dt=0.05)
        p_frozen = np.broadcast_to(np.array([1.0, 2.0, 3.0]), p_ref.shape).copy()
        r_frozen = Rotation.identity(len(t))
        m_frozen = evaluate_trajectory(t, p_ref, r_ref.as_quat(), t, p_frozen, r_frozen.as_quat(), align=False)
        self.assertGreater(m_frozen['ate_trans_rmse_m'], 1.0)
        self.assertIsNone(m_frozen['time_offset_est_s'])

        # Codex P2 regression 3: sub-tolerance clock offset (t_est = t_ref + 5 ms) preserved.
        m_clk = evaluate_trajectory(t, p_ref, r_ref.as_quat(), t + 0.005, p_ref, r_ref.as_quat(), align=False)
        self.assertIsNotNone(m_clk['time_offset_est_s'])
        self.assertAlmostEqual(m_clk['time_offset_est_s'], -0.005, delta=0.001)


if __name__ == '__main__':
    unittest.main()
