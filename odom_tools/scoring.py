"""Trajectory ATE/RPE/drift/NEES scoring with optional evo CLI cross-check (N7)."""
import argparse
import json
import pathlib
import re
import shutil
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from odom_tools import require_m15_param


def load_tum(path: pathlib.Path | str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Load TUM file -> (t, pos Nx3, quat Nx4 xyzw), rejecting NaNs, duplicates, or <2 poses."""
    rows = []
    for raw in pathlib.Path(path).read_text().splitlines():
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        vals = [float(tok) for tok in line.split()]
        if len(vals) != 8 or not np.all(np.isfinite(vals)):
            raise ValueError(f'Invalid TUM row: {raw!r}')
        rows.append(vals)
    if len(rows) < 2:
        raise ValueError(f'TUM trajectory requires >= 2 poses, got {len(rows)}')
    arr = np.asarray(rows, dtype=float)
    t, pos, quat = arr[:, 0], arr[:, 1:4], arr[:, 4:8]
    if not np.all(np.diff(t) > 0.0):
        raise ValueError('TUM timestamps must be strictly increasing')
    norms = np.linalg.norm(quat, axis=1, keepdims=True)
    if np.any(norms < 1.0e-9):
        raise ValueError('Degenerate zero-norm quaternion in TUM file')
    return t, pos, quat / norms


def associate_timestamps(
    t_ref: np.ndarray, t_est: np.ndarray, max_diff_s: float = 0.01
) -> tuple[np.ndarray, np.ndarray]:
    """Greedy unique nearest-timestamp matching within max_diff_s, sorted by reference order."""
    if max_diff_s < 0.0 or not np.isfinite(max_diff_s):
        raise ValueError('max_diff_s must be finite and non-negative')
    diffs = np.abs(t_ref[:, None] - t_est[None, :])
    candidates = np.argwhere(diffs <= max_diff_s)
    order = np.argsort(diffs[candidates[:, 0], candidates[:, 1]]) if len(candidates) else []
    used_r, used_e, pairs = set(), set(), []
    for idx in order:
        ir, ie = int(candidates[idx, 0]), int(candidates[idx, 1])
        if ir not in used_r and ie not in used_e:
            used_r.add(ir)
            used_e.add(ie)
            pairs.append((ir, ie))
    pairs.sort(key=lambda p: p[0])
    if len(pairs) < 2:
        raise ValueError(f'Insufficient matched timestamps ({len(pairs)} < 2)')
    return np.array([p[0] for p in pairs], dtype=int), np.array([p[1] for p in pairs], dtype=int)


def umeyama_se3(est_pos: np.ndarray, ref_pos: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute rigid SE(3) alignment (R, t) with det(R)=+1 minimizing ||R*est + t - ref||."""
    if est_pos.shape != ref_pos.shape or est_pos.ndim != 2 or est_pos.shape[1] != 3:
        raise ValueError('Positions must have matching (N, 3) shape')
    if len(est_pos) < 3:
        raise ValueError('SE(3) alignment requires >= 3 matched points')
    mu_e = np.mean(est_pos, axis=0)
    mu_r = np.mean(ref_pos, axis=0)
    cov = ((ref_pos - mu_r).T @ (est_pos - mu_e)) / float(len(est_pos))
    u_mat, _, vt_mat = np.linalg.svd(cov)
    sign = 1.0 if np.linalg.det(u_mat @ vt_mat) >= 0.0 else -1.0
    r_mat = u_mat @ np.diag([1.0, 1.0, sign]) @ vt_mat
    return r_mat, mu_r - (r_mat @ mu_e)


def _estimate_time_shift_s(t: np.ndarray, p_ref: np.ndarray, p_est: np.ndarray) -> float:
    """Estimate additive time shift tau (t_ref = t_est + tau) maximizing ||v_ref(t)|| vs ||v_est(t - tau)||."""
    if len(t) < 10 or (t[-1] - t[0]) <= 0.2:
        return 0.0
    dt_r = np.diff(t)
    v_ref = np.linalg.norm(np.diff(p_ref, axis=0), axis=1) / dt_r
    v_est = np.linalg.norm(np.diff(p_est, axis=0), axis=1) / dt_r
    t_mid = 0.5 * (t[:-1] + t[1:])
    grid = np.arange(t_mid[0] + 0.1, t_mid[-1] - 0.1, 0.001)
    if len(grid) < 20:
        return 0.0
    vr = np.interp(grid, t_mid, v_ref) - np.mean(v_ref)
    if np.std(vr) < 1.0e-4:
        return 0.0
    lags = np.arange(-0.1, 0.1005, 0.001)
    scores = np.array([
        float(np.corrcoef(vr, np.interp(grid - lag, t_mid, v_est) - np.mean(v_est))[0, 1])
        for lag in lags
    ])
    return float(lags[int(np.nanargmax(scores))])


def evaluate_trajectory(
    t_ref: np.ndarray, pos_ref: np.ndarray, q_ref: np.ndarray,
    t_est: np.ndarray, pos_est: np.ndarray, q_est: np.ndarray,
    *, align: bool = False, delta_steps: int = 1, max_diff_s: float = 0.01,
) -> dict:
    """Compute ATE, RPE, drift %, and time-shift diagnostics on two trajectories."""
    ir, ie = associate_timestamps(t_ref, t_est, max_diff_s=max_diff_s)
    if delta_steps < 1 or len(ir) <= delta_steps:
        raise ValueError(f'Need matched_count > delta_steps ({len(ir)} <= {delta_steps})')
    tm, pr, pe = t_ref[ir], pos_ref[ir], pos_est[ie]
    rot_r, rot_e = Rotation.from_quat(q_ref[ir]), Rotation.from_quat(q_est[ie])
    if align:
        r_al, t_al = umeyama_se3(pe, pr)
        pe = (pe @ r_al.T) + t_al
        rot_e = Rotation.from_matrix(r_al) * rot_e

    t_err = np.linalg.norm(pe - pr, axis=1)
    r_err_deg = np.rad2deg((rot_r.inv() * rot_e).magnitude())
    dp_r = rot_r[:-delta_steps].inv().apply(pr[delta_steps:] - pr[:-delta_steps])
    dp_e = rot_e[:-delta_steps].inv().apply(pe[delta_steps:] - pe[:-delta_steps])
    dr_r = rot_r[:-delta_steps].inv() * rot_r[delta_steps:]
    dr_e = rot_e[:-delta_steps].inv() * rot_e[delta_steps:]
    rpe_t = np.linalg.norm(dp_e - dp_r, axis=1)
    rpe_r_deg = np.rad2deg((dr_r.inv() * dr_e).magnitude())
    path_len = float(np.sum(np.linalg.norm(np.diff(pr, axis=0), axis=1)))
    end_err = float(t_err[-1])
    return {
        'matched_count': int(len(ir)),
        'ate_trans_rmse_m': float(np.sqrt(np.mean(t_err ** 2))),
        'ate_trans_mean_m': float(np.mean(t_err)),
        'ate_trans_max_m': float(np.max(t_err)),
        'ate_trans_p95_m': float(np.percentile(t_err, 95.0)),
        'ate_rot_rmse_deg': float(np.sqrt(np.mean(r_err_deg ** 2))),
        'ate_rot_max_deg': float(np.max(r_err_deg)),
        'rpe_trans_rmse_m': float(np.sqrt(np.mean(rpe_t ** 2))),
        'rpe_rot_rmse_deg': float(np.sqrt(np.mean(rpe_r_deg ** 2))),
        'path_length_m': path_len,
        'end_err_m': end_err,
        'drift_pct': float(100.0 * end_err / path_len) if path_len > 1.0e-9 else float('inf'),
        'time_offset_est_s': _estimate_time_shift_s(tm, pr, pe),
    }


def compute_nees(
    errors: np.ndarray, covs: np.ndarray, quantile: float | None = None,
    params_path: pathlib.Path | str | None = None,
) -> dict:
    """Compute Normalized Estimation Error Squared and chi2 consistency band (M15 chi2_quantile)."""
    e = np.asarray(errors, dtype=float)
    p = np.asarray(covs, dtype=float)
    if e.ndim != 2 or p.ndim != 3 or p.shape != (e.shape[0], e.shape[1], e.shape[1]) or e.shape[0] < 1:
        raise ValueError(f'Incompatible shapes errors={e.shape}, covs={p.shape}')
    if not (np.all(np.isfinite(e)) and np.all(np.isfinite(p))):
        raise ValueError('Non-finite values in NEES inputs')
    q_val = require_m15_param('chi2_quantile', params_path)[0] if quantile is None else float(quantile)
    if not 0.0 < q_val < 1.0:
        raise ValueError(f'chi2_quantile out of (0,1): {q_val}')
    vals = np.empty(e.shape[0], dtype=float)
    for i in range(e.shape[0]):
        if not np.allclose(p[i], p[i].T, atol=1.0e-9):
            raise ValueError(f'Covariance matrix {i} is not symmetric')
        chol = np.linalg.cholesky(p[i])
        y = np.linalg.solve(chol, e[i])
        vals[i] = float(y @ y)
    n, dim = e.shape
    alpha = 1.0 - q_val
    ci_lo = float(chi2.ppf(alpha / 2.0, n * dim) / n)
    ci_hi = float(chi2.ppf(1.0 - (alpha / 2.0), n * dim) / n)
    mean_n = float(np.mean(vals))
    return {'mean_nees': mean_n, 'ci_low': ci_lo, 'ci_high': ci_hi, 'consistent': ci_lo <= mean_n <= ci_hi}


def score_verdict(metrics: dict, limits: dict) -> dict:
    """Evaluate scoring metrics against caller-supplied limits (fail-closed on missing/NaN)."""
    failures = []
    checks = (('max_ate_trans_rmse_m', 'ate_trans_rmse_m'), ('max_ate_rot_rmse_deg', 'ate_rot_rmse_deg'),
              ('max_rpe_trans_rmse_m', 'rpe_trans_rmse_m'), ('max_rpe_rot_rmse_deg', 'rpe_rot_rmse_deg'),
              ('max_drift_pct', 'drift_pct'))
    for lim_k, met_k in checks:
        if lim_k in limits:
            val = metrics.get(met_k)
            if val is None or not np.isfinite(val) or val > limits[lim_k]:
                failures.append(f'{met_k}={val} > {limits[lim_k]}')
    if limits.get('require_nees_consistent') and metrics.get('nees_consistent') is not True:
        failures.append(f'nees_consistent={metrics.get("nees_consistent")}')
    return {'passed': len(failures) == 0, 'failures': failures}


def crosscheck_evo(
    ref_tum: pathlib.Path | str, est_tum: pathlib.Path | str, *, align: bool = False, max_diff_s: float = 0.01
) -> dict:
    """Cross-check ATE RMSE against external `evo_ape` binary when installed."""
    exe = shutil.which('evo_ape')
    if exe is None:
        return {'available': False}
    cmd = [exe, 'tum', str(ref_tum), str(est_tum), '--t_max_diff', str(max_diff_s)]
    if align:
        cmd.append('-a')
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f'evo_ape failed: {res.stderr or res.stdout}')
    match = re.search(r'\brmse\s+([0-9eE.+_-]+)', res.stdout)
    if not match:
        raise RuntimeError(f'Could not parse evo_ape RMSE from:\n{res.stdout}')
    evo_rmse = float(match.group(1))
    tr, pr, qr = load_tum(ref_tum)
    te, pe, qe = load_tum(est_tum)
    ours_rmse = evaluate_trajectory(tr, pr, qr, te, pe, qe, align=align, max_diff_s=max_diff_s)['ate_trans_rmse_m']
    diff = abs(evo_rmse - ours_rmse)
    return {'available': True, 'evo_rmse_m': evo_rmse, 'ours_rmse_m': ours_rmse, 'abs_diff_m': diff, 'within_1mm': diff <= 1.0e-3}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ref', required=True, type=pathlib.Path)
    ap.add_argument('--est', required=True, type=pathlib.Path)
    ap.add_argument('--align', action='store_true')
    ap.add_argument('--evo-crosscheck', action='store_true')
    args = ap.parse_args(argv)
    tr, pr, qr = load_tum(args.ref)
    te, pe, qe = load_tum(args.est)
    out = evaluate_trajectory(tr, pr, qr, te, pe, qe, align=args.align)
    if args.evo_crosscheck:
        out['evo_crosscheck'] = crosscheck_evo(args.ref, args.est, align=args.align)
    print(json.dumps(out, indent=2, sort_keys=True))
    return 0


if __name__ == '__main__':
    sys.exit(main())
