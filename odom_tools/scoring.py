"""Trajectory ATE/RPE/drift/NEES scoring with optional evo CLI cross-check (N7)."""
import argparse, json, pathlib, re, shutil, subprocess, sys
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


def associate_timestamps(t_ref: np.ndarray, t_est: np.ndarray, max_diff_s: float = 0.01) -> tuple[np.ndarray, np.ndarray]:
    """Bounded-memory unique nearest-timestamp matching within max_diff_s (sorted O(N log N))."""
    if max_diff_s < 0.0 or not np.isfinite(max_diff_s):
        raise ValueError('max_diff_s must be finite and non-negative')
    if (len(t_ref) >= 2 and not np.all(np.diff(t_ref) > 0.0)) or (len(t_est) >= 2 and not np.all(np.diff(t_est) > 0.0)):
        raise ValueError('t_ref and t_est must be strictly increasing')
    lo = np.searchsorted(t_est, t_ref - max_diff_s, side='left')
    hi = np.searchsorted(t_est, t_ref + max_diff_s, side='right')
    cands = sorted((abs(float(t_ref[ir] - t_est[ie])), ir, ie) for ir in range(len(t_ref)) for ie in range(int(lo[ir]), int(hi[ir])))
    used_r, used_e, pairs = set(), set(), []
    for _, ir, ie in cands:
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
    if est_pos.shape != ref_pos.shape or est_pos.ndim != 2 or est_pos.shape[1] != 3 or len(est_pos) < 3:
        raise ValueError('SE(3) alignment requires matching (N>=3, 3) shapes')
    mu_e, mu_r = np.mean(est_pos, axis=0), np.mean(ref_pos, axis=0)
    u_mat, _, vt_mat = np.linalg.svd(((ref_pos - mu_r).T @ (est_pos - mu_e)) / float(len(est_pos)))
    sign = 1.0 if np.linalg.det(u_mat @ vt_mat) >= 0.0 else -1.0
    r_mat = u_mat @ np.diag([1.0, 1.0, sign]) @ vt_mat
    return r_mat, mu_r - (r_mat @ mu_e)


def _estimate_time_shift_s(
    t_ref: np.ndarray, p_ref: np.ndarray, t_est: np.ndarray, p_est: np.ndarray
) -> float | None:
    """Estimate additive shift tau (t_ref = t_est + tau) preserving both timestamp axes."""
    if len(t_ref) < 10 or len(t_est) < 10:
        return None
    v_ref = np.linalg.norm(np.diff(p_ref, axis=0), axis=1) / np.diff(t_ref)
    v_est = np.linalg.norm(np.diff(p_est, axis=0), axis=1) / np.diff(t_est)
    if np.std(v_ref) < 1.0e-6 or np.std(v_est) < 1.0e-6:
        return None
    t_mr, t_me = 0.5 * (t_ref[:-1] + t_ref[1:]), 0.5 * (t_est[:-1] + t_est[1:])
    t0, t1 = max(float(t_mr[0]), float(t_me[0]) + 0.1), min(float(t_mr[-1]), float(t_me[-1]) - 0.1)
    if t1 - t0 < 0.02:
        return None
    grid = np.arange(t0, t1, 0.001)
    vr = np.interp(grid, t_mr, v_ref)
    vr = vr - np.mean(vr)
    std_r = float(np.std(vr))
    if std_r < 1.0e-6:
        return None
    lags = np.arange(-0.1, 0.1005, 0.001)
    scores = np.full(len(lags), np.nan, dtype=float)
    for idx, lag in enumerate(lags):
        ve = np.interp(grid - lag, t_me, v_est)
        ve = ve - np.mean(ve)
        std_e = float(np.std(ve))
        if std_e >= 1.0e-6:
            scores[idx] = float(np.dot(vr, ve) / (float(len(grid)) * std_r * std_e))
    if not np.any(np.isfinite(scores)):
        return None
    k = int(np.nanargmax(scores))
    tau = float(lags[k])
    if 0 < k < len(lags) - 1 and np.all(np.isfinite(scores[k - 1:k + 2])):
        denom = scores[k - 1] - (2.0 * scores[k]) + scores[k + 1]
        if denom < -1.0e-12:
            tau += 0.5 * (scores[k - 1] - scores[k + 1]) / denom * 0.001
    return tau


def evaluate_trajectory(
    t_ref: np.ndarray, pos_ref: np.ndarray, q_ref: np.ndarray,
    t_est: np.ndarray, pos_est: np.ndarray, q_est: np.ndarray,
    *, align: bool = False, delta_steps: int = 1, max_diff_s: float = 0.01,
) -> dict:
    """Compute ATE, RPE, drift %, and time-shift diagnostics on two trajectories."""
    ir, ie = associate_timestamps(t_ref, t_est, max_diff_s=max_diff_s)
    if delta_steps < 1 or len(ir) <= delta_steps:
        raise ValueError(f'Need matched_count > delta_steps ({len(ir)} <= {delta_steps})')
    tm_r, tm_e, pr, pe = t_ref[ir], t_est[ie], pos_ref[ir], pos_est[ie]
    rot_r, rot_e = Rotation.from_quat(q_ref[ir]), Rotation.from_quat(q_est[ie])
    if align:
        r_al, t_al = umeyama_se3(pe, pr)
        pe, rot_e = (pe @ r_al.T) + t_al, Rotation.from_matrix(r_al) * rot_e
    t_err = np.linalg.norm(pe - pr, axis=1)
    r_err_deg = np.rad2deg((rot_r.inv() * rot_e).magnitude())
    dp_r = rot_r[:-delta_steps].inv().apply(pr[delta_steps:] - pr[:-delta_steps])
    dp_e = rot_e[:-delta_steps].inv().apply(pe[delta_steps:] - pe[:-delta_steps])
    rpe_t = np.linalg.norm(dp_e - dp_r, axis=1)
    rpe_r_deg = np.rad2deg(((rot_r[:-delta_steps].inv() * rot_r[delta_steps:]).inv() * (rot_e[:-delta_steps].inv() * rot_e[delta_steps:])).magnitude())
    path_len = float(np.sum(np.linalg.norm(np.diff(pr, axis=0), axis=1)))
    end_err = float(t_err[-1])
    return {
        'matched_count': int(len(ir)), 'ate_trans_rmse_m': float(np.sqrt(np.mean(t_err ** 2))),
        'ate_trans_mean_m': float(np.mean(t_err)), 'ate_trans_max_m': float(np.max(t_err)),
        'ate_trans_p95_m': float(np.percentile(t_err, 95.0)), 'ate_rot_rmse_deg': float(np.sqrt(np.mean(r_err_deg ** 2))),
        'ate_rot_max_deg': float(np.max(r_err_deg)), 'rpe_trans_rmse_m': float(np.sqrt(np.mean(rpe_t ** 2))),
        'rpe_rot_rmse_deg': float(np.sqrt(np.mean(rpe_r_deg ** 2))), 'path_length_m': path_len,
        'end_err_m': end_err, 'drift_pct': float(100.0 * end_err / path_len) if path_len > 1.0e-9 else float('inf'),
        'time_offset_est_s': _estimate_time_shift_s(tm_r, pr, tm_e, pe),
    }


def compute_nees(
    errors: np.ndarray, covs: np.ndarray, quantile: float | None = None, params_path: pathlib.Path | str | None = None,
) -> dict:
    """Compute Normalized Estimation Error Squared and chi2 consistency band (M15 chi2_quantile)."""
    e, p = np.asarray(errors, dtype=float), np.asarray(covs, dtype=float)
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
        y = np.linalg.solve(np.linalg.cholesky(p[i]), e[i])
        vals[i] = float(y @ y)
    n, dim = e.shape
    alpha = 1.0 - q_val
    ci_lo, ci_hi = float(chi2.ppf(alpha / 2.0, n * dim) / n), float(chi2.ppf(1.0 - (alpha / 2.0), n * dim) / n)
    mean_n = float(np.mean(vals))
    return {'mean_nees': mean_n, 'ci_low': ci_lo, 'ci_high': ci_hi, 'consistent': ci_lo <= mean_n <= ci_hi}


def score_verdict(metrics: dict, limits: dict) -> dict:
    """Evaluate scoring metrics against caller-supplied limits (fail-closed on missing/NaN)."""
    failures = []
    for lim_k, met_k in (('max_ate_trans_rmse_m', 'ate_trans_rmse_m'), ('max_ate_rot_rmse_deg', 'ate_rot_rmse_deg'),
                         ('max_rpe_trans_rmse_m', 'rpe_trans_rmse_m'), ('max_rpe_rot_rmse_deg', 'rpe_rot_rmse_deg'),
                         ('max_drift_pct', 'drift_pct')):
        if lim_k in limits:
            val = metrics.get(met_k)
            if val is None or not np.isfinite(val) or val > limits[lim_k]:
                failures.append(f'{met_k}={val} > {limits[lim_k]}')
    if limits.get('require_nees_consistent') and metrics.get('nees_consistent') is not True:
        failures.append(f'nees_consistent={metrics.get("nees_consistent")}')
    return {'passed': len(failures) == 0, 'failures': failures}


def crosscheck_evo(ref_tum: pathlib.Path | str, est_tum: pathlib.Path | str, *, align: bool = False, max_diff_s: float = 0.01) -> dict:
    """Cross-check ATE RMSE against external `evo_ape` binary when installed."""
    exe = shutil.which('evo_ape')
    if exe is None:
        return {'available': False}
    cmd = [exe, 'tum', str(ref_tum), str(est_tum), '--t_max_diff', str(max_diff_s)] + (['-a'] if align else [])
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
    out = evaluate_trajectory(*load_tum(args.ref), *load_tum(args.est), align=args.align)
    if args.evo_crosscheck:
        out['evo_crosscheck'] = crosscheck_evo(args.ref, args.est, align=args.align)
    print(json.dumps(out, indent=2, sort_keys=True))
    return 0


if __name__ == '__main__':
    sys.exit(main())
