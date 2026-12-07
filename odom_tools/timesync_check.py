"""PTP, PX4 timesync/TSD, and LiDAR-IMU delay cross-correlation checks (M13, M15, N7)."""
import argparse, json, pathlib, sys
import numpy as np
from odom_tools import require_m15_param


def _scalar_rate_series(t: np.ndarray, omega: np.ndarray, name: str) -> tuple[np.ndarray, np.ndarray]:
    ts, w = np.asarray(t, dtype=float), np.asarray(omega, dtype=float)
    if ts.ndim != 1 or len(ts) < 5 or not np.all(np.isfinite(ts)) or not np.all(np.diff(ts) > 0.0):
        raise ValueError(f'{name}: timestamps must be finite, strictly increasing, length >= 5')
    if w.ndim == 2:
        if w.shape != (len(ts), 3):
            raise ValueError(f'{name}: expected (N, 3) vector rates, got {w.shape}')
        w = np.linalg.norm(w, axis=1)
    elif w.shape != (len(ts),):
        raise ValueError(f'{name}: expected (N,) or (N, 3), got {w.shape}')
    if not np.all(np.isfinite(w)):
        raise ValueError(f'{name}: non-finite rate samples')
    return ts, w


def estimate_tau_li_s(
    t_scan: np.ndarray, omega_scan: np.ndarray, t_gyro: np.ndarray, omega_gyro: np.ndarray,
    *, max_lag_s: float = 0.05, grid_dt_s: float = 0.001, params_path: pathlib.Path | str | None = None,
) -> dict:
    """Estimate LiDAR-IMU delay argmax_tau corr(omega_scan(t), omega_gyro(t + tau)) (M13)."""
    if max_lag_s <= 0.0 or grid_dt_s <= 0.0:
        raise ValueError('max_lag_s and grid_dt_s must be positive')
    corr_min, corr_status = require_m15_param('tau_li_corr_min', params_path)
    ts, ws = _scalar_rate_series(t_scan, omega_scan, 'scan')
    tg, wg = _scalar_rate_series(t_gyro, omega_gyro, 'gyro')
    t0, t1 = max(float(ts[0]), float(tg[0]) + max_lag_s), min(float(ts[-1]), float(tg[-1]) - max_lag_s)
    if t1 - t0 < 10.0 * grid_dt_s:
        return {'ok': False, 'reason': 'INSUFFICIENT_OVERLAP'}

    grid = np.arange(t0, t1, grid_dt_s)
    xs = np.interp(grid, ts, ws)
    xs = xs - np.mean(xs)
    std_s = float(np.std(xs))
    if std_s <= 1.0e-12 or float(np.std(wg)) <= 1.0e-12:
        return {'ok': False, 'reason': 'UNOBSERVABLE_SIGNAL'}

    lags = np.arange(-max_lag_s, max_lag_s + 0.5 * grid_dt_s, grid_dt_s)
    corrs = np.full(len(lags), np.nan, dtype=float)
    for i, lag in enumerate(lags):
        xg = np.interp(grid + lag, tg, wg)
        xg = xg - np.mean(xg)
        std_g = float(np.std(xg))
        if std_g > 1.0e-12:
            corrs[i] = float(np.dot(xs, xg) / (float(len(grid)) * std_s * std_g))

    if not np.all(np.isfinite(corrs)):
        return {'ok': False, 'reason': 'UNOBSERVABLE_SIGNAL'}
    k = int(np.argmax(corrs))
    peak = float(corrs[k])
    far = np.abs(lags - lags[k]) > (2.5 * grid_dt_s)
    if (peak - float(np.median(corrs)) <= 1.0e-6) or (np.any(far) and float(np.max(corrs[far])) >= peak - 1.0e-6):
        return {'ok': False, 'reason': 'AMBIGUOUS_CORRELATION', 'peak_corr': peak}

    tau_est = float(lags[k])
    if 0 < k < len(lags) - 1:
        denom = corrs[k - 1] - (2.0 * corrs[k]) + corrs[k + 1]
        if denom < -1.0e-12:
            tau_est += 0.5 * (corrs[k - 1] - corrs[k + 1]) / denom * grid_dt_s
    corr_ok = peak >= corr_min
    return {'ok': True, 'reason': 'OK' if corr_ok else 'LOW_CORRELATION_DIAG', 'tau_li_s': tau_est,
            'tau_li_ms': tau_est * 1.0e3, 'peak_corr': peak, 'corr_min': corr_min,
            'corr_sufficient': corr_ok, 'corr_maturity': corr_status, 'diagnostic_only': corr_status == 'TREO'}


def check_ptp_offsets(offsets_ms, params_path: pathlib.Path | str | None = None) -> dict:
    """Validate |o_ptp| <= t08_ptp_max (M13/M15 DUYET)."""
    arr = np.asarray(offsets_ms, dtype=float)
    if arr.ndim != 1 or len(arr) < 1 or not np.all(np.isfinite(arr)):
        raise ValueError('offsets_ms must be non-empty 1D finite array')
    limit_ms, status = require_m15_param('t08_ptp_max', params_path)
    max_abs = float(np.max(np.abs(arr)))
    return {'passed': max_abs <= limit_ms, 'max_abs_ms': max_abs, 'limit_ms': limit_ms, 'maturity': status}


def check_timesync_offsets(offsets_ms, params_path: pathlib.Path | str | None = None) -> dict:
    """Validate |theta| <= t09_timesync_max and |delta_theta| <= tsd_jump_enter (M13/M15 DUYET)."""
    arr = np.asarray(offsets_ms, dtype=float)
    if arr.ndim != 1 or len(arr) < 1 or not np.all(np.isfinite(arr)):
        raise ValueError('offsets_ms must be non-empty 1D finite array')
    t09_ms, status = require_m15_param('t09_timesync_max', params_path)
    jump_ms, _ = require_m15_param('tsd_jump_enter', params_path)
    max_abs = float(np.max(np.abs(arr)))
    max_jump = float(np.max(np.abs(np.diff(arr)))) if len(arr) >= 2 else 0.0
    tsd = max_jump > jump_ms
    return {'passed': (max_abs <= t09_ms) and (not tsd), 'max_abs_ms': max_abs, 'limit_ms': t09_ms,
            'max_jump_ms': max_jump, 'tsd_jump_limit_ms': jump_ms, 'tsd_triggered': tsd, 'maturity': status}


def check_tau_li(tau_li_ms: float, params_path: pathlib.Path | str | None = None) -> dict:
    """Diagnostic check |tau_li| <= tau_li_max (M13/M15 TREO)."""
    if not np.isfinite(tau_li_ms):
        raise ValueError(f'Non-finite tau_li_ms: {tau_li_ms}')
    limit_ms, status = require_m15_param('tau_li_max', params_path)
    return {'passed': abs(float(tau_li_ms)) <= limit_ms, 'abs_tau_li_ms': abs(float(tau_li_ms)),
            'limit_ms': limit_ms, 'maturity': status, 'diagnostic_only': status == 'TREO'}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input', required=True, type=pathlib.Path)
    doc = json.loads(ap.parse_args(argv).input.read_text())
    allowed = {'ptp_offsets_ms', 'timesync_offsets_ms', 'scan', 'gyro'}
    if not isinstance(doc, dict) or not doc or (set(doc) - allowed) or (('scan' in doc) != ('gyro' in doc)):
        print(json.dumps({'error': 'Expected non-empty known keys with paired scan and gyro'}))
        return 1
    out = {}
    if 'ptp_offsets_ms' in doc:
        out['ptp'] = check_ptp_offsets(doc['ptp_offsets_ms'])
    if 'timesync_offsets_ms' in doc:
        out['timesync'] = check_timesync_offsets(doc['timesync_offsets_ms'])
    if 'scan' in doc and 'gyro' in doc:
        est = estimate_tau_li_s(doc['scan']['t'], doc['scan']['omega'], doc['gyro']['t'], doc['gyro']['omega'])
        out['tau_li_est'] = est
        if est.get('ok'):
            out['tau_li_diag'] = check_tau_li(est['tau_li_ms'])
    print(json.dumps(out, indent=2, sort_keys=True))
    ok = out.get('ptp', {}).get('passed', True) and out.get('timesync', {}).get('passed', True)
    return 0 if (ok and out.get('tau_li_est', {}).get('ok', True)) else 1


if __name__ == '__main__':
    sys.exit(main())
