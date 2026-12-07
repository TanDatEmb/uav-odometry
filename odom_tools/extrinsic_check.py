"""Rotation and lever-arm extrinsic calibration consistency checks (N7)."""
import argparse
import json
import pathlib
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def check_rotation_extrinsic(
    omega_lidar: np.ndarray, omega_imu: np.ndarray, r_nom_i_from_l: np.ndarray,
    max_err_deg: float, min_cond_ratio: float = 0.05,
) -> dict:
    """Verify rotation extrinsic R_I_from_L from 3-axis angular rates (fail-closed if degenerate)."""
    wl = np.asarray(omega_lidar, dtype=float)
    wi = np.asarray(omega_imu, dtype=float)
    r_nom = np.asarray(r_nom_i_from_l, dtype=float)
    if wl.ndim != 2 or wl.shape[1] != 3 or wi.shape != wl.shape or wl.shape[0] < 10:
        raise ValueError(f'Need matching (N>=10, 3) rate sequences, got {wl.shape} vs {wi.shape}')
    if r_nom.shape != (3, 3) or not (np.all(np.isfinite(wl)) and np.all(np.isfinite(wi)) and np.all(np.isfinite(r_nom))):
        raise ValueError('Non-finite inputs or invalid R_nom shape')
    if not np.isfinite(max_err_deg) or max_err_deg <= 0.0:
        raise ValueError(f'max_err_deg must be positive finite, got {max_err_deg}')

    sv = np.linalg.svd(wl, compute_uv=False)
    cond_ratio = float(sv[-1] / sv[0]) if sv[0] > 1.0e-9 else 0.0
    if sv[-1] <= 1.0e-6 or cond_ratio < min_cond_ratio:
        return {'passed': False, 'reason': 'UNOBSERVABLE_ROTATION', 'cond_ratio': cond_ratio}

    u_mat, _, vt_mat = np.linalg.svd(wl.T @ wi)
    sign = 1.0 if np.linalg.det(vt_mat.T @ u_mat.T) >= 0.0 else -1.0
    r_est = vt_mat.T @ np.diag([1.0, 1.0, sign]) @ u_mat.T
    err_deg = float(np.rad2deg((Rotation.from_matrix(r_nom).inv() * Rotation.from_matrix(r_est)).magnitude()))
    passed = err_deg <= max_err_deg
    return {
        'passed': passed,
        'reason': 'OK' if passed else 'ROT_ERR_EXCEEDED',
        'rot_err_deg': err_deg,
        'cond_ratio': cond_ratio,
        'r_est': r_est.tolist(),
    }


def check_lever_arm(
    r_body_seq: np.ndarray, p_body_seq: np.ndarray, p_sensor_seq: np.ndarray,
    l_nom_b: np.ndarray, max_err_m: float, min_sv: float = 0.1,
) -> dict:
    """Verify rigid lever arm l_B from rotated baseline positions (fail-closed without attitude excitation)."""
    rots = np.asarray(r_body_seq, dtype=float)
    pb = np.asarray(p_body_seq, dtype=float)
    ps = np.asarray(p_sensor_seq, dtype=float)
    l_nom = np.asarray(l_nom_b, dtype=float).reshape(3)
    if rots.ndim != 3 or rots.shape[1:] != (3, 3) or pb.shape != (rots.shape[0], 3) or ps.shape != pb.shape or len(pb) < 6:
        raise ValueError('Invalid shape or insufficient samples (< 6)')
    if not (np.all(np.isfinite(rots)) and np.all(np.isfinite(pb)) and np.all(np.isfinite(ps)) and np.all(np.isfinite(l_nom))):
        raise ValueError('Non-finite values in lever-arm inputs')
    if not np.isfinite(max_err_m) or max_err_m <= 0.0:
        raise ValueError(f'max_err_m must be positive finite, got {max_err_m}')

    a_mat = (rots[1:] - rots[0]).reshape(-1, 3)
    b_vec = ((ps[1:] - ps[0]) - (pb[1:] - pb[0])).reshape(-1)
    sv_min = float(np.linalg.svd(a_mat, compute_uv=False)[-1])
    if sv_min < min_sv:
        return {'passed': False, 'reason': 'UNOBSERVABLE_LEVER_ARM', 'min_sv': sv_min}

    l_est, _, _, _ = np.linalg.lstsq(a_mat, b_vec, rcond=None)
    err_m = float(np.linalg.norm(l_est - l_nom))
    passed = err_m <= max_err_m
    return {
        'passed': passed,
        'reason': 'OK' if passed else 'LEVER_ARM_ERR_EXCEEDED',
        'trans_err_m': err_m,
        'min_sv': sv_min,
        'l_est': l_est.tolist(),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--input', required=True, type=pathlib.Path)
    args = ap.parse_args(argv)
    doc = json.loads(args.input.read_text())
    out = {}
    if 'rotation' in doc:
        r = doc['rotation']
        out['rotation'] = check_rotation_extrinsic(r['omega_lidar'], r['omega_imu'], r['r_nom'], r['max_err_deg'])
    if 'lever_arm' in doc:
        la = doc['lever_arm']
        out['lever_arm'] = check_lever_arm(la['r_body'], la['p_body'], la['p_sensor'], la['l_nom'], la['max_err_m'])
    print(json.dumps(out, indent=2, sort_keys=True))
    return 0 if all(v['passed'] for v in out.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
