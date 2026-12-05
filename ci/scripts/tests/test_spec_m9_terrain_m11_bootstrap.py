"""Checks for the M9 terrain reset covariance and the M11 bootstrap reseed of
docs/spec/architecture_rev126.md. Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

from test_spec_numeric import exp_so3, matmul, matvec, rand_rot, skew
from test_spec_numeric_m7 import is_psd_symmetric

# Reduced error state for these checks: (dtheta 0..2, dp 3..5, dz_t 6)
N = 7
ZT, PZ = 6, 5


def terrain_height(rot, p, ls, beam_s, z_rng):
    """z~ = p_z + (R l_S)_z - c z_rng, c = -e_z^T R b_S'."""
    c = -matvec(rot, beam_s)[2]
    return p[2] + matvec(rot, ls)[2] - c * z_rng


def terrain_jacobian(rot, ls, beam_s, z_rng):
    """Row over (dtheta, dp, dz_t); R = R_hat Exp(dtheta)."""
    a = matmul(rot, skew(ls))
    b = matmul(rot, skew(beam_s))
    j_th = [-a[2][k] - z_rng * b[2][k] for k in range(3)]
    return j_th + [0.0, 0.0, 1.0, 0.0]


def reset(cov, jac, sigma_rng2, c, transport=True):
    out = [row[:] for row in cov]
    if not transport:  # previous rule: independent reference
        for j in range(N):
            out[ZT][j] = out[j][ZT] = 0.0
        out[ZT][ZT] = sigma_rng2
        return out
    jp = [sum(jac[k] * cov[k][j] for k in range(N)) for j in range(N)]
    for j in range(N):
        out[ZT][j] = out[j][ZT] = jp[j]
    out[ZT][ZT] = sum(jp[k] * jac[k] for k in range(N)) + c * c * sigma_rng2
    return out


def range_update_pz_variance(cov, c, sigma_rng2):
    h = [0.0] * N
    h[PZ], h[ZT] = 1 / c, -1 / c
    ph = [sum(cov[i][k] * h[k] for k in range(N)) for i in range(N)]
    s = sum(h[k] * ph[k] for k in range(N)) + sigma_rng2
    return cov[PZ][PZ] - ph[PZ] ** 2 / s


class TerrainReset(unittest.TestCase):
    def test_jacobian_matches_finite_difference(self):
        rng, h = random.Random(25), 1e-6
        for _ in range(200):
            rot = rand_rot(rng)
            p = [rng.gauss(0, 5) for _ in range(3)]
            ls = [rng.gauss(0, 0.3) for _ in range(3)]
            beam = matvec(exp_so3([rng.gauss(0, 0.2) for _ in range(3)]), [0.0, 0.0, -1.0])
            z = rng.uniform(1, 20)
            jac = terrain_jacobian(rot, ls, beam, z)
            for k in range(3):
                d = [0.0] * 3
                d[k] = h
                fp = terrain_height(matmul(rot, exp_so3(d)), p, ls, beam, z)
                d[k] = -h
                fm = terrain_height(matmul(rot, exp_so3(d)), p, ls, beam, z)
                self.assertLess(abs((fp - fm) / (2 * h) - jac[k]), 1e-6)

    def review_cov(self):
        cov = [[0.0] * N for _ in range(N)]
        for k in range(3):
            cov[k][k] = 1e-4
        cov[3][3] = cov[4][4] = 0.01
        cov[PZ][PZ], cov[ZT][ZT] = 1.0, 0.25
        return cov

    def test_range_after_reset_adds_no_absolute_altitude(self):
        eye = exp_so3([0.0] * 3)
        jac = terrain_jacobian(eye, [0.0] * 3, [0.0, 0.0, -1.0], 10.0)
        cov = reset(self.review_cov(), jac, 4e-4, 1.0)
        self.assertTrue(is_psd_symmetric(cov, 1e-12))
        self.assertAlmostEqual(range_update_pz_variance(cov, 1.0, 4e-4), 1.0, places=9)

    def test_random_states_stay_symmetric_psd(self):
        rng = random.Random(26)
        for _ in range(100):
            g = [[rng.gauss(0, 1) for _ in range(N)] for _ in range(N)]
            cov = [[sum(g[i][k] * g[j][k] for k in range(N)) * 0.01 for j in range(N)]
                   for i in range(N)]
            jac = terrain_jacobian(rand_rot(rng), [rng.gauss(0, 0.3) for _ in range(3)],
                                   [0.0, 0.0, -1.0], rng.uniform(1, 20))
            self.assertTrue(is_psd_symmetric(reset(cov, jac, 4e-4, 0.9), 1e-12))

    def test_must_fail_independent_reference(self):
        cov = reset(self.review_cov(), None, 4e-4, 1.0, transport=False)
        self.assertAlmostEqual(range_update_pz_variance(cov, 1.0, 4e-4), 0.000799, places=6)


# M11, BOOTSTRAP reseed: a scan not ACKed while 1 <= n_ins < K_boot clears the map and
# becomes the new seed, so a sparse first seed cannot lock the map out.
def run_bootstrap(scans, k_boot=3, reseed=True):
    """scans: list of 'sparse' or 'good'. Registration ACKs only when the map was seeded by a
    good scan and the current scan is good. Returns the L6 mode after each scan."""
    n_ins, map_good, modes = 0, False, []
    for kind in scans:
        if n_ins == 0:
            n_ins, map_good = 1, kind == 'good'          # direct insertion of the seed
        else:
            acked = map_good and kind == 'good'
            if acked:
                n_ins += 1
            elif reseed and n_ins < k_boot:
                n_ins, map_good = 1, kind == 'good'       # reseed
        if n_ins >= k_boot:
            modes.append('MAINTAIN')
        elif n_ins >= 1 and not map_good and not reseed:
            modes.append('BLIND')
        else:
            modes.append('BOOTSTRAP')
    return modes


class BootstrapReseed(unittest.TestCase):
    def test_sparse_first_scan_recovers(self):
        self.assertEqual(run_bootstrap(['sparse'] + ['good'] * 5)[-1], 'MAINTAIN')

    def test_must_fail_without_reseed(self):
        self.assertNotEqual(run_bootstrap(['sparse'] + ['good'] * 5, reseed=False)[-1], 'MAINTAIN')


# M11/M12, recovery after an outage into an unmapped scene: N_v >= N_blind for T_h while BLIND
# enters PROBATION; M12 fails to match the old map, clears it, BOOTSTRAP reseeds.
def run_outage(scans, t_h=3, k_boot=3, valid_return_branch=True):
    """scans: 'mapped' (matches the old map), 'dark' (no returns), 'new' (returns, unmapped).
    Returns the L6 mode after each scan; starts in MAINTAIN on the old map."""
    mode, n_ins, map_scene, valid_run, modes = 'MAINTAIN', k_boot, 'mapped', 0, []
    for kind in scans:
        has_returns = kind != 'dark'
        matches = has_returns and kind == map_scene
        valid_run = valid_run + 1 if has_returns else 0
        if mode == 'BOOTSTRAP':
            if matches:
                n_ins += 1
            else:
                n_ins, map_scene = 1, kind if has_returns else map_scene
            mode = 'MAINTAIN' if n_ins >= k_boot else 'BOOTSTRAP'
        elif mode in ('MAINTAIN', 'BLIND'):
            if matches and mode == 'MAINTAIN':
                pass
            elif matches:
                mode = 'PROBATION'
            elif valid_return_branch and mode == 'BLIND' and valid_run >= t_h:
                mode = 'PROBATION'
            else:
                mode = 'BLIND'
        if mode == 'PROBATION':  # M12 decides on this scan
            if matches:
                mode = 'MAINTAIN'
            else:
                mode, n_ins, map_scene = 'BOOTSTRAP', 1, kind  # clear map, reseed
        modes.append(mode)
    return modes


class OutageRecovery(unittest.TestCase):
    def test_outage_into_unmapped_scene_recovers(self):
        modes = run_outage(['mapped'] * 3 + ['dark'] * 5 + ['new'] * 10)
        self.assertEqual(modes[-1], 'MAINTAIN')
        self.assertIn('BOOTSTRAP', modes)

    def test_outage_back_into_mapped_scene_keeps_map(self):
        modes = run_outage(['mapped'] * 3 + ['dark'] * 5 + ['mapped'] * 3)
        self.assertEqual(modes[-1], 'MAINTAIN')
        self.assertNotIn('BOOTSTRAP', modes)

    def test_must_fail_without_valid_return_branch(self):
        modes = run_outage(['mapped'] * 3 + ['dark'] * 5 + ['new'] * 10, valid_return_branch=False)
        self.assertEqual(modes[-1], 'BLIND')


if __name__ == '__main__':
    unittest.main()
