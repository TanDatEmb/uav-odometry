"""Numeric checks for the magnetometer rules (M9) and the map-clear covariance re-anchoring (M10)
of docs/spec/architecture_rev126.md. Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

from test_spec_numeric import matvec, rand_rot, rand_vec, rz, skew


# M9, magnetometer before ENU lock: posterior heading variance never below sigma_lock^2
def mag_update(s_m, sigma_m2, sigma_lock2, clamp=True):
    """Return posterior variance of h_m, or None when the update is skipped."""
    if s_m <= sigma_lock2:
        return None
    r = max(sigma_m2, s_m * sigma_lock2 / (s_m - sigma_lock2)) if clamp else sigma_m2
    return s_m * r / (s_m + r)


def circular_mean(angles):
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


class MagnetometerRules(unittest.TestCase):
    def test_posterior_never_below_lock_limit(self):
        rng = random.Random(8)
        for _ in range(5000):
            lock2 = rng.uniform(1e-4, 1e-2)
            post = mag_update(rng.uniform(0, 10) * lock2, rng.uniform(0.1, 10) * lock2, lock2)
            if post is not None:
                self.assertGreaterEqual(post, lock2 * (1 - 1e-12))

    def test_must_fail_prior_only_check(self):
        post = mag_update(2.0, 1.0, 1.0, clamp=False)
        self.assertAlmostEqual(post, 2.0 / 3.0, places=12)

    def test_circular_mean_across_branch_cut(self):
        nu = [math.radians(179), math.radians(-179)] * 10
        self.assertAlmostEqual(abs(circular_mean(nu)), math.pi, places=9)

    def test_must_fail_arithmetic_mean_hides_bias(self):
        nu = [math.radians(179), math.radians(-179)] * 10
        self.assertAlmostEqual(sum(nu) / len(nu), 0.0, places=12)


# M10, map clear: P' = J P J^T with the error state order of M1
SLICES = {'th': (0, 3), 'p': (3, 6), 'v': (6, 9), 'bg': (9, 12), 'ba': (12, 15),
          'psf': (15, 16), 'pf': (16, 19), 'bh': (19, 20), 'zt': (20, 21)}
N = 21


def zeros(r, c):
    return [[0.0] * c for _ in range(r)]


def put(m, row, col, block):
    r0, c0 = SLICES[row][0], SLICES[col][0]
    for i, line in enumerate(block):
        for j, x in enumerate(line):
            m[r0 + i][c0 + j] += x


def reanchor_jacobian(rot, p, v, psi_f, sign_v=1.0):
    """delta_psi_v = e_z^T R dtheta is the vehicle world-yaw error (row vector a)."""
    a = [rot[2][j] for j in range(3)]
    rt_ez = [rot[2][i] for i in range(3)]
    rzf = rz(psi_f)
    ez_x = skew([0.0, 0.0, 1.0])
    jac = zeros(N, N)
    for i in range(N):
        jac[i][i] = 1.0
    for i in range(3, 6):
        jac[i][i] = 0.0  # dp' = 0
    put(jac, 'th', 'th', [[-rt_ez[i] * a[j] for j in range(3)] for i in range(3)])
    ezv = matvec(ez_x, v)
    put(jac, 'v', 'th', [[-sign_v * ezv[i] * a[j] for j in range(3)] for i in range(3)])
    put(jac, 'psf', 'th', [a])
    ezrp = matvec(ez_x, matvec(rzf, p))
    put(jac, 'pf', 'p', rzf)
    put(jac, 'pf', 'th', [[-ezrp[i] * a[j] for j in range(3)] for i in range(3)])
    put(jac, 'zt', 'p', [[0.0, 0.0, -1.0]])
    return jac


def invariant_rows(rot, p, v, psi_f):
    """Linear maps of global position, global velocity, world yaw and AGL onto delta x."""
    rzf = rz(psi_f)
    ez_x = skew([0.0, 0.0, 1.0])
    g = zeros(8, N)
    ezrp, ezrv = matvec(ez_x, matvec(rzf, p)), matvec(ez_x, matvec(rzf, v))
    for i in range(3):
        for j in range(3):
            g[i][3 + j] = rzf[i][j]
            g[3 + i][6 + j] = rzf[i][j]
        g[i][15] = ezrp[i]
        g[i][16 + i] = 1.0
        g[3 + i][15] = ezrv[i]
    for j in range(3):
        g[6][j] = rot[2][j]
    g[6][15] = 1.0
    g[7][5], g[7][20] = 1.0, -1.0
    return g


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))]
            for i in range(len(a))]


def tr(a):
    return [list(r) for r in zip(*a)]


class MapClearReanchor(unittest.TestCase):
    def random_cov(self, rng):
        g = [[rng.gauss(0, 1) for _ in range(N)] for _ in range(N)]
        return mm(g, tr(g))

    def worst_change(self, sign_v, seed):
        rng = random.Random(seed)
        worst = 0.0
        for _ in range(20):
            rot, p, v = rand_rot(rng), rand_vec(rng, 100), rand_vec(rng, 10)
            psi_f = rng.uniform(-math.pi, math.pi)
            jac = reanchor_jacobian(rot, p, v, psi_f, sign_v)
            g = invariant_rows(rot, p, v, psi_f)
            cov = self.random_cov(rng)
            before = mm(mm(g, cov), tr(g))
            after = mm(mm(mm(g, jac), cov), tr(mm(g, jac)))
            scale = max(abs(x) for r in before for x in r)
            worst = max(worst, max(abs(after[i][j] - before[i][j]) / scale
                                   for i in range(8) for j in range(8)))
        return worst

    def test_invariant_covariances_unchanged(self):
        self.assertLess(self.worst_change(1.0, 9), 1e-9)

    def test_must_fail_velocity_sign_error(self):
        self.assertGreater(self.worst_change(-1.0, 9), 1e-3)

    def test_vehicle_world_yaw_moves_to_frame(self):
        rng = random.Random(10)
        rot, p, v = rand_rot(rng), rand_vec(rng, 100), rand_vec(rng, 10)
        jac = reanchor_jacobian(rot, p, v, 0.3)
        a_row = [[rot[2][j] for j in range(3)] + [0.0] * 18]
        self.assertLess(max(abs(x) for x in mm(a_row, jac)[0]), 1e-12)


if __name__ == '__main__':
    unittest.main()
