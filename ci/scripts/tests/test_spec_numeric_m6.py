"""Numeric checks for the M6 point-to-plane IEKF of docs/spec/architecture_rev126.md:
r_j = n_j^T (R q_j + p) + d_j, H_j = [-n_j^T R [q_j]x, n_j^T] over (dtheta, dp) with
R = R_hat Exp(dtheta); packet (Lambda, eta) without prior; iteration
Delta = -(J_e^T P6^-1 J_e + Lambda)^-1 (eta + J_e^T P6^-1 e), e = xi - T_bar,
J_e = blockdiag(J_r^-1(e_theta), I).
Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

from test_spec_numeric import add, exp_so3, matmul, matvec, rand_rot, skew, sub
from test_spec_numeric_m8 import inv


def log_so3(r):
    c = max(-1.0, min(1.0, (r[0][0] + r[1][1] + r[2][2] - 1) / 2))
    th = math.acos(c)
    v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]]
    k = 0.5 if th < 1e-9 else th / (2 * math.sin(th))
    return [k * x for x in v]


def jr_inv(phi):
    th = math.sqrt(sum(x * x for x in phi))
    k = skew(phi)
    k2 = matmul(k, k)
    c = 1.0 / 12.0 if th < 1e-6 else 1 / th ** 2 - (1 + math.cos(th)) / (2 * th * math.sin(th))
    return [[(1.0 if i == j else 0.0) + 0.5 * k[i][j] + c * k2[i][j] for j in range(3)]
            for i in range(3)]


def tr3(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def residual(rot, p, q, n, d):
    return sum(n[i] * x for i, x in enumerate(add(matvec(rot, q), p))) + d


def jac_row(rot, q, n):
    j_th = [-x for x in matvec(tr3(matmul(rot, skew(q))), n)]  # -n^T R [q]x
    return j_th + list(n)


def scene(rng, r_true, p_true, n_pts=240):
    planes = [([1.0, 0.0, 0.0], -5.0), ([0.0, 1.0, 0.0], 3.0), ([0.0, 0.0, 1.0], 1.0)]
    tilt = [0.6, 0.0, 0.8]
    planes.append((tilt, -4.0))
    pts = []
    for k in range(n_pts):
        n, d = planes[k % 4]
        m = [rng.uniform(-6, 6) for _ in range(3)]
        dist = sum(n[i] * m[i] for i in range(3)) + d
        m = [m[i] - dist * n[i] for i in range(3)]  # on the plane
        q = matvec(tr3(r_true), sub(m, p_true))   # in the scan-end IMU frame
        pts.append((q, n, d))
    return pts


def iekf(pts, r_bar, p_bar, p6_inv, sigma, prior_mult=1.0, iters=30, transport=True):
    rot, p = [row[:] for row in r_bar], p_bar[:]
    for _ in range(iters):
        lam = [[0.0] * 6 for _ in range(6)]
        eta = [0.0] * 6
        for q, n, d in pts:
            h, r = jac_row(rot, q, n), residual(rot, p, q, n, d)
            for a in range(6):
                eta[a] += h[a] * r / sigma ** 2
                for b in range(6):
                    lam[a][b] += h[a] * h[b] / sigma ** 2
        e = log_so3(matmul(tr3(r_bar), rot)) + sub(p, p_bar)
        je = [[0.0] * 6 for _ in range(6)]
        jr = jr_inv(e[:3]) if transport else [[1.0 if i == j else 0.0 for j in range(3)]
                                              for i in range(3)]
        for i in range(3):
            je[3 + i][3 + i] = 1.0
            for j in range(3):
                je[i][j] = jr[i][j]
        pj = [[sum(p6_inv[i][k] * je[k][j] for k in range(6)) for j in range(6)] for i in range(6)]
        prior_h = [[sum(je[k][i] * pj[k][j] for k in range(6)) for j in range(6)] for i in range(6)]
        prior_g = [sum(je[k][i] * sum(p6_inv[k][m] * e[m] for m in range(6)) for k in range(6))
                   for i in range(6)]
        a_mat = [[prior_mult * prior_h[i][j] + lam[i][j] for j in range(6)] for i in range(6)]
        g = [eta[i] + prior_mult * prior_g[i] for i in range(6)]
        delta = [-x for x in matvec6(inv(a_mat), g)]
        rot, p = matmul(rot, exp_so3(delta[:3])), add(p, delta[3:])
        if math.sqrt(sum(x * x for x in delta)) < 1e-13:
            break
    return rot, p


def matvec6(a, v):
    return [sum(a[i][k] * v[k] for k in range(len(v))) for i in range(len(a))]


def objective(rot, p, pts, r_bar, p_bar, p6_inv, sigma):
    e = log_so3(matmul(tr3(r_bar), rot)) + sub(p, p_bar)
    prior = 0.5 * sum(e[i] * p6_inv[i][j] * e[j] for i in range(6) for j in range(6))
    return prior + 0.5 * sum(residual(rot, p, q, n, d) ** 2 for q, n, d in pts) / sigma ** 2


def objective_gradient(rot, p, *args):
    h, g = 1e-7, []
    for k in range(6):
        d = [0.0] * 6
        d[k] = h
        fp = objective(matmul(rot, exp_so3(d[:3])), add(p, d[3:]), *args)
        d[k] = -h
        fm = objective(matmul(rot, exp_so3(d[:3])), add(p, d[3:]), *args)
        g.append((fp - fm) / (2 * h))
    return g


class RegistrationIekf(unittest.TestCase):
    def setUp(self):
        rng = random.Random(19)
        self.r_true, self.p_true = rand_rot(rng), [1.0, -0.5, 0.3]
        self.pts = scene(rng, self.r_true, self.p_true)
        self.r_bar = matmul(self.r_true, exp_so3([0.03, -0.02, 0.05]))   # prior offset
        self.p_bar = add(self.p_true, [0.15, -0.1, 0.08])
        s_th, s_p = 0.05, 0.2
        self.p6_inv = [[(1 / s_th ** 2 if i < 3 else 1 / s_p ** 2) if i == j else 0.0
                        for j in range(6)] for i in range(6)]
        self.sigma = 0.5  # weak measurements so the prior matters

    def test_residual_jacobian_matches_finite_difference(self):
        rng, h = random.Random(20), 1e-6
        for q, n, d in self.pts[:60]:
            rot, p = rand_rot(rng), [rng.gauss(0, 2) for _ in range(3)]
            row = jac_row(rot, q, n)
            for k in range(6):
                dl = [0.0] * 6
                dl[k] = h
                rp = residual(matmul(rot, exp_so3(dl[:3])), add(p, dl[3:]), q, n, d)
                dl[k] = -h
                rm = residual(matmul(rot, exp_so3(dl[:3])), add(p, dl[3:]), q, n, d)
                self.assertLess(abs((rp - rm) / (2 * h) - row[k]), 1e-6)

    def args(self):
        return self.pts, self.r_bar, self.p_bar, self.p6_inv, self.sigma

    def test_converges_to_stationary_point_of_prior_plus_measurement(self):
        rot, p = iekf(self.pts, self.r_bar, self.p_bar, self.p6_inv, self.sigma)
        g = objective_gradient(rot, p, *self.args())
        g0 = objective_gradient(self.r_bar, self.p_bar, *self.args())
        self.assertLess(max(abs(x) for x in g) / max(abs(x) for x in g0), 1e-6)
        moved = norm6(log_so3(matmul(tr3(self.r_bar), rot)) + sub(p, self.p_bar))
        self.assertGreater(moved, 1e-3)  # the prior offset is really corrected

    def set_prior(self, info):
        self.p6_inv = info

    def gradient_ratio(self, **kw):
        rot, p = iekf(self.pts, self.r_bar, self.p_bar, self.p6_inv, self.sigma, **kw)
        g = objective_gradient(rot, p, *self.args())
        g0 = objective_gradient(self.r_bar, self.p_bar, *self.args())
        return max(abs(x) for x in g) / max(abs(x) for x in g0)

    def test_anisotropic_and_correlated_priors(self):
        diag = [400.0, 100.0, 1600.0, 25.0, 25.0, 25.0]
        self.set_prior([[diag[i] if i == j else 0.0 for j in range(6)] for i in range(6)])
        self.assertLess(self.gradient_ratio(), 1e-6)
        rng = random.Random(21)
        for _ in range(5):
            g = [[rng.gauss(0, 1) for _ in range(6)] for _ in range(6)]
            info = [[sum(g[i][k] * g[j][k] for k in range(6)) * 30 + (50.0 if i == j else 0.0)
                     for j in range(6)] for i in range(6)]
            self.set_prior(info)
            self.assertLess(self.gradient_ratio(), 1e-6)

    def test_must_fail_prior_without_inverse_right_jacobian(self):
        diag = [400.0, 100.0, 1600.0, 25.0, 25.0, 25.0]
        self.set_prior([[diag[i] if i == j else 0.0 for j in range(6)] for i in range(6)])
        self.assertGreater(self.gradient_ratio(transport=False), 1e-4)

    def test_must_fail_duplicated_prior(self):
        rot, p = iekf(self.pts, self.r_bar, self.p_bar, self.p6_inv, self.sigma, prior_mult=2.0)
        g = objective_gradient(rot, p, *self.args())
        g0 = objective_gradient(self.r_bar, self.p_bar, *self.args())
        self.assertGreater(max(abs(x) for x in g) / max(abs(x) for x in g0), 1e-2)


def norm6(v):
    return math.sqrt(sum(x * x for x in v))


if __name__ == '__main__':
    unittest.main()
