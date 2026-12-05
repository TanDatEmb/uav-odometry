"""Numeric checks for the M7 information projection of docs/spec/architecture_rev126.md:
Lambda_n = D^T Lambda D (D = diag(l^-1 I3, I3)), Lambda~ = D^-T (sum a_k l_k u_k u_k^T) D^-1,
eta~ = D^-T (sum a_k u_k u_k^T) D^T eta. Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

N = 6


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))]
            for i in range(len(a))]


def tr(a):
    return [list(r) for r in zip(*a)]


def mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(len(v))) for i in range(len(a))]


def diag(v):
    return [[v[i] if i == j else 0.0 for j in range(len(v))] for i in range(len(v))]


def jacobi_eig(a, sweeps=100):
    """Eigen-decomposition of a symmetric matrix; returns (values, columns of vectors)."""
    a = [row[:] for row in a]
    v = diag([1.0] * N)
    for _ in range(sweeps):
        off = sum(a[i][j] ** 2 for i in range(N) for j in range(N) if i != j)
        if off < 1e-30:
            break
        for p in range(N):
            for q in range(p + 1, N):
                if abs(a[p][q]) < 1e-300:
                    continue
                theta = (a[q][q] - a[p][p]) / (2 * a[p][q])
                t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1))
                c = 1 / math.sqrt(t * t + 1)
                s = t * c
                for k in range(N):
                    akp, akq = a[k][p], a[k][q]
                    a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
                for k in range(N):
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
                for k in range(N):
                    vkp, vkq = v[k][p], v[k][q]
                    v[k][p], v[k][q] = c * vkp - s * vkq, s * vkp + c * vkq
    return [a[i][i] for i in range(N)], v


def project(lam, eta, ell, alpha_of_rho, lam_ref, scale_eta=True):
    d = diag([1 / ell] * 3 + [1.0] * 3)
    d_inv_t = diag([ell] * 3 + [1.0] * 3)  # D^-T = D^-1 (diagonal)
    vals, vecs = jacobi_eig(mm(mm(tr(d), lam), d))
    info, proj = [[0.0] * N for _ in range(N)], [[0.0] * N for _ in range(N)]
    for k in range(N):
        a = alpha_of_rho(max(vals[k], 0.0) / lam_ref)
        u = [vecs[i][k] for i in range(N)]
        for i in range(N):
            for j in range(N):
                info[i][j] += a * max(vals[k], 0.0) * u[i] * u[j]
                proj[i][j] += a * u[i] * u[j]
    lam_t = mm(mm(d_inv_t, info), d_inv_t)
    eta_n = mv(tr(d), eta) if scale_eta else mv(d_inv_t, eta)
    return lam_t, mv(d_inv_t, mv(proj, eta_n))


def alpha_clip(rho_lo):
    return lambda rho: min(max((rho - rho_lo) / (1 - rho_lo), 0.0), 1.0)


def random_info(rng, rank):
    j = [[rng.gauss(0, 30) for _ in range(N)] for _ in range(rank)]
    lam = mm(tr(j), j)
    x_true = [rng.gauss(0, 0.1) for _ in range(N)]
    return lam, mv(lam, x_true), x_true


def max_abs_diff(a, b):
    return max(abs(x - y) for x, y in zip(sum(a, []), sum(b, [])))


def is_psd_symmetric(m, tol):
    if max_abs_diff(m, tr(m)) > tol:
        return False
    return min(jacobi_eig(m)[0]) > -tol


class InformationProjection(unittest.TestCase):
    def test_identity_attenuation_recovers_lambda_and_eta(self):
        rng = random.Random(11)
        for rank in (3, 4, 5, 6):
            for _ in range(20):
                lam, eta, _ = random_info(rng, rank)
                lam_t, eta_t = project(lam, eta, rng.uniform(0.5, 30.0), lambda r: 1.0, 3600.0)
                scale = max(abs(x) for x in sum(lam, []))
                self.assertLess(max_abs_diff(lam_t, lam) / scale, 1e-9)
                self.assertLess(max(abs(x - y) for x, y in zip(eta_t, eta)) / scale, 1e-9)

    def test_partial_attenuation_is_symmetric_psd_and_keeps_the_estimate(self):
        rng = random.Random(12)
        for rank in (3, 4, 5, 6):
            for _ in range(20):
                lam, eta, x_true = random_info(rng, rank)
                lam_t, eta_t = project(lam, eta, rng.uniform(0.5, 30.0), alpha_clip(0.3), 3600.0)
                scale = max(abs(x) for x in sum(lam, []))
                self.assertTrue(is_psd_symmetric(lam_t, 1e-9 * scale))
                residual = [a - b for a, b in zip(mv(lam_t, x_true), eta_t)]
                self.assertLess(max(abs(x) for x in residual) / scale, 1e-9)

    def test_must_fail_eta_scaled_with_wrong_factor(self):
        rng = random.Random(13)
        lam, eta, x_true = random_info(rng, 4)
        lam_t, eta_t = project(lam, eta, 10.0, alpha_clip(0.3), 3600.0, scale_eta=False)
        residual = [a - b for a, b in zip(mv(lam_t, x_true), eta_t)]
        scale = max(abs(x) for x in sum(lam, []))
        self.assertGreater(max(abs(x) for x in residual) / scale, 1e-6)


if __name__ == '__main__':
    unittest.main()
