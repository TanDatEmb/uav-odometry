"""Numeric checks for the M8 rank-r virtual measurement of docs/spec/architecture_rev126.md:
H~ = diag(sqrt mu) U_r^T S, y~ = -diag(sqrt mu)^-1 U_r^T (eta~ + Lambda~ delta_lin), R~ = I_r,
compared with the direct information-form update of the cost
1/2 (S dx + delta_lin)^T Lambda~ (S dx + delta_lin) + eta~^T (S dx + delta_lin).
Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

N = 21  # error state of M1; the pose block (dtheta, dp) is the first 6 entries


def mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))]
            for i in range(len(a))]


def tr(a):
    return [list(r) for r in zip(*a)]


def mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(len(v))) for i in range(len(a))]


def eye(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


def add(a, b):
    return [[x + y for x, y in zip(ra, rb)] for ra, rb in zip(a, b)]


def inv(a):
    n = len(a)
    m = [row[:] + e for row, e in zip(a, eye(n))]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(m[r][c]))
        m[c], m[piv] = m[piv], m[c]
        p = m[c][c]
        m[c] = [x / p for x in m[c]]
        for r in range(n):
            if r != c and m[r][c] != 0.0:
                f = m[r][c]
                m[r] = [x - f * y for x, y in zip(m[r], m[c])]
    return [row[n:] for row in m]


def orthonormal_columns(rng, rows, cols):
    basis = []
    while len(basis) < cols:
        v = [rng.gauss(0, 1) for _ in range(rows)]
        for b in basis:
            d = sum(x * y for x, y in zip(v, b))
            v = [x - d * y for x, y in zip(v, b)]
        n = math.sqrt(sum(x * x for x in v))
        if n > 1e-6:
            basis.append([x / n for x in v])
    return tr(basis)  # rows x cols


def kalman_update(p, u_r, mu, eta, delta_lin, sign=1.0):
    r = len(mu)
    s_sel = [[1.0 if (i == j and j < 6) else 0.0 for j in range(N)] for i in range(6)]
    sq = [math.sqrt(m) for m in mu]
    h = mm([[sq[i] * u_r[k][i] for k in range(6)] for i in range(r)], s_sel)
    lam = mm(mm(u_r, [[mu[i] if i == j else 0.0 for j in range(r)] for i in range(r)]), tr(u_r))
    rhs = [e + sign * l for e, l in zip(eta, mv(lam, delta_lin))]
    y = [-sum(u_r[k][i] * rhs[k] for k in range(6)) / sq[i] for i in range(r)]
    s_nu = add(mm(mm(h, p), tr(h)), eye(r))
    k = mm(mm(p, tr(h)), inv(s_nu))
    ikh = add(eye(N), [[-x for x in row] for row in mm(k, h)])
    p_post = add(mm(mm(ikh, p), tr(ikh)), mm(k, tr(k)))
    return mv(k, y), p_post, lam


def information_update(p, lam, eta, delta_lin):
    s_sel = [[1.0 if (i == j and j < 6) else 0.0 for j in range(N)] for i in range(6)]
    info = add(inv(p), mm(mm(tr(s_sel), lam), s_sel))
    p_post = inv(info)
    g = mv(tr(s_sel), [e + l for e, l in zip(eta, mv(lam, delta_lin))])
    return [-x for x in mv(p_post, g)], p_post


def random_case(rng, rank):
    g = [[rng.gauss(0, 1) for _ in range(N)] for _ in range(N)]
    p = add(mm(g, tr(g)), [[0.1 if i == j else 0.0 for j in range(N)] for i in range(N)])
    p = [[x * 1e-3 for x in row] for row in p]  # full cross-covariances
    u_r = orthonormal_columns(rng, 6, rank)
    mu = [10 ** rng.uniform(1, 4) for _ in range(rank)]
    a = [rng.gauss(0, 1) for _ in range(rank)]
    eta = [sum(u_r[k][i] * mu[i] * a[i] for i in range(rank)) for k in range(6)]  # in range
    delta_lin = [rng.gauss(0, 0.02) for _ in range(6)]
    return p, u_r, mu, eta, delta_lin


def rel(a, b):
    fa, fb = (sum(a, []), sum(b, [])) if isinstance(a[0], list) else (a, b)
    scale = max(max(abs(x) for x in fb), 1e-300)
    return max(abs(x - y) for x, y in zip(fa, fb)) / scale


class VirtualMeasurement(unittest.TestCase):
    def test_matches_information_form_full_and_rank_deficient(self):
        rng = random.Random(15)
        for rank in (6, 5, 4, 3, 1):
            for _ in range(5):
                p, u_r, mu, eta, dl = random_case(rng, rank)
                dx_k, p_k, lam = kalman_update(p, u_r, mu, eta, dl)
                dx_i, p_i = information_update(p, lam, eta, dl)
                self.assertLess(rel(dx_k, dx_i), 1e-8)
                self.assertLess(rel(p_k, p_i), 1e-8)

    def test_must_fail_sign_of_linearisation_term(self):
        rng = random.Random(16)
        p, u_r, mu, eta, dl = random_case(rng, 4)
        dx_k, _, lam = kalman_update(p, u_r, mu, eta, dl, sign=-1.0)
        dx_i, _ = information_update(p, lam, eta, dl)
        self.assertGreater(rel(dx_k, dx_i), 1e-3)


if __name__ == '__main__':
    unittest.main()
