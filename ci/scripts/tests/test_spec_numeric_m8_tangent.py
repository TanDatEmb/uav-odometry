"""Numeric check for the tangent transport in the M8 virtual measurement of
docs/spec/architecture_rev126.md: the packet lives in the tangent at T_lin, T1 updates with
R = R_hat Exp(dtheta), so e = (x_hat (+) dx) (-) T_lin has Jacobian J_lin = blockdiag(J_r^-1, I)
and H~ = diag(sqrt mu) U_r^T J_lin S. Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

from test_spec_numeric import add, exp_so3, matmul, rand_rot, sub
from test_spec_numeric_m6 import jr_inv, log_so3, tr3
from test_spec_numeric_m8 import orthonormal_columns


def pose_error(rot, p, r_lin, p_lin):
    return log_so3(matmul(tr3(r_lin), rot)) + sub(p, p_lin)


def j_lin(e, transport=True):
    jr = jr_inv(e[:3]) if transport else [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    out = [[0.0] * 6 for _ in range(6)]
    for i in range(3):
        out[3 + i][3 + i] = 1.0
        for j in range(3):
            out[i][j] = jr[i][j]
    return out


def packet_cost(e, lam, eta):
    return 0.5 * sum(e[i] * lam[i][j] * e[j] for i in range(6) for j in range(6)) + \
        sum(eta[i] * e[i] for i in range(6))


def case(rng, yaw_offset):
    r_hat, p_hat = rand_rot(rng), [rng.gauss(0, 5) for _ in range(3)]
    r_lin = matmul(r_hat, exp_so3([0.01, -0.02, yaw_offset]))
    p_lin = add(p_hat, [0.05, -0.03, 0.02])
    u_r = orthonormal_columns(rng, 6, 4)  # rank-deficient, anisotropic
    mu = [1e2, 1e3, 5e3, 2e4]
    lam = [[sum(u_r[i][k] * mu[k] * u_r[j][k] for k in range(4)) for j in range(6)] for i in range(6)]
    a = [rng.gauss(0, 1) for _ in range(4)]
    eta = [sum(u_r[i][k] * mu[k] * a[k] for k in range(4)) for i in range(6)]
    return r_hat, p_hat, r_lin, p_lin, lam, eta


def fd_gradient(r_hat, p_hat, r_lin, p_lin, lam, eta, h=1e-7):
    g = []
    for k in range(6):
        d = [0.0] * 6
        d[k] = h
        fp = packet_cost(pose_error(matmul(r_hat, exp_so3(d[:3])), add(p_hat, d[3:]), r_lin, p_lin), lam, eta)
        d[k] = -h
        fm = packet_cost(pose_error(matmul(r_hat, exp_so3(d[:3])), add(p_hat, d[3:]), r_lin, p_lin), lam, eta)
        g.append((fp - fm) / (2 * h))
    return g


def model_gradient(r_hat, p_hat, r_lin, p_lin, lam, eta, transport=True):
    """-H~^T y~ restricted to the pose block = J_lin^T (eta + Lambda delta_lin)."""
    e = pose_error(r_hat, p_hat, r_lin, p_lin)
    j = j_lin(e, transport)
    v = [eta[i] + sum(lam[i][k] * e[k] for k in range(6)) for i in range(6)]
    return [sum(j[k][i] * v[k] for k in range(6)) for i in range(6)]


class M8TangentTransport(unittest.TestCase):
    def test_pose_error_jacobian_matches_finite_difference(self):
        rng, h = random.Random(22), 1e-6
        for _ in range(100):
            r_hat, p_hat, r_lin, p_lin, _, _ = case(rng, rng.uniform(-0.3, 0.3))
            jac = j_lin(pose_error(r_hat, p_hat, r_lin, p_lin))
            for k in range(6):
                d = [0.0] * 6
                d[k] = h
                ep = pose_error(matmul(r_hat, exp_so3(d[:3])), add(p_hat, d[3:]), r_lin, p_lin)
                d[k] = -h
                em = pose_error(matmul(r_hat, exp_so3(d[:3])), add(p_hat, d[3:]), r_lin, p_lin)
                for i in range(6):
                    self.assertLess(abs((ep[i] - em[i]) / (2 * h) - jac[i][k]), 1e-6)

    def test_virtual_measurement_gradient_matches_packet_cost(self):
        rng = random.Random(23)
        for _ in range(20):
            args = case(rng, 0.05)
            fd, model = fd_gradient(*args), model_gradient(*args)
            scale = max(abs(x) for x in fd)
            self.assertLess(max(abs(a - b) for a, b in zip(fd, model)) / scale, 1e-6)

    def test_must_fail_identity_tangent(self):
        rng = random.Random(24)
        worst = 0.0
        for _ in range(20):
            args = case(rng, 0.05)
            fd, model = fd_gradient(*args), model_gradient(*args, transport=False)
            worst = max(worst, max(abs(a - b) for a, b in zip(fd, model)) / max(abs(x) for x in fd))
        self.assertGreater(worst, 1e-3)
        self.assertAlmostEqual(jr_inv([0.0, 0.0, 0.05])[0][1], -0.025, places=3)


if __name__ == '__main__':
    unittest.main()
