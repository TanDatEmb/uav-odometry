"""Numeric checks for the GNSS G2 gate (M9) and the EV heading variance (M10) of
docs/spec/architecture_rev126.md. Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

from test_spec_numeric import exp_so3, matmul, rand_rot, skew


# M10, EV heading variance through the heading Jacobian of M = R_hat Exp(dtheta) R_B^I
def heading(m):
    return math.atan2(m[1][0], m[0][0])


def heading_jacobian(rot, r_bi):
    m = matmul(rot, r_bi)
    b1 = [r_bi[i][0] for i in range(3)]
    rs = matmul(rot, skew(b1))  # dM e1 = -R [b1]x dtheta
    den = m[0][0] ** 2 + m[1][0] ** 2
    return [-(m[0][0] * rs[1][j] - m[1][0] * rs[0][j]) / den for j in range(3)]


def quad(j, p):
    return sum(j[a] * p[a][b] * j[b] for a in range(3) for b in range(3))


def pitch(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


class EvHeadingVariance(unittest.TestCase):
    def test_jacobian_matches_finite_difference(self):
        rng = random.Random(14)
        h = 1e-6
        checked = 0
        for _ in range(300):
            rot = matmul(exp_so3([0.0, 0.0, rng.uniform(-3, 3)]),
                         exp_so3([rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2), 0.0]))
            r_bi = rand_rot(rng) if rng.random() < 0.5 else exp_so3([0.0, 0.0, 0.0])
            jac = heading_jacobian(rot, r_bi)
            for k in range(3):
                d = [0.0] * 3
                d[k] = h
                plus = heading(matmul(matmul(rot, exp_so3(d)), r_bi))
                d[k] = -h
                minus = heading(matmul(matmul(rot, exp_so3(d)), r_bi))
                fd = math.remainder(plus - minus, 2 * math.pi) / (2 * h)
                m = matmul(rot, r_bi)
                if math.hypot(m[0][0], m[1][0]) > 0.2:  # away from +-90 deg pitch
                    self.assertLess(abs(fd - jac[k]), 1e-6)
                    checked += 1
        self.assertGreater(checked, 600)

    def test_review_example_60_deg_pitch(self):
        eye = exp_so3([0.0, 0.0, 0.0])
        p = [[1e-4 if i == j else 0.0 for j in range(3)] for i in range(3)]
        var = quad(heading_jacobian(pitch(math.radians(60)), eye), p)
        self.assertAlmostEqual(var, 4e-4, places=12)

    def test_must_fail_vertical_component_formula(self):
        rot = pitch(math.radians(60))
        p = [[1e-4 if i == j else 0.0 for j in range(3)] for i in range(3)]
        rpr = matmul(matmul(rot, p), [list(r) for r in zip(*rot)])
        self.assertLess(rpr[2][2], 0.5 * quad(heading_jacobian(rot, exp_so3([0.0] * 3)), p))


# M9, G2 consistency gate: horizontal and vertical parts against their own floors
def g2_pass(res, e_h, e_v, sigma_p3, split=True):
    if not split:
        return math.sqrt(sum(x * x for x in res)) <= 3 * max(sigma_p3, math.sqrt(2) * e_h)
    horiz = math.hypot(res[0], res[1]) <= 3 * max(sigma_p3, math.sqrt(2) * e_h)
    vert = abs(res[2]) <= 3 * max(sigma_p3, math.sqrt(2) * e_v)
    return horiz and vert


class GnssG2Gate(unittest.TestCase):
    def test_vertical_noise_within_reported_uncertainty_passes(self):
        self.assertTrue(g2_pass([0.0, 0.0, 2.0], 0.1, 2.0, 0.2))

    def test_horizontal_ramp_still_rejected(self):
        self.assertFalse(g2_pass([1.0, 0.0, 0.0], 0.1, 2.0, 0.2))

    def test_vertical_ramp_beyond_reported_uncertainty_rejected(self):
        self.assertFalse(g2_pass([0.0, 0.0, 9.0], 0.1, 2.0, 0.2))

    def test_must_fail_horizontal_floor_on_3d_residual(self):
        self.assertFalse(g2_pass([0.0, 0.0, 2.0], 0.1, 2.0, 0.2, split=False))


if __name__ == '__main__':
    unittest.main()
