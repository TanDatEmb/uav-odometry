"""Numeric checks for the point-noise beam direction (M5), the GNSS G2 gate (M9) and the EV heading
and velocity covariances (M10) of
docs/spec/architecture_rev126.md. Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest

from test_spec_numeric import exp_so3, matmul, matvec, rand_rot, skew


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


# M10, EV velocity of the body origin: v + R Exp(dtheta) [w - b_g - db_g]x l_B
def body_velocity(v, rot, w, lb, dth, dv, dbg):
    wx = matvec(skew([w[i] - dbg[i] for i in range(3)]), lb)
    arm = matvec(matmul(rot, exp_so3(dth)), wx)
    return [v[i] + dv[i] + arm[i] for i in range(3)]


def body_velocity_jacobian(rot, w, lb):
    """3x9 over (dtheta, dv, db_g)."""
    wl = matvec(skew(w), lb)
    j_th = [[-x for x in row] for row in matmul(rot, skew(wl))]
    j_bg = matmul(rot, skew(lb))
    return [j_th[i] + [1.0 if i == j else 0.0 for j in range(3)] + j_bg[i] for i in range(3)]


class EvBodyVelocityCovariance(unittest.TestCase):
    def test_jacobian_matches_finite_difference(self):
        rng = random.Random(17)
        h = 1e-6
        for _ in range(200):
            rot, v = rand_rot(rng), [rng.gauss(0, 5) for _ in range(3)]
            w, lb = [rng.gauss(0, 1) for _ in range(3)], [rng.gauss(0, 0.3) for _ in range(3)]
            jac = body_velocity_jacobian(rot, w, lb)
            for k in range(9):
                d = [0.0] * 9
                d[k] = h
                plus = body_velocity(v, rot, w, lb, d[:3], d[3:6], d[6:])
                d[k] = -h
                minus = body_velocity(v, rot, w, lb, d[:3], d[3:6], d[6:])
                for i in range(3):
                    self.assertLess(abs((plus[i] - minus[i]) / (2 * h) - jac[i][k]), 1e-6)

    def review_case(self):
        jac = body_velocity_jacobian(exp_so3([0.0] * 3), [0.0, 0.0, 1.0], [0.5, 0.0, 0.0])
        cov = [[0.0] * 9 for _ in range(9)]
        cov[2][2] = 0.01
        for k in range(3, 6):
            cov[k][k] = 1e-6
        full = sum(jac[0][a] * cov[a][b] * jac[0][b] for a in range(9) for b in range(9))
        return full, cov[3][3]

    def test_review_example(self):
        self.assertAlmostEqual(self.review_case()[0], 0.002501, places=12)

    def test_must_fail_pvv_only(self):
        full, old = self.review_case()
        self.assertGreater(full - old, 0.0024)


# M5, beam direction in {O} uses the attitude at t_j, the same rotation as the deskewed point
def point_variance(c, r, s_range, s_ang, s_vib, s_plane):
    return s_range ** 2 * c * c + r * r * (s_ang ** 2 + s_vib ** 2) * (1 - c * c) + s_plane ** 2


class PointNoiseBeamDirection(unittest.TestCase):
    def test_beam_matches_registered_point_geometry(self):
        rng = random.Random(18)
        for _ in range(500):
            r_tj, r_li = rand_rot(rng), rand_rot(rng)
            u = [rng.gauss(0, 1) for _ in range(3)]
            nu = math.sqrt(sum(x * x for x in u))
            u = [x / nu for x in u]
            n = [rng.gauss(0, 1) for _ in range(3)]
            nn = math.sqrt(sum(x * x for x in n))
            n = [x / nn for x in n]
            beam = matvec(matmul(r_tj, r_li), u)
            r = rng.uniform(1, 100)
            origin = [rng.gauss(0, 10) for _ in range(3)]
            point = [origin[i] + r * beam[i] for i in range(3)]
            c_geom = sum(n[i] * (point[i] - origin[i]) for i in range(3)) / r
            c_formula = sum(n[i] * beam[i] for i in range(3))
            self.assertLess(abs(c_geom - c_formula), 1e-12)

    def test_review_example(self):
        c = math.cos(0.5)
        var = point_variance(c, 100.0, 0.02, math.radians(0.15), 0.0, 0.0)
        self.assertAlmostEqual(var, 0.01606, places=5)

    def test_must_fail_scan_end_attitude(self):
        old = point_variance(1.0, 100.0, 0.02, math.radians(0.15), 0.0, 0.0)
        new = point_variance(math.cos(0.5), 100.0, 0.02, math.radians(0.15), 0.0, 0.0)
        self.assertAlmostEqual(old, 0.0004, places=12)
        self.assertGreater(new / old, 39.0)


if __name__ == '__main__':
    unittest.main()
