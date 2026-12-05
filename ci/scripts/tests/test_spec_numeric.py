"""Numeric checks for formulas in docs/spec/architecture_rev126.md (AGENTS.md: every formula ships
with a numeric check). Pure Python so it runs wherever L0 runs.
Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import random
import unittest


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def matvec(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def skew(v):
    return [[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]]


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def exp_so3(w):
    th = norm(w)
    k = skew(w)
    k2 = matmul(k, k)
    if th < 1e-12:
        a, b = 1.0, 0.5
    else:
        a, b = math.sin(th) / th, (1.0 - math.cos(th)) / th ** 2
    eye = [[1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]
    return [[eye[i][j] + a * k[i][j] + b * k2[i][j] for j in range(3)] for i in range(3)]


def rand_rot(rng):
    return exp_so3([rng.uniform(-math.pi, math.pi) / math.sqrt(3) for _ in range(3)])


def rand_vec(rng, s):
    return [rng.gauss(0.0, s) for _ in range(3)]


# M10, ENU lock estimate
def psi_lock(pairs, horizontal=True):
    num = sum(o[0] * e[1] - o[1] * e[0] for o, e in pairs)
    dims = 2 if horizontal else 3
    den = sum(sum(o[i] * e[i] for i in range(dims)) for o, e in pairs)
    return math.atan2(num, den)


class EnuLockYaw(unittest.TestCase):
    def test_climbing_flight_recovers_true_yaw(self):
        v_o, v_e = [3.0, 0.0, 3.0], [0.0, 3.0, 3.0]
        self.assertAlmostEqual(psi_lock([(v_o, v_e)]), math.pi / 2, places=12)

    def test_must_fail_3d_dot_product_biases_yaw(self):
        v_o, v_e = [3.0, 0.0, 3.0], [0.0, 3.0, 3.0]
        self.assertAlmostEqual(psi_lock([(v_o, v_e)], horizontal=False), math.pi / 4, places=12)

    def test_random_climbs_and_descents(self):
        rng = random.Random(1)
        for _ in range(2000):
            truth = rng.uniform(-math.pi, math.pi)
            pairs = []
            for _ in range(10):
                v_o = [rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(-5, 5)]
                pairs.append((v_o, matvec(rz(truth), v_o)))
            err = math.remainder(psi_lock(pairs) - truth, 2 * math.pi)
            self.assertLess(abs(err), 1e-9)


# M10, p_f correction at ENU lock keeps the GNSS antenna position
def antenna(psi_f, p_f, p, rot, lg):
    return add(matvec(rz(psi_f), add(p, matvec(rot, lg))), p_f)


def corrected_p_f(p_f, psi_old, psi_new, p, rot, lg, keep_antenna=True):
    arm = add(p, matvec(rot, lg)) if keep_antenna else p
    return add(p_f, sub(matvec(rz(psi_old), arm), matvec(rz(psi_new), arm)))


class EnuLockAntenna(unittest.TestCase):
    def test_antenna_position_unchanged(self):
        rng = random.Random(2)
        for _ in range(2000):
            psi_old, psi_new = rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
            p, p_f, lg, rot = rand_vec(rng, 50), rand_vec(rng, 50), rand_vec(rng, 1), rand_rot(rng)
            new = corrected_p_f(p_f, psi_old, psi_new, p, rot, lg)
            jump = norm(sub(antenna(psi_new, new, p, rot, lg), antenna(psi_old, p_f, p, rot, lg)))
            self.assertLess(jump, 1e-9)

    def test_must_fail_imu_position_branch_moves_antenna(self):
        eye = exp_so3([0.0, 0.0, 0.0])
        p, p_f, lg = [0.0] * 3, [0.0] * 3, [1.0, 0.0, 0.0]
        new = corrected_p_f(p_f, 0.0, math.pi / 2, p, eye, lg, keep_antenna=False)
        jump = norm(sub(antenna(math.pi / 2, new, p, eye, lg), antenna(0.0, p_f, p, eye, lg)))
        self.assertAlmostEqual(jump, math.sqrt(2), places=12)


# M10, EV position covariance through the body extrinsic: p_B = p + R l_B, R = R_hat Exp(dtheta)
def body_position(p, rot, lb, dtheta, dp):
    return add(add(p, dp), matvec(matmul(rot, exp_so3(dtheta)), lb))


def jac_body_position(rot, lb):
    """3x6 Jacobian over (dtheta, dp), state order of M1."""
    j_th = [[-x for x in row] for row in matmul(rot, skew(lb))]
    return [j_th[i] + [1.0 if i == j else 0.0 for j in range(3)] for i in range(3)]


def propagate(jac, cov):
    n = len(cov)
    jc = [[sum(jac[i][k] * cov[k][j] for k in range(n)) for j in range(n)] for i in range(3)]
    return [[sum(jc[i][k] * jac[j][k] for k in range(n)) for j in range(3)] for i in range(3)]


class EvBodyPositionCovariance(unittest.TestCase):
    def test_jacobian_matches_finite_difference(self):
        rng = random.Random(3)
        h = 1e-6
        for _ in range(200):
            p, lb, rot = rand_vec(rng, 10), rand_vec(rng, 0.5), rand_rot(rng)
            jac = jac_body_position(rot, lb)
            base = body_position(p, rot, lb, [0.0] * 3, [0.0] * 3)
            for k in range(6):
                d = [0.0] * 6
                d[k] = h
                plus = body_position(p, rot, lb, d[:3], d[3:])
                d[k] = -h
                minus = body_position(p, rot, lb, d[:3], d[3:])
                for i in range(3):
                    fd = (plus[i] - minus[i]) / (2 * h)
                    self.assertLess(abs(fd - jac[i][k]), 1e-6)
            self.assertEqual(len(base), 3)

    def test_lever_arm_adds_attitude_variance(self):
        eye = exp_so3([0.0, 0.0, 0.0])
        cov = [[0.0] * 6 for _ in range(6)]
        cov[2][2] = 0.01
        for k in range(3, 6):
            cov[k][k] = 1e-6
        full = propagate(jac_body_position(eye, [0.5, 0.0, 0.0]), cov)
        self.assertAlmostEqual(full[1][1], 0.002501, places=12)

    def test_must_fail_pp_block_only_understates(self):
        eye = exp_so3([0.0, 0.0, 0.0])
        cov = [[0.0] * 6 for _ in range(6)]
        cov[2][2] = 0.01
        for k in range(3, 6):
            cov[k][k] = 1e-6
        full = propagate(jac_body_position(eye, [0.5, 0.0, 0.0]), cov)
        old_formula_yy = cov[4][4]  # previous M10: Sigma_p = P_pp
        self.assertGreater(full[1][1] - old_formula_yy, 0.0024)


if __name__ == '__main__':
    unittest.main()
