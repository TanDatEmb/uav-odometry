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


# M9, ToF range from the sensor origin p + R l_S along the beam R R_S^I b_S to flat terrain z_t
def range_model(p, rot, ls, beam_body, z_t, with_offset=True):
    beam = matvec(rot, beam_body)
    c = -beam[2]
    height = p[2] + (matvec(rot, ls)[2] if with_offset else 0.0) - z_t
    return height / c


def range_ray_plane(p, rot, ls, beam_body, z_t):
    origin = add(p, matvec(rot, ls))
    beam = matvec(rot, beam_body)
    return (z_t - origin[2]) / beam[2]


class TofRangeModel(unittest.TestCase):
    def pitch(self, a):
        c, s = math.cos(a), math.sin(a)
        return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]

    def test_offset_sensor_matches_ray_plane_geometry(self):
        rng = random.Random(4)
        for _ in range(2000):
            rot = exp_so3([rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-3, 3)])
            p = [rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(1, 30)]
            ls, z_t = rand_vec(rng, 0.3), rng.uniform(-2, 0.5)
            d = range_model(p, rot, ls, [0.0, 0.0, -1.0], z_t)
            self.assertLess(abs(d - range_ray_plane(p, rot, ls, [0.0, 0.0, -1.0], z_t)), 1e-9)

    def test_review_example(self):
        rot = self.pitch(math.radians(30))
        d = range_model([0.0, 0.0, 2.0], rot, [0.5, 0.0, 0.0], [0.0, 0.0, -1.0], 0.0)
        self.assertAlmostEqual(d, 1.75 / math.cos(math.radians(30)), places=12)

    def test_must_fail_imu_height_only(self):
        rot = self.pitch(math.radians(30))
        old = range_model([0.0, 0.0, 2.0], rot, [0.5, 0.0, 0.0], [0.0, 0.0, -1.0], 0.0, False)
        true = range_ray_plane([0.0, 0.0, 2.0], rot, [0.5, 0.0, 0.0], [0.0, 0.0, -1.0], 0.0)
        self.assertGreater(abs(old - true), 0.28)


# M9, terrain reset of the covariance row and column of z_t
def terrain_reset(cov, idx, var):
    out = [row[:] for row in cov]
    for j in range(len(out)):
        out[idx][j] = 0.0
        out[j][idx] = 0.0
    out[idx][idx] = var
    return out


def is_psd_symmetric(m):
    n = len(m)
    if any(abs(m[i][j] - m[j][i]) > 1e-15 for i in range(n) for j in range(n)):
        return False
    a = [row[:] for row in m]  # Cholesky with tolerance
    for j in range(n):
        d = a[j][j] - sum(a[j][k] ** 2 for k in range(j))
        if d < -1e-12:
            return False
        d = math.sqrt(max(d, 0.0))
        a[j][j] = d
        for i in range(j + 1, n):
            a[i][j] = 0.0 if d == 0.0 else (a[i][j] - sum(a[i][k] * a[j][k] for k in range(j))) / d
    return True


class TerrainReset(unittest.TestCase):
    def random_cov(self, rng, n):
        g = [[rng.gauss(0, 1) for _ in range(n)] for _ in range(n)]
        return [[sum(g[i][k] * g[j][k] for k in range(n)) for j in range(n)] for i in range(n)]

    def test_reset_keeps_symmetric_psd_and_variance(self):
        rng = random.Random(5)
        for _ in range(200):
            cov = terrain_reset(self.random_cov(rng, 6), 5, 0.04)
            self.assertTrue(is_psd_symmetric(cov))
            self.assertEqual(cov[5][5], 0.04)
            self.assertTrue(all(cov[5][j] == 0.0 == cov[j][5] for j in range(5)))

    def test_must_fail_row_only_clear(self):
        cov = self.random_cov(random.Random(6), 6)
        cov[5][5] = 0.04
        for j in range(6):
            cov[5][j] = 0.0  # previous wording: P_zt,. <- 0 after setting the variance
        self.assertEqual(cov[5][5], 0.0)
        self.assertFalse(is_psd_symmetric(cov))


# M10, re-entry F' keeps the yaw of Q = F T(x-) T(x+)^-1 and recomputes the translation
def compose(a, b):
    return (matmul(a[0], b[0]), add(matvec(a[0], b[1]), a[1]))


def inverse(a):
    rt = [[a[0][j][i] for j in range(3)] for i in range(3)]
    return (rt, [-x for x in matvec(rt, a[1])])


def reentry_frame(f, t_minus, t_plus, t_bi, recompute=True):
    q = compose(compose(f, t_minus), inverse(t_plus))
    r_new = rz(math.atan2(q[0][1][0], q[0][0][0]))
    if not recompute:
        return (r_new, q[1])
    p_pub = compose(compose(f, t_minus), t_bi)[1]
    return (r_new, sub(p_pub, matvec(r_new, compose(t_plus, t_bi)[1])))


def published_position(f, t_io, t_bi):
    return compose(compose(f, t_io), t_bi)[1]


class ReentryFrame(unittest.TestCase):
    def pitch(self, a):
        c, s = math.cos(a), math.sin(a)
        return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]

    def test_random_tilted_updates_keep_published_position(self):
        rng = random.Random(7)
        for _ in range(2000):
            f = (rz(rng.uniform(-math.pi, math.pi)), rand_vec(rng, 20))
            r_minus = rand_rot(rng)
            t_minus = (r_minus, rand_vec(rng, 200))
            t_plus = (matmul(r_minus, exp_so3(rand_vec(rng, 0.02))),
                      add(t_minus[1], rand_vec(rng, 0.3)))
            t_bi = (exp_so3(rand_vec(rng, 0.1)), rand_vec(rng, 0.3))
            f_new = reentry_frame(f, t_minus, t_plus, t_bi)
            jump = norm(sub(published_position(f_new, t_plus, t_bi),
                            published_position(f, t_minus, t_bi)))
            self.assertLess(jump, 1e-9)
            self.assertAlmostEqual(f_new[0][2][2], 1.0, places=12)  # yaw only

    def test_must_fail_projected_translation_jumps(self):
        eye = exp_so3([0.0, 0.0, 0.0])
        f, t_bi = (eye, [0.0] * 3), (eye, [0.0] * 3)
        t_minus = (eye, [100.0, 0.0, 0.0])
        t_plus = (self.pitch(math.radians(1)), [100.0, 0.0, 0.0])
        old = reentry_frame(f, t_minus, t_plus, t_bi, recompute=False)
        jump = norm(sub(published_position(old, t_plus, t_bi), [100.0, 0.0, 0.0]))
        self.assertAlmostEqual(jump, 1.7453, places=3)


if __name__ == '__main__':
    unittest.main()
