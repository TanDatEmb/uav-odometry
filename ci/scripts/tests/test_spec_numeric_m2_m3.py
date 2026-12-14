"""Numeric checks for M2/M3 of docs/spec/architecture_rev126.md (ADR-0005): discrete Jacobian and
process noise, covariance reset, L7 attitude/accelerometer-bias correlation, IMU gap sub-steps, O6 bias mask.
Run: python3 -m unittest discover -s ci/scripts/tests"""
import math
import unittest

import numpy as np

DT = 0.005
G = np.array([0.0, 0.0, -9.787])
H = 1e-6  # finite-difference step
TOL = 1e-6


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], dtype=float)


def exp_so3(p):
    a, k = np.linalg.norm(p), skew(p)
    if a < 1e-12:
        return np.eye(3) + k
    return np.eye(3) + math.sin(a) / a * k + (1 - math.cos(a)) / a**2 * k @ k


def log_so3(r):
    a = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    w = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return w / 2 if a < 1e-9 else a / (2 * math.sin(a)) * w


def jr(p):
    a, k = np.linalg.norm(p), skew(p)
    if a < 1e-9:
        return np.eye(3) - k / 2
    return np.eye(3) - (1 - math.cos(a)) / a**2 * k + (a - math.sin(a)) / a**3 * k @ k


R0 = exp_so3(np.array([0.4, -0.3, 1.1]))
P0, V0 = np.array([1.0, -2.0, 3.0]), np.array([8.0, -3.0, 1.0])
W = np.array([3.0, -2.0, 3.5])  # about 5 rad/s
A = np.array([3.0, -2.0, 11.0])


def step(r, p, v, bg, ba, w_m, a_m, dt):
    acc = r @ (a_m - ba) + G
    return r @ exp_so3((w_m - bg) * dt), p + v * dt + 0.5 * acc * dt * dt, v + acc * dt


def discrete_error(dx, noise):
    """Error at k+1 (theta, p, v, bg, ba) for an error dx and sample noise at k."""
    zero = np.zeros(3)
    base = step(R0, P0, V0, zero, zero, W, A, DT)
    out = step(R0 @ exp_so3(dx[0:3]), P0 + dx[3:6], V0 + dx[6:9], dx[9:12], dx[12:15],
               W - noise[0:3], A - noise[3:6], DT)
    return np.r_[log_so3(base[0].T @ out[0]), out[1] - base[1], out[2] - base[2], dx[9:15]]


def phi_formula():
    """The formulas written in M3."""
    theta = W * DT
    phi = np.eye(15)
    phi[0:3, 0:3], phi[0:3, 9:12] = exp_so3(-theta), -jr(theta) * DT
    phi[3:6, 0:3], phi[3:6, 6:9] = -0.5 * R0 @ skew(A) * DT**2, np.eye(3) * DT
    phi[3:6, 12:15] = -0.5 * R0 * DT**2
    phi[6:9, 0:3], phi[6:9, 12:15] = -R0 @ skew(A) * DT, -R0 * DT
    return phi


def continuous_f(r, w, a):
    f = np.zeros((15, 15))
    f[0:3, 0:3], f[0:3, 9:12], f[3:6, 6:9] = -skew(w), -np.eye(3), np.eye(3)
    f[6:9, 0:3], f[6:9, 12:15] = -r @ skew(a), -r
    return f


def process_noise(f, dt):
    """Q_d of M3. Noise densities are of the order of a MEMS IMU; only their ratios matter."""
    n = np.diag(np.repeat([1e-8, 0.0, 1e-6, 1e-10, 1e-8], 3))  # theta, p, v, bg, ba
    return n * dt + (f @ n + n @ f.T) * dt**2 / 2 + f @ n @ f.T * dt**3 / 3


def numeric_jacobian(fn, n):
    return np.column_stack([(fn(e * H) - fn(-e * H)) / (2 * H) for e in np.eye(n)])


class DiscreteJacobianTest(unittest.TestCase):
    def test_phi_matches_finite_differences(self):
        fd_phi = numeric_jacobian(lambda d: discrete_error(d, np.zeros(6)), 15)
        self.assertLess(np.abs(phi_formula() - fd_phi).max(), TOL)

    def test_must_fail_first_order_identity_plus_f_dt(self):
        f = continuous_f(R0, W, A)
        fd_phi = numeric_jacobian(lambda d: discrete_error(d, np.zeros(6)), 15)
        self.assertGreater(np.abs(np.eye(15) + f * DT - fd_phi).max(), TOL)


class SplitIntervalTest(unittest.TestCase):
    """Inserting a time stamp inside an IMU interval must not change the covariance."""

    def one_and_two_steps(self, noise_of):
        f = continuous_f(R0, np.zeros(3), A)
        phi = np.eye(15) + f * DT / 2 + f @ f * (DT / 2)**2 / 2
        half = noise_of(f, DT / 2)
        return noise_of(f, DT), phi @ half @ phi.T + half

    def worst_relative_difference(self, noise_of):
        one, two = self.one_and_two_steps(noise_of)
        scale = np.sqrt(np.outer(np.diag(two), np.diag(two)))
        used = scale > 0
        return (np.abs(one - two)[used] / scale[used]).max()

    def test_split_interval_gives_the_same_covariance(self):
        self.assertLess(self.worst_relative_difference(process_noise), 1e-2)
        one, two = self.one_and_two_steps(process_noise)
        for i, j in ((6, 6), (3, 6), (0, 6)):  # vv, pv, theta-v
            self.assertAlmostEqual(one[i, j] / two[i, j], 1.0, delta=1e-3)

    def test_must_fail_independent_sample_noise_per_sub_step(self):
        def per_sample(f, dt):  # G_d (Q_c / dt) G_d^T on the accelerometer chain
            g = np.zeros((15, 3))
            g[3:6], g[6:9] = -0.5 * R0 * dt**2, -R0 * dt
            return g @ g.T * 1e-6 / dt
        one, two = self.one_and_two_steps(per_sample)
        self.assertAlmostEqual(one[3, 3] / two[3, 3], 0.8, delta=0.01)  # q dt^3/4 against 5 q dt^3/16


class ResetTest(unittest.TestCase):
    INJECTED = np.array([0.04, -0.05, 0.028])  # 0.07 rad

    def reset_fd(self):
        """Error left after injecting the estimate, as a function of the error before."""
        d = self.INJECTED
        return numeric_jacobian(lambda e: log_so3(exp_so3(-d) @ exp_so3(d + e)), 3)

    def test_reset_is_right_jacobian(self):
        self.assertLess(np.abs(jr(self.INJECTED) - self.reset_fd()).max(), TOL)

    def test_must_fail_first_order_reset(self):
        first = np.eye(3) - skew(self.INJECTED) / 2
        self.assertGreater(np.abs(first - self.reset_fd()).max(), TOL)


class AlignmentCorrelationTest(unittest.TestCase):
    """L7: the accelerometer bias tilts the initial attitude, so the two errors are correlated."""
    GAMMA = 9.787

    def attitude(self, f):
        u = f / np.linalg.norm(f)
        pitch = math.atan2(-u[0], math.hypot(u[1], u[2]))
        roll = math.atan2(u[1], u[2])
        return exp_so3(np.array([0, pitch, 0])) @ exp_so3(np.array([roll, 0, 0]))

    def tilt_error_per_bias(self):
        true = exp_so3(np.array([0, -0.2, 0])) @ exp_so3(np.array([0.3, 0, 0]))  # yaw 0, as L7 sets it
        n = true.T @ np.array([0.0, 0.0, 1.0])

        def error(bias):  # theta error (true minus estimate) caused by a true bias, yaw removed
            est = self.attitude(true.T @ np.array([0.0, 0.0, self.GAMMA]) + bias)
            e = log_so3(est.T @ true)
            return e - n * (n @ e)
        return n, numeric_jacobian(error, 3)

    def test_cross_covariance_formula(self):
        n, fd = self.tilt_error_per_bias()
        self.assertLess(np.abs(skew(n) / self.GAMMA - fd).max(), TOL)

    def test_must_fail_block_diagonal_and_wrong_sign(self):
        n, fd = self.tilt_error_per_bias()
        self.assertGreater(np.abs(fd).max(), TOL)
        self.assertGreater(np.abs(-skew(n) / self.GAMMA - fd).max(), TOL)


class ImuGapTest(unittest.TestCase):
    """A 100 ms gap at 10 m/s: sub-steps of at most 5 ms move the state, skipping does not."""
    GAP = 0.1

    def propagate(self, gap_s):
        n = math.ceil(gap_s / DT - 1e-9)
        state = (np.eye(3), np.zeros(3), np.array([10.0, 0.0, 0.0]))
        for _ in range(n):
            state = step(*state, np.zeros(3), np.zeros(3), np.zeros(3), -G, gap_s / n)
        return n, state

    def test_sub_steps_cover_the_gap(self):
        n, (_, p, _) = self.propagate(self.GAP)
        self.assertEqual(n, 20)
        self.assertLess(np.abs(p - [1.0, 0.0, 0.0]).max(), 1e-9)

    def test_must_fail_skipping_the_gap(self):
        self.assertGreater(np.linalg.norm(np.zeros(3) - self.propagate(self.GAP)[1][1]), 0.9)


class SaturationMaskTest(unittest.TestCase):
    """O6: bias rows of the gain are zeroed and the covariance is updated in Joseph form."""

    def update(self, masked):
        rng = np.random.default_rng(3)
        m = rng.normal(size=(15, 15))
        p = m @ m.T + np.eye(15)
        h, r = rng.normal(size=(6, 15)), np.eye(6)
        k = p @ h.T @ np.linalg.inv(h @ p @ h.T + r)
        if masked:
            k[9:12] = 0.0
        i_kh = np.eye(15) - k @ h
        return k @ rng.normal(size=6), i_kh @ p @ i_kh.T + k @ r @ k.T

    def test_gyro_bias_frozen_and_covariance_positive_definite(self):
        dx, p = self.update(masked=True)
        self.assertEqual(np.abs(dx[9:12]).max(), 0.0)
        self.assertLess(np.abs(p - p.T).max(), 1e-9)
        self.assertGreater(np.linalg.eigvalsh((p + p.T) / 2).min(), 0.0)

    def test_must_fail_without_the_mask(self):
        self.assertGreater(np.abs(self.update(masked=False)[0][9:12]).max(), 1e-3)


if __name__ == '__main__':
    unittest.main()
