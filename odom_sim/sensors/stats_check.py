"""Independent check of logged sensor errors against a configuration (spec row "Mô phỏng cảm
biến", N7). Uses only the logged samples minus truth, never the generator code.

The 10 % limit is that spec row's criterion, not an M15 parameter. A log too short to give a
standard error of about 2.5 % is refused, so a pass or a fail is not sampling luck.
"""
import math

import numpy as np

REL_TOL = 0.10
MIN_EFFECTIVE_SAMPLES = 800  # 1 / sqrt(2 * 800) = 2.5 %


def allan_deviation(samples: np.ndarray, rate_hz: float, tau_s: float) -> np.ndarray:
    """Overlapping Allan deviation of each column at `tau_s`."""
    m = round(rate_hz * tau_s)
    if m < 1 or len(samples) < (MIN_EFFECTIVE_SAMPLES + 1) * m:
        raise ValueError(f'log of {len(samples)} samples is too short for tau {tau_s} s')
    theta = np.concatenate([np.zeros((1, samples.shape[1])), np.cumsum(samples, axis=0)])
    second = theta[2 * m:] - 2.0 * theta[m:-m] + theta[:-2 * m]
    return np.sqrt(np.mean(second**2, axis=0) / 2.0) / m


def _compare(name: str, got: np.ndarray, want: np.ndarray) -> list[str]:
    return [f'{name} axis {i}: {g:.6g}, configured {w:.6g}'
            for i, (g, w) in enumerate(zip(got, want)) if not abs(g - w) <= REL_TOL * abs(w)]


def check_white_noise(error: np.ndarray, sigma, rate_hz: float, tau_s: float) -> list[str]:
    """`sigma` is the configured per-sample sigma of white noise sampled at `rate_hz`."""
    want = np.broadcast_to(sigma, error.shape[1]) / math.sqrt(rate_hz * tau_s)
    return _compare('Allan deviation', allan_deviation(error, rate_hz, tau_s), want)


def check_gauss_markov(error: np.ndarray, sigma, tau_s: float, rate_hz: float) -> list[str]:
    """Stationary sigma and lag-1 correlation of a first-order Gauss-Markov error."""
    a = math.exp(-1.0 / (rate_hz * tau_s))
    if len(error) * (1.0 - a * a) / (1.0 + a * a) < MIN_EFFECTIVE_SAMPLES:
        raise ValueError(f'log of {len(error)} samples is too short for tau {tau_s} s')
    centred = error - error.mean(axis=0)
    lag1 = np.sum(centred[1:] * centred[:-1], axis=0) / np.sum(centred**2, axis=0)
    return (_compare('sigma', centred.std(axis=0), np.broadcast_to(sigma, error.shape[1]))
            + _compare('lag-1 correlation', lag1, np.full(error.shape[1], a)))


def check_sigma(error: np.ndarray, sigma) -> list[str]:
    """Standard deviation of each column of a white error."""
    if len(error) < MIN_EFFECTIVE_SAMPLES:
        raise ValueError(f'log of {len(error)} samples is too short')
    return _compare('sigma', error.std(axis=0), np.broadcast_to(sigma, error.shape[1]))
