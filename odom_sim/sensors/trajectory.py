"""Analytic truth trajectory that every simulated sensor is generated from (WP-M0-12).

World is FrameE (ENU), body is FLU, attitude is yaw-pitch-roll (Z-Y-X). Each of x, y, z, roll,
pitch and yaw is `offset + rate t + amp sin(2 pi freq t + phase)`, so velocity, acceleration,
angular rate and angular acceleration are exact. No estimator state or measurement model is used.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Channel:
    offset: float = 0.0
    rate: float = 0.0
    amp: float = 0.0
    freq_hz: float = 0.0
    phase: float = 0.0

    def eval(self, t_s: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Value, first and second derivative."""
        w = 2.0 * math.pi * self.freq_hz
        arg = w * t_s + self.phase
        sin, cos = np.sin(arg), np.cos(arg)
        return (self.offset + self.rate * t_s + self.amp * sin,
                self.rate + self.amp * w * cos, -self.amp * w * w * sin)


@dataclass(frozen=True)
class State:
    p_in_e: np.ndarray  # (N, 3) m
    v_in_e: np.ndarray  # (N, 3) m/s
    a_in_e: np.ndarray  # (N, 3) m/s^2
    r_in_e: np.ndarray  # (N, 3, 3) body to E
    w_in_b: np.ndarray  # (N, 3) rad/s
    dw_in_b: np.ndarray  # (N, 3) rad/s^2


def _rotation(axis: int, angle: np.ndarray) -> np.ndarray:
    i, j = (axis + 1) % 3, (axis + 2) % 3
    r = np.zeros((len(angle), 3, 3))
    r[:, axis, axis] = 1.0
    r[:, i, i] = r[:, j, j] = np.cos(angle)
    r[:, j, i] = np.sin(angle)
    r[:, i, j] = -np.sin(angle)
    return r


@dataclass(frozen=True)
class Trajectory:
    x: Channel = Channel()
    y: Channel = Channel()
    z: Channel = Channel()
    roll: Channel = Channel()
    pitch: Channel = Channel()
    yaw: Channel = Channel()

    def state(self, t_s: np.ndarray) -> State:
        pos = [c.eval(t_s) for c in (self.x, self.y, self.z)]
        p, v, a = (np.stack([axis[k] for axis in pos], axis=1) for k in range(3))
        (phi, dphi, ddphi), (th, dth, ddth), (psi, dpsi, ddpsi) = (
            c.eval(t_s) for c in (self.roll, self.pitch, self.yaw))
        sp, cp, st, ct = np.sin(phi), np.cos(phi), np.sin(th), np.cos(th)
        w = np.stack([dphi - dpsi * st,
                      dth * cp + dpsi * sp * ct,
                      -dth * sp + dpsi * cp * ct], axis=1)
        dw = np.stack([
            ddphi - ddpsi * st - dpsi * ct * dth,
            ddth * cp - dth * sp * dphi + ddpsi * sp * ct + dpsi * (cp * dphi * ct - sp * st * dth),
            -ddth * sp - dth * cp * dphi + ddpsi * cp * ct + dpsi * (-sp * dphi * ct - cp * st * dth),
        ], axis=1)
        r = _rotation(2, psi) @ _rotation(1, th) @ _rotation(0, phi)
        return State(p, v, a, r, w, dw)
