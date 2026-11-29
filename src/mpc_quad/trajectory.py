"""Ports trajectory_generator.m and the time grid / constants of MAIN_LPV_MPC_drone.m."""
from dataclasses import dataclass

import numpy as np

from .params import MPCConfig

R_, F_, H_I, H_F = 2.0, 0.025, 2.0, 5.0  # MAIN lines 30-33


@dataclass
class Trajectory:
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    z: np.ndarray
    xd: np.ndarray
    yd: np.ndarray
    zd: np.ndarray
    xdd: np.ndarray
    ydd: np.ndarray
    zdd: np.ndarray
    psi: np.ndarray


def _round8(a):
    # MATLAB round() is half away from zero, numpy's is half-to-even
    return np.sign(a) * np.floor(np.abs(a) * 1e8 + 0.5) / 1e8


def _diff0(a):
    # [a(2)-a(1), a(2:end)-a(1:end-1)]  (first sample duplicated, .m lines 34-36, 43-45)
    return np.concatenate(([a[1] - a[0]], a[1:] - a[:-1]))


def generate(traj_id: int, t_end: float = 100.0, dt: float = 0.4) -> Trajectory:
    cfg = MPCConfig()
    k = 1 / (cfg.Ts * cfg.inner_steps)  # derivative scaling = 1/outer period
    # MATLAB 0:dt:t_end; add half step so the endpoint is included
    t = np.arange(0, t_end + dt / 2, dt)
    r, alpha, dh = R_, 2 * np.pi * F_ * t, H_F - H_I
    z = H_I + dh / t[-1] * t
    if traj_id == 1:
        x, y = r * np.cos(alpha), r * np.sin(alpha)
    elif traj_id == 2:
        x, y = (r / 10 * t + 2) * np.cos(alpha), (r / 10 * t + 2) * np.sin(alpha)
    elif traj_id == 3:
        x, y = 2 * t / 20 + 1, 2 * t / 20 - 2
    elif traj_id == 4:
        x, y = r * np.cos(alpha), 2 * t
    else:
        x, y = r * np.cos(alpha), r * np.sin(alpha)
        z = H_I + 50 * dh / t[-1] * np.sin(t)

    dx, dy, dz = _diff0(x), _diff0(y), _diff0(z)
    xd, yd, zd = (_round8(d * k) for d in (dx, dy, dz))
    xdd, ydd, zdd = (_round8(_diff0(v) * k) for v in (xd, yd, zd))

    psi = np.empty(len(t))
    psi[0] = np.arctan2(y[0], x[0]) + np.pi / 2
    psi[1:] = np.arctan2(dy[1:], dx[1:])
    dpsi = np.diff(psi)
    dpsi = np.where(dpsi < -np.pi, dpsi + 2 * np.pi, np.where(dpsi > np.pi, dpsi - 2 * np.pi, dpsi))
    psi_int = _round8(psi[0] + np.concatenate(([0.0], np.cumsum(dpsi))))
    return Trajectory(t, x, y, z, xd, yd, zd, xdd, ydd, zdd, psi_int)
