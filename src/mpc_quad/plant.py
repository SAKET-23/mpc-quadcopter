"""Ports nonlinear_drone_model.m."""
import numpy as np
from scipy.integrate import solve_ivp

from .params import QuadParams


def dynamics(state, U, omega_total, p: QuadParams):
    u, v, w, P, q, r, x, y, z, phi, th, psi = state
    U1, U2, U3, U4 = U
    sph, cph, sth, cth, sps, cps = np.sin(phi), np.cos(phi), np.sin(th), np.cos(th), np.sin(psi), np.cos(psi)
    R = np.array([
        [cth * cps, sph * sth * cps - cph * sps, cph * sth * cps + sph * sps],
        [cth * sps, sph * sth * sps + cph * cps, cph * sth * sps - sph * cps],
        [-sth, sph * cth, cph * cth]])
    T = np.array([
        [1, sph * np.tan(th), cph * np.tan(th)],
        [0, cph, -sph],
        [0, sph / cth, cph / cth]])
    vel, rates = np.array([u, v, w]), np.array([P, q, r])
    return np.concatenate((
        [v * r - w * q + p.g * sth,
         w * P - u * r - p.g * cth * sph,
         u * q - v * P - p.g * cth * cph + U1 / p.m,
         q * r * (p.Iy - p.Iz) / p.Ix - p.Jtp / p.Ix * q * omega_total + U2 / p.Ix,
         P * r * (p.Iz - p.Ix) / p.Iy + p.Jtp / p.Iy * P * omega_total + U3 / p.Iy,
         P * q * (p.Ix - p.Iy) / p.Iz + U4 / p.Iz],
        R @ vel, T @ rates))


def step(state, U, omega_total, p: QuadParams, Ts):
    sol = solve_ivp(lambda t, s: dynamics(s, U, omega_total, p), (0, Ts), state,
                    method="RK45", rtol=1e-3, atol=1e-6, max_step=Ts / 10)  # ode45 default MaxStep
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.y[:, -1]
