"""Attitude LPV model (port of LPV_cont_discrete.m, forward-Euler discretisation)."""
import numpy as np


def attitude_lpv(state, omega_total, p, Ts):
    phi, theta = state[9], state[10]
    rates = state[3:6]
    sp, cp, tt, st = np.sin(phi), np.cos(phi), np.tan(theta), 1 / np.cos(theta)
    T = np.array([[1, sp * tt, cp * tt], [0, cp, -sp], [0, sp * st, cp * st]])
    phi_dot, theta_dot, psi_dot = T @ rates

    A = np.zeros((6, 6))
    A[0, 1] = A[2, 3] = A[4, 5] = 1
    A[1, 3] = -omega_total * p.Jtp / p.Ix
    A[1, 5] = theta_dot * (p.Iy - p.Iz) / p.Ix
    A[3, 1] = omega_total * p.Jtp / p.Iy
    A[3, 5] = phi_dot * (p.Iz - p.Ix) / p.Iy
    A[5, 1] = (theta_dot / 2) * (p.Ix - p.Iy) / p.Iz
    A[5, 3] = (phi_dot / 2) * (p.Ix - p.Iy) / p.Iz
    B = np.zeros((6, 3))
    B[1, 0], B[3, 1], B[5, 2] = 1 / p.Ix, 1 / p.Iy, 1 / p.Iz
    C = np.zeros((3, 6))
    C[0, 0] = C[1, 2] = C[2, 4] = 1

    x_att = np.array([phi, phi_dot, theta, theta_dot, state[11], psi_dot])
    return np.eye(6) + Ts * A, Ts * B, C, np.zeros((3, 3)), x_att
