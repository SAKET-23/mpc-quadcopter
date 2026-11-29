"""Outer-loop position controller (port of pos_controller.m)."""
import numpy as np

from mpc_quad.params import QuadParams


def _gains(poles):
    p1, p2 = poles
    return (p1 - (p1 + p2) / 2) ** 2 - (p1 + p2) ** 2 / 4, p1 + p2  # k1 = -p1*p2, k2 = p1+p2


def position_control(ref, state, p, poles=(-1.0, -2.0)):
    x, y, z, xd, yd, zd, xdd, ydd, zdd, psi_ref = ref
    u, v, w, x_, y_, z_, phi, theta, psi = state[[0, 1, 2, 6, 7, 8, 9, 10, 11]]
    sp, cp, st, ct_, ss, cs = np.sin(phi), np.cos(phi), np.sin(theta), np.cos(theta), np.sin(psi), np.cos(psi)
    R = np.array([
        [ct_ * cs, sp * st * cs - cp * ss, cp * st * cs + sp * ss],
        [ct_ * ss, sp * st * ss + cp * cs, cp * st * ss - sp * cs],
        [-st, sp * ct_, cp * ct_],
    ])
    vel = R @ np.array([u, v, w])
    k1, k2 = _gains(poles)
    vx = xdd - (k1 * (x - x_) + k2 * (xd - vel[0]))
    vy = ydd - (k1 * (y - y_) + k2 * (yd - vel[1]))
    vz = zdd - (k1 * (z - z_) + k2 * (zd - vel[2]))

    a, b = vx / (vz + p.g), vy / (vz + p.g)
    c, d = np.cos(psi_ref), np.sin(psi_ref)
    theta_ref = np.arctan(a * c + b * d)

    # MATLAB rem() truncates toward zero, so negative psi_ref gets +n, not -n
    n = np.floor(abs(psi_ref) / (2 * np.pi)) * 2 * np.pi
    s = abs(psi_ref - n if psi_ref >= 0 else psi_ref + n)
    if s < np.pi / 4 or s > 7 * np.pi / 4 or 3 * np.pi / 4 < s < 5 * np.pi / 4:
        tan_phi = np.cos(theta_ref) * (np.tan(theta_ref) * d - b) / c
    else:
        tan_phi = np.cos(theta_ref) * (a - np.tan(theta_ref) * c) / d
    phi_ref = np.arctan(tan_phi)
    U1 = (vz + p.g) * p.m / (np.cos(phi_ref) * np.cos(theta_ref))
    return float(phi_ref), float(theta_ref), float(U1)
