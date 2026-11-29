from dataclasses import replace

import numpy as np
import pytest

from mpc_quad.params import HUMMINGBIRD

def params(layout="plus"):
    return replace(HUMMINGBIRD, layout=layout)

from mpc_quad.position_controller import _gains, position_control

P = params()


def ref(x=0.0, y=0.0, z=0.0, psi=0.0):
    return np.array([x, y, z, 0, 0, 0, 0, 0, 0, psi], float)


def state(psi=0.0):
    s = np.zeros(12)
    s[11] = psi
    return s


def test_gains():
    assert _gains((-1.0, -2.0)) == (-2.0, -3.0)


def test_hover():
    phi, theta, U1 = position_control(ref(), state(), P)
    assert phi == 0 and theta == 0 and U1 == pytest.approx(P.m * P.g)


def test_positive_x_error_tilts_positive_theta():
    phi, theta, _ = position_control(ref(x=1.0), state(), P)
    assert theta > 0 and phi == pytest.approx(0, abs=1e-12)


def test_phi_branches():
    # ex=1, ey=0.5 -> a=2/g, b=1/g
    a, b = 2 / P.g, 1 / P.g
    for psi, branch in [(0.0, 1), (np.pi, 1), (np.pi / 2, 2), (-np.pi / 2, 2)]:
        phi, theta, _ = position_control(ref(1.0, 0.5, 0.0, psi), state(psi), P)
        c, d = np.cos(psi), np.sin(psi)
        assert theta == pytest.approx(np.arctan(a * c + b * d))
        t = np.tan(theta)
        tan_phi = np.cos(theta) * ((t * d - b) / c if branch == 1 else (a - t * c) / d)
        assert phi == pytest.approx(np.arctan(tan_phi))
