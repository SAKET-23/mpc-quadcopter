import numpy as np

from mpc_quad.params import HUMMINGBIRD as P
from mpc_quad.plant import dynamics, step


def test_hover_stays():
    s0 = np.zeros(12)
    s = step(s0, [P.m * P.g, 0, 0, 0], 0.0, P, 0.1)
    assert np.allclose(s, s0, atol=1e-9)


def test_free_fall():
    assert np.isclose(dynamics(np.zeros(12), [0, 0, 0, 0], 0.0, P)[2], -P.g)


def test_roll_torque():
    assert np.isclose(dynamics(np.zeros(12), [0, 0.01, 0, 0], 0.0, P)[3], 0.01 / P.Ix)
