import numpy as np

from mpc_quad.params import HUMMINGBIRD as H, MPCConfig


def test_values():
    assert (H.Ix, H.Iy, H.Iz, H.m, H.g, H.Jtp, H.l) == (0.0034, 0.0034, 0.006, 0.698, 9.81, 1.302e-6, 0.171)
    assert np.isclose(H.ct, 7.6184e-8 * (60 / (2 * np.pi)) ** 2)
    assert np.isclose(H.cq, 2.6839e-9 * (60 / (2 * np.pi)) ** 2)
    assert np.isclose(H.omega_min, 110 * np.pi / 3) and np.isclose(H.omega_max, 860 * np.pi / 3)
    assert H.layout == "plus"


def test_hover_speed():
    assert np.isclose(np.sqrt(H.m * H.g / (4 * H.ct)), 496.4, atol=0.1)


def test_mpc_defaults():
    c = MPCConfig()
    assert (c.Ts, c.hz, c.inner_steps, c.poles) == (0.1, 4, 4, (-1.0, -2.0))
    assert np.array_equal(c.Q, 10 * np.eye(3))
