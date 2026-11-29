from dataclasses import replace

import numpy as np

from mpc_quad.lpv_model import attitude_lpv

from mpc_quad.params import HUMMINGBIRD as P

TS = 0.1


def test_zero_rates():
    Ad, Bd, Cd, Dd, x_att = attitude_lpv(np.zeros(12), 0.0, P, TS)
    assert Ad.shape == (6, 6) and Bd.shape == (6, 3) and Cd.shape == (3, 6) and Dd.shape == (3, 3)
    expected = np.eye(6)
    expected[0, 1] = expected[2, 3] = expected[4, 5] = TS
    np.testing.assert_allclose(Ad, expected)
    np.testing.assert_allclose([Bd[1, 0], Bd[3, 1], Bd[5, 2]], [TS / P.Ix, TS / P.Iy, TS / P.Iz])
    assert np.count_nonzero(Bd) == 3
    np.testing.assert_allclose(Cd @ np.arange(6.0), [0, 2, 4])
    np.testing.assert_allclose(x_att, np.zeros(6))


def test_gyroscopic_and_rates():
    s = np.zeros(12); s[3:6] = [0.1, 0.2, 0.3]; s[9:12] = [0.1, 0.2, 0.3]
    Ad, _, _, _, x_att = attitude_lpv(s, 50.0, P, TS)
    phi, th = 0.1, 0.2
    T = np.array([[1, np.sin(phi) * np.tan(th), np.cos(phi) * np.tan(th)],
                  [0, np.cos(phi), -np.sin(phi)],
                  [0, np.sin(phi) / np.cos(th), np.cos(phi) / np.cos(th)]])
    pd, td, sd = T @ [0.1, 0.2, 0.3]
    np.testing.assert_allclose(x_att, [0.1, pd, 0.2, td, 0.3, sd])
    np.testing.assert_allclose(Ad[1, 3], TS * -50 * P.Jtp / P.Ix)
    np.testing.assert_allclose(Ad[1, 5], TS * td * (P.Iy - P.Iz) / P.Ix)
    np.testing.assert_allclose(Ad[3, 1], TS * 50 * P.Jtp / P.Iy)
    np.testing.assert_allclose(Ad[5, 1], TS * (td / 2) * (P.Ix - P.Iy) / P.Iz)
    np.testing.assert_allclose(Ad[3, 5], TS * pd * (P.Iz - P.Ix) / P.Iy)
    np.testing.assert_allclose(Ad[5, 3], TS * (pd / 2) * (P.Ix - P.Iy) / P.Iz)


def test_a46_a64_asymmetric_inertia():  # HUMMINGBIRD has Ix == Iy, which zeroes A64
    p = replace(P, Iy=0.005)
    s = np.zeros(12); s[3:6] = [0.1, 0.2, 0.3]
    Ad = attitude_lpv(s, 0.0, p, TS)[0]  # phi = theta = 0 so phi_dot = p = 0.1
    np.testing.assert_allclose(Ad[3, 5], TS * 0.1 * (p.Iz - p.Ix) / p.Iy)
    np.testing.assert_allclose(Ad[5, 3], TS * 0.05 * (p.Ix - p.Iy) / p.Iz)
    assert Ad[5, 3] != 0
