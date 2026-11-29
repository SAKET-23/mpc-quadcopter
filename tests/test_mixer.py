from dataclasses import replace

import numpy as np
import pytest

from mpc_quad.mixer import (X500_GEOMETRY, input_bounds, inputs_from_speeds, omega_total,
                             omega_to_actuator, speeds_from_inputs, x_allocation)

from mpc_quad.params import HUMMINGBIRD, X500

def params(layout="plus"):
    return replace(HUMMINGBIRD, layout=layout)


LAYOUTS = ["plus", "x"]


@pytest.mark.parametrize("layout", LAYOUTS)
def test_round_trip(layout):
    p = params(layout)
    rng = np.random.default_rng(0)
    for _ in range(20):
        w = rng.uniform(p.omega_min, p.omega_max, 4)
        np.testing.assert_allclose(speeds_from_inputs(inputs_from_speeds(w, p), p), w, rtol=1e-9)


@pytest.mark.parametrize("layout", LAYOUTS)
def test_hover(layout):
    p = params(layout)
    w = speeds_from_inputs(np.array([p.m * p.g, 0, 0, 0]), p)
    np.testing.assert_allclose(w, np.sqrt(p.m * p.g / (4 * p.ct)))


@pytest.mark.parametrize("layout", LAYOUTS)
def test_clipping_no_nan(layout):
    w = speeds_from_inputs(np.array([0.0, 5.0, -5.0, 3.0]), params(layout))
    assert np.all(np.isfinite(w)) and np.all(w >= 0)


def test_plus_matches_main_formulas():
    p = params()
    rng = np.random.default_rng(1)
    for _ in range(10):
        w1, w2, w3, w4 = w = rng.uniform(p.omega_min, p.omega_max, 4)
        U = [p.ct * (w1**2 + w2**2 + w3**2 + w4**2), p.ct * p.l * (w2**2 - w4**2),
             p.ct * p.l * (w3**2 - w1**2), p.cq * (-w1**2 + w2**2 - w3**2 + w4**2)]
        np.testing.assert_allclose(inputs_from_speeds(w, p), U)
        assert omega_total(w, p) == pytest.approx(w1 - w2 + w3 - w4)


def test_plus_consistent_with_x_allocation():
    p = params()
    pos = np.array([[p.l, 0], [0, p.l], [-p.l, 0], [0, -p.l]])
    spin = np.array([1, -1, 1, -1])  # implied by MAIN's U4 signs
    w = np.random.default_rng(2).uniform(p.omega_min, p.omega_max, 4)
    np.testing.assert_allclose(x_allocation(pos, spin, p.ct, p.cq) @ w**2, inputs_from_speeds(w, p))


def test_x500_geometry_signs():
    p = params("x")
    pos, spin = X500_GEOMETRY
    assert np.allclose(np.linalg.norm(pos, axis=1), X500.l)
    w = np.full(4, 500.0)
    w[0] = 600.0  # motor 0 (front-right) faster: +U2 is roll about +x (left side up) -> right side up = negative
    U = inputs_from_speeds(w, p)
    assert U[1] < 0 and U[2] < 0  # right-side-up rolls negative; front-up pitches negative about +y
    assert U[3] < 0  # CCW rotor speeds up -> CW reaction on body -> negative yaw torque


def test_input_bounds_hummingbird():
    lo, hi = input_bounds(params())
    np.testing.assert_allclose([lo[0], hi[0]], [0.3687, 22.538], rtol=1e-3)
    np.testing.assert_allclose(hi[1:3], 0.94775, rtol=1e-3)
    np.testing.assert_allclose(lo[1:3], -0.94775, rtol=1e-3)
    np.testing.assert_allclose([lo[3], hi[3]], [-0.39051, 0.39051], rtol=1e-3)


def test_x500_hover_speed():
    w = speeds_from_inputs([X500.m * X500.g, 0, 0, 0], X500)
    np.testing.assert_allclose(w, np.sqrt(X500.m * X500.g / 4 / 8.54858e-6))
    assert w[0] == pytest.approx(769.56, abs=0.1)
    lo, hi = input_bounds(X500)
    assert lo[0] < X500.m * X500.g < hi[0]


def test_x500_round_trip():
    w = np.random.default_rng(3).uniform(X500.omega_min, X500.omega_max, 4)
    np.testing.assert_allclose(speeds_from_inputs(inputs_from_speeds(w, X500), X500), w, rtol=1e-9)


def test_omega_to_actuator():
    np.testing.assert_allclose(omega_to_actuator([150, 1000, 575, 0, 2000], X500), [0, 1, 0.5, 0, 1])


@pytest.mark.parametrize("k, up", [(1, [1, 2]), (2, [1, 3]), (3, [2, 3])])
def test_x500_torque_directions(k, up):
    U = np.array([X500.m * X500.g, 0, 0, 0])
    U[k] = 0.1
    w = speeds_from_inputs(U, X500)
    hover = speeds_from_inputs([X500.m * X500.g, 0, 0, 0], X500)[0]
    down = [i for i in range(4) if i not in up]
    assert np.all(w[up] > hover) and np.all(w[down] < hover)
