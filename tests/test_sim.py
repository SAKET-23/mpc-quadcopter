import numpy as np

from mpc_quad.mixer import input_bounds
from mpc_quad.params import HUMMINGBIRD
from mpc_quad.sim import horizon_plan, simulate


def test_shrinking_horizon_sequence():
    assert horizon_plan(4, 4) == [(4, 4), (7, 3), (10, 2), (13, 1)]


def test_closed_loop_smoke():
    res = simulate(1)
    assert res.states.shape == (1001, 12) and res.U.shape == (1000, 4)
    assert not (np.isnan(res.states).any() or np.isnan(res.U).any())
    assert abs(res.U[res.t[1:] > 20, 0].mean() - 6.847) < 0.01
    tr = res.traj
    assert np.linalg.norm(res.states[-1, 6:9] - [tr.x[-1], tr.y[-1], tr.z[-1]]) < 0.3
    U_min, U_max = input_bounds(HUMMINGBIRD)
    Uc = simulate(1, constrained=True).U
    assert np.all(Uc[:, 0] >= U_min[0] - 1e-9) and np.all(Uc[:, 0] <= U_max[0] + 1e-9)
