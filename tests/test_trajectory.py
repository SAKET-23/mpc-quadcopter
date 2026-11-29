import numpy as np
import pytest

from mpc_quad.trajectory import generate


def test_traj1_start_and_length():
    tr = generate(1)
    assert len(tr.t) == 251 and tr.t[-1] == 100.0
    for a in (tr.x, tr.y, tr.z, tr.xd, tr.zdd, tr.psi):
        assert len(a) == 251
    assert np.isclose([tr.x[0], tr.y[0], tr.z[0]], [2, 0, 2]).all()
    assert np.isclose(tr.psi[0], np.pi / 2)


def test_traj1_spot_checks():
    tr = generate(1)
    a = 2 * np.pi * 0.025 * 0.4
    assert np.isclose(tr.x[1], 2 * np.cos(a)) and np.isclose(tr.y[1], 2 * np.sin(a))
    assert np.isclose(tr.z[1], 2 + 3 / 100 * 0.4)
    assert np.isclose(tr.xd[0], tr.xd[1])  # first sample duplicated
    assert np.isclose(tr.xd[1], round((2 * np.cos(a) - 2) / 0.4, 8))
    assert np.isclose(tr.zd[5], 3 / 100 * 0.4 / 0.4)
    assert tr.zdd[5] == 0.0


def test_traj1_psi_rate():
    d = np.diff(generate(1).psi)[1:]  # heading turns by one angle step per sample
    np.testing.assert_allclose(d, 2 * np.pi * 0.025 * 0.4, atol=1e-7)


@pytest.mark.parametrize("traj, want", [  # t = 40 s (index 100): alpha = 2*pi, z = 2 + 3*0.4
    (2, (10.0, 0.0, 3.2)),    # radius 2/10*40 + 2 = 10
    (4, (2.0, 80.0, 3.2)),    # y = 2t
    (5, (2.0, 0.0, 2 + 1.5 * 0.7451131604793488)),  # z = 2 + 50*0.03*sin(40)
])
def test_spot_values(traj, want):
    tr = generate(traj)
    np.testing.assert_allclose([tr.x[100], tr.y[100], tr.z[100]], want, atol=1e-9)


def test_traj3_psi():
    tr = generate(3)
    assert np.allclose(tr.psi[1:], np.pi / 4, atol=1e-7)
    assert np.isclose(tr.x[0], 1) and np.isclose(tr.y[0], -2)
