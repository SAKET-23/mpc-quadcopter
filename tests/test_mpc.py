import numpy as np
from scipy.optimize import minimize

from mpc_quad.lpv_model import attitude_lpv
from mpc_quad.mpc import build_qp, ft_vector, solve
from test_lpv_model import P, TS

Q = S = R = 10 * np.eye(3)
Ad, Bd, Cd, Dd, _ = attitude_lpv(np.zeros(12), 0.0, P, TS)
A_aug = np.block([[Ad, Bd], [np.zeros((3, 6)), np.eye(3)]])
B_aug = np.vstack([Bd, np.eye(3)])
HZ = 4
X0 = np.array([0.05, 0.1, -0.02, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0])


def qp(hz=HZ):
    return build_qp(Ad, Bd, Cd, hz, Q, S, R)


def test_shapes_and_blocks():
    q = qp()
    assert q.Hdb.shape == (12, 12) and q.Fdbt.shape == (21, 12)
    assert q.Cdb.shape == (36, 12) and q.Adc.shape == (36, 9)
    np.testing.assert_allclose(q.Hdb, q.Hdb.T)
    assert np.linalg.eigvalsh(q.Hdb).min() > 0
    for i in range(HZ):
        for j in range(HZ):
            blk = q.Cdb[9 * i:9 * i + 9, 3 * j:3 * j + 3]
            want = np.linalg.matrix_power(A_aug, i - j) @ B_aug if j <= i else 0 * blk
            np.testing.assert_allclose(blk, want)
        np.testing.assert_allclose(q.Adc[9 * i:9 * i + 9], np.linalg.matrix_power(A_aug, i + 1))


def test_hz1():
    q = qp(1)
    assert q.Hdb.shape == (3, 3) and q.Fdbt.shape == (12, 3)
    assert solve(q, X0, np.zeros(3)).shape == (3,)


def test_unconstrained_analytic_and_loose_bounds():
    q = qp()
    r = np.tile([0.2, 0.0, 0.0], HZ)
    du = solve(q, X0, r)
    ft = ft_vector(q, X0, r)
    opt = minimize(lambda d: 0.5 * d @ q.Hdb @ d + ft @ d, np.zeros(12), jac=lambda d: q.Hdb @ d + ft,
                   method="BFGS", options={"gtol": 1e-10})
    np.testing.assert_allclose(du, opt.x, atol=1e-5)
    loose = solve(q, X0, r, (np.full(3, -1e6), np.full(3, 1e6)))
    np.testing.assert_allclose(loose, du, atol=1e-6)
    assert du[0] > 0  # phi below phi_ref -> more roll torque


def test_constrained():
    q = qp()
    r = np.tile([0.5, -0.5, 0.3], HZ)
    umax = np.array([0.01, 0.01, 0.005]); umin = -umax
    du = solve(q, X0, r, (umin, umax))
    U = X0[6:9] + np.cumsum(du.reshape(HZ, 3), axis=0)
    assert np.all(U <= umax + 1e-6) and np.all(U >= umin - 1e-6)
    assert np.abs(solve(q, X0, r)).max() > 0 and not np.allclose(du, solve(q, X0, r))
    inactive = solve(q, X0, r, (np.full(3, -1e3), np.full(3, 1e3)))
    np.testing.assert_allclose(inactive, solve(q, X0, r), atol=1e-6)


def test_terminal_weight_S_differs_from_Q():
    Q2, S2, R2 = 10 * np.eye(3), 20 * np.eye(3), 10 * np.eye(3)
    q = build_qp(Ad, Bd, Cd, HZ, Q2, S2, R2)
    C_aug = np.hstack([Cd, np.zeros((3, 3))])
    # MPC_simplification.m: Q on blocks 1..hz-1, S on the last block
    Qdb, Tdb = np.zeros((9 * HZ, 9 * HZ)), np.zeros((3 * HZ, 9 * HZ))
    for i, W in enumerate([Q2, Q2, Q2, S2]):
        Qdb[9 * i:9 * i + 9, 9 * i:9 * i + 9] = C_aug.T @ W @ C_aug
        Tdb[3 * i:3 * i + 3, 9 * i:9 * i + 9] = W @ C_aug
    np.testing.assert_allclose(q.Fdbt, np.vstack([q.Adc.T @ Qdb @ q.Cdb, -Tdb @ q.Cdb]))
    np.testing.assert_allclose(q.Hdb, q.Cdb.T @ Qdb @ q.Cdb + np.kron(np.eye(HZ), R2))
    assert not np.allclose(q.Hdb, qp().Hdb)  # S actually enters
