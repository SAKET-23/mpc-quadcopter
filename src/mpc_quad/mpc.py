"""Condensed augmented (delta-u) LPV-MPC (port of MPC_simplification.m + quadprog call in MAIN)."""
import warnings
from dataclasses import dataclass

import numpy as np
import osqp
import scipy.sparse as sp


@dataclass
class QP:
    Hdb: np.ndarray
    Fdbt: np.ndarray
    Cdb: np.ndarray
    Adc: np.ndarray


def build_qp(Ad, Bd, Cd, hz, Q, S, R):
    n, m = Bd.shape
    A_aug = np.block([[Ad, Bd], [np.zeros((m, n)), np.eye(m)]])
    B_aug = np.vstack([Bd, np.eye(m)])
    C_aug = np.hstack([Cd, np.zeros((Cd.shape[0], m))])
    na = n + m
    # stage weights; the last step uses S instead of Q
    qs = [Q] * (hz - 1) + [S]
    Qdb = np.zeros((na * hz, na * hz))
    Tdb = np.zeros((Cd.shape[0] * hz, na * hz))
    for i, W in enumerate(qs):
        Qdb[na * i:na * i + na, na * i:na * i + na] = C_aug.T @ W @ C_aug
        Tdb[Cd.shape[0] * i:Cd.shape[0] * (i + 1), na * i:na * i + na] = W @ C_aug
    Rdb = np.kron(np.eye(hz), R)
    Cdb = np.zeros((na * hz, m * hz))
    Adc = np.zeros((na * hz, na))
    Ap = [np.eye(na)]
    for _ in range(hz):
        Ap.append(A_aug @ Ap[-1])
    for i in range(hz):
        for j in range(i + 1):
            Cdb[na * i:na * i + na, m * j:m * j + m] = Ap[i - j] @ B_aug
        Adc[na * i:na * i + na] = Ap[i + 1]
    Hdb = Cdb.T @ Qdb @ Cdb + Rdb
    return QP(Hdb, np.vstack([Adc.T @ Qdb @ Cdb, -Tdb @ Cdb]), Cdb, Adc)


def ft_vector(qp, x_aug, r):
    return np.concatenate([x_aug, r]) @ qp.Fdbt


def solve(qp, x_aug, r, u_bounds=None):
    ft = ft_vector(qp, x_aug, r)
    if u_bounds is None:
        return -np.linalg.solve(qp.Hdb, ft)
    umin, umax = (np.asarray(b, float) for b in u_bounds)
    hz = qp.Hdb.shape[0] // 3
    # C_cm selects the absolute U2..U4 (last 3 of the 9 augmented states) at every step
    rows = (9 * np.arange(hz)[:, None] + np.arange(6, 9)).ravel()
    CC = qp.Cdb[rows]
    CAX = qp.Adc[rows] @ x_aug
    ub = np.tile(umax, hz) - CAX
    lb = np.tile(umin, hz) - CAX  # G=[CC;-CC], ht=[ymax-CAX; -ymin+CAX] as one two-sided row set
    prob = osqp.OSQP()
    prob.setup(P=sp.csc_matrix(np.triu(qp.Hdb)), q=ft, A=sp.csc_matrix(CC), l=lb, u=ub,
               eps_abs=1e-8, eps_rel=1e-8, polishing=True, verbose=False)
    res = prob.solve()
    if res.info.status_val not in (1, 2):  # solved / solved inaccurate
        warnings.warn(f"OSQP status '{res.info.status}'; using unconstrained solution")
        return -np.linalg.solve(qp.Hdb, ft)
    return np.asarray(res.x)
