"""Offline closed loop for the NMPC: 50 Hz, plant = NMPC dynamics (RK4) with its own rate lag plant_tau and a command
delay of plant_delay steps (default 0.07 s lag + 2 steps, close to PX4); optional latency predictor / reference cap.

data.csv layout as sim.to_frame; here U1 = T [N], U2..U4 = omega_cmd [rad/s]; phi_ref/theta_ref are NaN (level).
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd

import casadi as ca

from .latency import NmpcLatencyPredictor, cap_reference
from .nmpc import NMPC, NMPCConfig, _model, euler_from_quat, quat_from_euler, reference_window
from .params import X500
from .trajectory import generate

DT, SUB = 0.02, 4  # control period, plant RK4 substeps


def simulate(traj_id=1, t_end=100.0, p=X500, cfg=NMPCConfig(), nmpc=None, plant_tau=0.07, plant_delay=2,
             pred_steps=0, pos_err_max=0.0):
    tr, nmpc = generate(traj_id), nmpc or NMPC(p, cfg)
    x_, u_, d_, fe = _model(p, plant_tau)
    f, zero = ca.Function("fp", [x_, u_, d_], [fe]), np.zeros(3)  # plant lag differs from the controller model's
    pred = NmpcLatencyPredictor(nmpc.f, DT, pred_steps, nmpc.hover)
    queue = [nmpc.hover] * plant_delay  # commands computed but not yet applied
    x = np.concatenate([[0, -1, 0], zero, quat_from_euler(0, 0, tr.psi[0]), zero])
    rows = []
    for k in range(int(round(t_end / DT)) + 1):
        t = k * DT
        xp = pred.predict(x)  # state (and so the reference) pred_steps ahead
        ref = cap_reference(reference_window(tr, t + pred_steps * DT, cfg.N, cfg.dt), xp[:3], pos_err_max)
        u, info = nmpc.solve(xp, ref, Ts=DT)
        pred.push(u)
        rows.append((t, x.copy(), u, info["solve_time"]))
        queue.append(u)
        u_prev, h = queue.pop(0), DT / SUB
        for _ in range(SUB):
            k1 = f(x, u_prev, zero).full().ravel(); k2 = f(x + h / 2 * k1, u_prev, zero).full().ravel()
            k3 = f(x + h / 2 * k2, u_prev, zero).full().ravel(); k4 = f(x + h * k3, u_prev, zero).full().ravel()
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            x[6:10] /= np.linalg.norm(x[6:10])
    return tr, rows


def to_frame(tr, rows):
    t = np.array([r[0] for r in rows])
    X, U = np.array([r[1] for r in rows]), np.array([r[2] for r in rows])
    eul = np.array([euler_from_quat(q) for q in X[:, 6:10]])
    psi = np.interp(t, tr.t, tr.psi)
    eul[:, 2] = psi + (eul[:, 2] - psi + np.pi) % (2 * np.pi) - np.pi  # unwrap like the thesis psi
    w, qx, qy, qz = X[:, 6:10].T
    Rt = np.stack([np.stack([1 - 2 * (qy**2 + qz**2), 2 * (qx * qy + qz * w), 2 * (qx * qz - qy * w)], -1),
                   np.stack([2 * (qx * qy - qz * w), 1 - 2 * (qx**2 + qz**2), 2 * (qy * qz + qx * w)], -1),
                   np.stack([2 * (qx * qz + qy * w), 2 * (qy * qz - qx * w), 1 - 2 * (qx**2 + qy**2)], -1)], 1)  # R^T
    uvw = np.einsum("nij,nj->ni", Rt, X[:, 3:6])
    cols = {"t": t}
    cols.update({k: v for k, v in zip("u v w p q r".split(), np.hstack([uvw, X[:, 10:13]]).T)})
    cols.update({k: X[:, 0 + j] for j, k in enumerate("xyz")})
    cols.update({k: eul[:, j] for j, k in enumerate(("phi", "theta", "psi"))})
    for k, a in zip("x y z xd yd zd".split(), (tr.x, tr.y, tr.z, tr.xd, tr.yd, tr.zd)):
        cols[f"{k}_ref"] = np.interp(t, tr.t, a)
    cols.update(phi_ref=np.nan, theta_ref=np.nan, psi_ref=psi)
    cols.update({f"U{j + 1}": U[:, j] for j in range(4)})
    cols["solve_time"] = [r[3] for r in rows]
    return pd.DataFrame(cols)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traj", type=int, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--tau", type=float, default=NMPCConfig.tau[0])
    ap.add_argument("--pred", type=int, default=0)
    ap.add_argument("--cap", type=float, default=0.0)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    to_frame(*simulate(a.traj, cfg=NMPCConfig(tau=(a.tau,) * 3), pred_steps=a.pred, pos_err_max=a.cap)).to_csv(a.out / "data.csv", index=False)


if __name__ == "__main__":
    main()
