"""Closed-loop simulation (port of MAIN_LPV_MPC_drone.m, with and without constraints)."""
import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import plant
from .controller import LPVMPCController
from .params import HUMMINGBIRD, MPCConfig, QuadParams
from .trajectory import Trajectory, generate


@dataclass
class SimResult:  # inner grid = Ts
    t: np.ndarray            # (N+1,)
    states: np.ndarray       # (N+1, 12)
    U: np.ndarray            # (N, 4)  input applied during each inner step
    ref_angles: np.ndarray   # (N, 3)
    traj: Trajectory
    solve_time: np.ndarray   # (N,)


def horizon_plan(inner_steps, hz0, nc=3):
    """Per inner step: (1-based slice start into refSignals, hz used). Mirrors MAIN lines 148-163 (shrinking horizon)."""
    n, k, hz, out = nc * (inner_steps + 1), 1, hz0, []
    for _ in range(inner_steps):
        k += nc
        if not k + nc * hz - 1 <= n:
            hz -= 1  # the else branch decrements before the QP is built
        out.append((k, hz))
    return out


def inertial_velocity(states):
    phi, th, psi = states[:, 9], states[:, 10], states[:, 11]
    sp, cp, st, ct, ss, cs = np.sin(phi), np.cos(phi), np.sin(th), np.cos(th), np.sin(psi), np.cos(psi)
    R = np.stack([
        np.stack([ct * cs, sp * st * cs - cp * ss, cp * st * cs + sp * ss], -1),
        np.stack([ct * ss, sp * st * ss + cp * cs, cp * st * ss - sp * cs], -1),
        np.stack([-st, sp * ct, cp * ct], -1)], 1)
    return np.einsum("nij,nj->ni", R, states[:, :3])


def simulate(traj_id: int = 1, constrained: bool = False, p: QuadParams = HUMMINGBIRD,
             cfg: MPCConfig = MPCConfig()) -> SimResult:
    Ts = cfg.Ts
    tr = generate(traj_id)
    ctrl = LPVMPCController(p, cfg, tr, constrained)
    state = np.zeros(12)  # MAIN lines 41-52 (identical in both files)
    state[7], state[11] = -1.0, tr.psi[0]

    states, Us, refs, times = [state], [], [], []
    for _ in range(ctrl.n_outer * cfg.inner_steps):
        _, info = ctrl.step(state)
        state = plant.step(state, info["U"], ctrl.omega_total, p, Ts)  # plant sees the NEW omega_total
        states.append(state)
        Us.append(info["U"])
        refs.append(info["ref_angles"])
        times.append(info["solve_time"])
    n = len(Us)
    return SimResult(np.arange(n + 1) * Ts, np.array(states), np.array(Us), np.array(refs), tr, np.array(times))


def to_frame(res: SimResult):
    import pandas as pd
    n = len(res.t)
    idx = (np.arange(n) + 3) // 4  # outer reference held over each outer step
    pad = lambda a: np.vstack([np.full((1, a.shape[1]), np.nan), a])
    tr, s = res.traj, res.states
    cols = {"t": res.t}
    names = "u v w p q r x y z phi theta psi".split()
    cols.update({k: s[:, j] for j, k in enumerate(names)})
    cols.update({f"{k}_ref": a[idx] for k, a in zip("x y z xd yd zd".split(), (tr.x, tr.y, tr.z, tr.xd, tr.yd, tr.zd))})
    ra = pad(res.ref_angles)
    cols.update({f"{k}_ref": ra[:, j] for j, k in enumerate(("phi", "theta", "psi"))})
    Up = pad(res.U)
    cols.update({f"U{j + 1}": Up[:, j] for j in range(4)})
    cols["solve_time"] = np.concatenate(([np.nan], res.solve_time))
    return pd.DataFrame(cols)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traj", type=int, default=1)
    ap.add_argument("--constrained", action="store_true")
    ap.add_argument("--out", default="results/matlab_port")
    a = ap.parse_args()
    res = simulate(a.traj, a.constrained)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    to_frame(res).to_csv(out / "data.csv", index=False)
    from .plots import plot_all
    plot_all(res, out, f"traj {a.traj}, {'constrained' if a.constrained else 'unconstrained'}")


if __name__ == "__main__":
    main()
