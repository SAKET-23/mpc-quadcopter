"""Tracking/effort metrics from a data.csv-layout DataFrame (sim or PX4 runs)."""
import numpy as np
import pandas as pd

from .trajectory import generate

T_SKIP = 10.0  # start-up transient


def _rmse(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else float("nan")


def compute_metrics(df: pd.DataFrame, traj_id=None) -> dict:
    # completed: the run reached the end of the trajectory (a finished==1 row exists); no column -> sim, always True
    completed = bool(df["finished"].eq(1).any()) if "finished" in df else True
    if "finished" in df:  # drop the post-trajectory hold + landing
        df = df[df["finished"] != 1]
    m = {"completed": completed, "n_samples": int(len(df)), "duration_s": float(df["t"].iloc[-1] - df["t"].iloc[0])}
    pos = df.dropna(subset=["t", *"xyz", "x_ref", "y_ref", "z_ref"])
    t = pos["t"].to_numpy()
    e = pos[list("xyz")].to_numpy() - pos[["x_ref", "y_ref", "z_ref"]].to_numpy()
    e3 = np.linalg.norm(e, axis=1)
    late = t >= T_SKIP
    for k, a in enumerate("xyz"):
        m[f"rmse_{a}"] = _rmse(e[:, k])
        m[f"rmse_{a}_after10s"] = _rmse(e[late, k])
    m["rmse_3d"], m["rmse_3d_after10s"] = _rmse(e3), _rmse(e3[late])
    m["max_err_3d_after10s"] = float(e3[late].max()) if late.any() else float("nan")
    if traj_id is not None:  # error vs the continuous trajectory at t (comparable across controllers)
        tr = generate(traj_id)
        ref = np.stack([np.interp(t, tr.t, a) for a in (tr.x, tr.y, tr.z)], axis=1)
        ec = np.linalg.norm(pos[list("xyz")].to_numpy() - ref, axis=1)[late]
        m["rmse_3d_cont_after10s"] = _rmse(ec)
        m["max_err_3d_cont_after10s"] = float(ec.max()) if len(ec) else float("nan")
    m["final_err_3d"] = float(e3[-1]) if len(e3) else float("nan")
    for a in ("phi", "theta", "psi"):  # per angle: NMPC logs phi/theta refs as NaN
        ang = df.dropna(subset=["t", a, f"{a}_ref"])
        ang = ang[ang["t"] >= T_SKIP]
        err = ang[a] - ang[f"{a}_ref"]
        if a == "psi":
            err = (err + np.pi) % (2 * np.pi) - np.pi  # wrap to [-pi, pi)
        m[f"rmse_{a}_after10s"] = _rmse(err)
    st = df["solve_time"].dropna() * 1e3
    m["solve_ms_median"] = float(st.median()) if len(st) else float("nan")
    m["solve_ms_p99"] = float(st.quantile(0.99)) if len(st) else float("nan")
    # run-quality guard (PX4 runs): EKF reset after t=0, or > 1% of steps over the 20 ms control period
    if "reset_counter" in df:
        rc = df.loc[df["t"] >= 0, "reset_counter"].dropna()
        m["ekf_resets"] = int(rc.nunique() - 1) if len(rc) else 0
        m["frac_over_20ms"] = float((st > 20.0).mean()) if len(st) else 0.0
        m["valid"] = bool(m["ekf_resets"] == 0 and m["frac_over_20ms"] <= 0.01)
    for k in (2, 3, 4):
        m[f"max_abs_U{k}"] = float(df[f"U{k}"].abs().max())
    m["U1_min"], m["U1_max"] = float(df["U1"].min()), float(df["U1"].max())
    return m


def cont_error(df: pd.DataFrame, traj_id: int):
    """(t, 3D position error vs the continuous reference interpolated at t) for a data.csv-layout frame; finished rows dropped."""
    if "finished" in df:
        df = df[df["finished"] != 1]
    df = df.dropna(subset=["t", *"xyz"])
    tr = generate(traj_id)
    t = df["t"].to_numpy()
    ref = np.stack([np.interp(t, tr.t, a) for a in (tr.x, tr.y, tr.z)], axis=1)
    return t, np.linalg.norm(df[list("xyz")].to_numpy() - ref, axis=1)
