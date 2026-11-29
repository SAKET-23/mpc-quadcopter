"""Regenerate figures + metrics.json per run dir and write RESULTS_ROOT/summary.md.

--runs DIR [DIR ...] processes only those run dirs and leaves summary.md alone.
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np
import pandas as pd

from mpc_quad.metrics import compute_metrics
from mpc_quad.plots import plot_frame

NMPC_INPUTS = ["thrust [N]", "roll rate cmd [rad/s]", "pitch rate cmd [rad/s]", "yaw rate cmd [rad/s]"]


def num(key, dec, scale=1.0):
    return lambda m: "—" if np.isnan(m[key]) else f"{m[key] * scale:.{dec}f}"


def ms(m):
    a, b = m["solve_ms_median"], m["solve_ms_p99"]
    return "—" if np.isnan(a) else f"{a:.2f} / {b:.2f}"


TRACK = [("RMSE 3D vs logged ref >10 s [m]", num("rmse_3d_after10s", 3)),
         ("max err vs logged ref >10 s [m]", num("max_err_3d_after10s", 3)),
         ("RMSE 3D vs continuous ref >10 s [m]", num("rmse_3d_cont_after10s", 3)),
         ("max err vs continuous ref >10 s [m]", num("max_err_3d_cont_after10s", 3)),
         ("final err [m]", num("final_err_3d", 3))]
ATT = [(f"RMSE {a} >10 s [deg]", num(f"rmse_{a}_after10s", 2, 180 / np.pi)) for a in ("phi", "theta", "psi")]
YAW = ATT[2:]
TIME = [("compute time per step [ms] (median / p99)", ms)]
TORQUE = [(f"peak abs U{k} [Nm]", num(f"max_abs_U{k}", 3)) for k in (2, 3, 4)]
THRUST = [("max U1 thrust [N]", num("U1_max", 2))]

# (title, run-path predicate, column spec, what the compute time measures)
TABLES = [
    ("Thesis reproduction – Hummingbird, ideal plant", lambda r: r.startswith("matlab_port/"),
     TRACK + ATT + TIME + TORQUE, "QP solve time per step."),
    ("Gazebo – X500 LPV-MPC", lambda r: r.startswith("gazebo/") and not r.startswith("gazebo/nmpc"),
     TRACK + ATT + TIME + TORQUE, "control step time per step, including the latency predictor."),
    ("Offline NMPC – X500 model", lambda r: r.startswith("nmpc_offline/"),
     TRACK + YAW + TIME + THRUST, "NLP solve time per step (U2..U4 are body-rate commands, no attitude reference)."),
    ("Gazebo – X500 NMPC", lambda r: r.startswith("gazebo/nmpc"),
     TRACK + YAW + TIME + THRUST, "control step time per step, including the latency predictor (U2..U4 are body-rate commands)."),
]
NOTES = """"vs logged ref" = what each controller tracked (LPV: 0.4 s-held next waypoint, includes look-ahead of about speed x 0.2-0.4 s;
NMPC: interpolated reference); "vs continuous ref" = the same continuous trajectory for all controllers - use this column to compare controllers.
">10 s" columns exclude take-off/approach (t < 10 s); peak abs U is over the whole run. Aborted runs are marked as such.
Full metrics: each run's `metrics.json`.
Valid run (PX4 runs): no EKF resets after t=0 and at most 1% of control steps over 20 ms; invalid runs are marked INVALID.
Compute time: the LPV node times predictor + controller, the NMPC node times the whole step. The LPV reference clock counts
control steps, NMPC uses PX4 timestamps (equivalent when no steps are missed, which validity checks).
Offline NMPC config: plant lag 0.07 s + 2-step command delay, model tau 0.07 s, latency predictor 2 steps, reference cap 1.0 m."""


def table(rows, cols):
    """Markdown table of (run, metrics) rows; cols = [(header, metrics -> str)]."""
    head = ["run"] + [h for h, _ in cols]
    out = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for run, m in rows:
        if m.get("valid") is False:
            run += f" (INVALID: {m['ekf_resets']} EKF resets, {m['frac_over_20ms'] * 100:.1f}% steps >20 ms)"
        cells = [run, f"ABORTED at {m['duration_s']:.1f} s"] + ["—"] * (len(cols) - 1) if not m["completed"] \
            else [run] + [f(m) for _, f in cols]
        out.append("| " + " | ".join(cells) + " |")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", type=Path)
    ap.add_argument("--no-plots", action="store_true", help="only recompute metrics/summary")
    ap.add_argument("--runs", type=Path, nargs="+", help="only these run dirs; skip summary.md")
    a = ap.parse_args()
    root = a.root.resolve()
    csvs = [r.resolve() / "data.csv" for r in a.runs] if a.runs else sorted(root.rglob("data.csv"))
    rows = []
    for csv in csvs:
        d = csv.parent
        run = d.relative_to(root).as_posix()
        df = pd.read_csv(csv)
        tid = re.fullmatch(r"traj(\d+)", d.name)
        m = compute_metrics(df, int(tid[1]) if tid else None)
        (d / "metrics.json").write_text(json.dumps(m, indent=2) + "\n")
        if not a.no_plots:
            labels = NMPC_INPUTS if any(p.startswith("nmpc") for p in run.split("/")) else None
            plot_frame(df, d, run, *([labels] if labels else []))
        rows.append((run, m))
    if a.runs:
        return
    lines = ["# Results summary", "", *NOTES.splitlines()]
    for title, pred, cols, what in TABLES:
        sel = [r for r in rows if pred(r[0])]
        if sel:
            lines += ["", f"## {title}", "", f"Compute time = {what}", "", *table(sel, cols)]
    (root / "summary.md").write_text("\n".join(lines) + "\n")
    print(f"{len(rows)} runs -> {root / 'summary.md'}")


if __name__ == "__main__":
    main()
