"""The six thesis/MATLAB figures."""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .sim import SimResult, inertial_velocity, to_frame

STATES = "u v w p q r x y z phi theta psi".split()

REF, ACT = dict(ls="--", c="b", lw=2, drawstyle="steps-post"), dict(c="r", lw=1)  # refs are held waypoints
INPUTS = ["U1 thrust [N]", "U2 roll torque [Nm]", "U3 pitch torque [Nm]", "U4 yaw torque [Nm]"]


def _save(fig, outdir, name):
    for ext in ("png", "pdf"):
        # CreationDate=None keeps PDFs byte-identical across re-runs
        fig.savefig(outdir / f"{name}.{ext}", dpi=150, bbox_inches="tight",
                    metadata={"CreationDate": None} if ext == "pdf" else None)
    plt.close(fig)


def plot_all(res: SimResult, outdir: Path, title: str):
    plot_frame(to_frame(res), outdir, title)


def plot_frame(df, outdir: Path, title: str, input_labels=INPUTS):
    """Six thesis figures from a data.csv-layout DataFrame (any time base)."""
    if "finished" in df:  # drop the post-trajectory hold + landing, as in metrics
        df = df[df["finished"] != 1]
    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    t = df["t"].to_numpy()
    pos = df[["x", "y", "z"]].to_numpy()
    ref = df[["x_ref", "y_ref", "z_ref"]].to_numpy()
    v = inertial_velocity(df[STATES].to_numpy())
    vref = df[["xd_ref", "yd_ref", "zd_ref"]].to_numpy()

    fig = plt.figure(layout="constrained")
    ax = fig.add_subplot(projection="3d")
    ax.plot(*ref.T, label="position-ref", **{**REF, "drawstyle": "default"})
    ax.plot(*pos.T, label="position", **ACT)
    ax.set(xlabel="x-position [m]", ylabel="y-position [m]", zlabel="z-position [m]", title=title)
    ax.legend()
    _save(fig, outdir, "traj3d")

    for k, name in enumerate("xyz"):
        fig, axs = plt.subplots(2, 1, figsize=(8, 7), layout="constrained")
        for ax, r, a, lab, un in ((axs[0], ref[:, k], pos[:, k], "position", "m"),
                                  (axs[1], vref[:, k], v[:, k], "velocity", "m/s")):
            ax.plot(t, r, label=f"{name}-ref", **REF)
            ax.plot(t, a, label=f"{name}-{lab}", **ACT)
            ax.set(xlabel="time [s]", ylabel=f"{name}-{lab} [{un}]")
            ax.grid(True)
            ax.legend(loc="best")
        axs[0].set_title(title)
        _save(fig, outdir, name)

    fig, axs = plt.subplots(3, 1, figsize=(8, 9), layout="constrained")
    for ax, name in zip(axs, ("phi", "theta", "psi")):
        if df[f"{name}_ref"].notna().any():  # NMPC logs no attitude reference
            ax.plot(t, df[f"{name}_ref"], label=f"{name}-ref", **REF)
        ax.plot(t, df[name], label=f"{name}-angle", **ACT)
        ax.set(xlabel="time [s]", ylabel=f"{name}-angle [rad]")
        ax.grid(True)
        ax.legend(loc="best")
    axs[0].set_title(title)
    _save(fig, outdir, "angles")

    fig, axs = plt.subplots(4, 1, figsize=(8, 10), layout="constrained")
    for k, (ax, lab) in enumerate(zip(axs, input_labels)):
        ax.plot(t, df[f"U{k + 1}"])
        ax.set(xlabel="time [s]", ylabel=lab)
        ax.grid(True)
    axs[0].set_title(title)
    _save(fig, outdir, "inputs")
