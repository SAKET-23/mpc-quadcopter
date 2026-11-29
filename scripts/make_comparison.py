"""LPV-MPC vs LPV-constrained vs NMPC comparison (continuous reference only).

python scripts/make_comparison.py charts   -> results/comparison/*.png|pdf
python scripts/make_comparison.py videos   -> results/comparison/videos/compare_traj{1..5}.mp4 (4x, 25 fps)
"""
import io
import json
import subprocess
import sys
from pathlib import Path

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from mpc_quad.metrics import T_SKIP, cont_error  # noqa: E402
from mpc_quad.trajectory import generate  # noqa: E402

R = Path(__file__).resolve().parent.parent / "results"
OUT = R / "comparison"
CTRL = {"lpv": ("LPV-MPC", "#257de0"), "lpv_constrained": ("LPV-MPC constrained", "#f47230"), "nmpc": ("NMPC", "#00b894")}
THESIS = ("Thesis reproduction (Hummingbird)", "#f2a600")
REF = "#8a8a8a"
INK, GRID = "#222222", "#e4e4e4"
NAMES = {1: "1 Rising spiral", 2: "2 Expanding spiral", 3: "3 Straight line", 4: "4 Wavy line 2 m/s", 5: "5 Crown"}
TRAJ = range(1, 6)
BUDGET_MS = 20.0

plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK, "xtick.color": INK, "ytick.color": INK,
                     "axes.edgecolor": "#999999", "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
                     "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.titleweight": "bold", "axes.titlesize": 10, "axes.titlelocation": "left",
                     "lines.linewidth": 1.2, "legend.frameon": False})


def _text(path):
    """File text; falls back to git HEAD when a run is mid-regeneration (file deleted in the working tree)."""
    if path.exists():
        return path.read_text()
    return subprocess.run(["git", "show", f"HEAD:{path.relative_to(R.parent)}"], cwd=R.parent, capture_output=True, text=True, check=True).stdout


def load(kind, n):
    base = R / ("matlab_port/unconstrained" if kind == "thesis" else f"gazebo/{kind}") / f"traj{n}"
    df = pd.read_csv(io.StringIO(_text(base / "data.csv")))
    if "finished" in df:
        df = df[df["finished"] != 1]
    return df.dropna(subset=["t", *"xyz"]), json.loads(_text(base / "metrics.json"))


def save(fig, name):
    fig.savefig(OUT / f"{name}.png", dpi=150)
    fig.savefig(OUT / f"{name}.pdf", metadata={"CreationDate": None})
    plt.close(fig)


def end_labels(ax, items, fs=8):
    """Direct labels right of line ends (dark text), nudged apart so they do not collide."""
    items = sorted(items, key=lambda i: i[0])
    lo, hi = ax.get_ylim()
    gap, ys = (hi - lo) * 0.06, []
    for y, _ in items:
        ys.append(max(y, ys[-1] + gap) if ys else y)
    for (y, s), yy in zip(items, ys):
        ax.annotate(s, (1.01, yy), xycoords=("axes fraction", "data"), fontsize=fs, va="center", color=INK, annotation_clip=False)


def grouped_bars(ax, series, labels):
    """series: [(name, colour, values_m)] -> grouped bars with cm labels and a 2 px white gap between bars."""
    n, w = len(series), 0.8 / len(series)
    for i, (name, c, v) in enumerate(series):
        x = np.arange(len(v)) + (i - (n - 1) / 2) * w
        ax.bar(x, np.array(v) * 100, w, color=c, edgecolor="white", linewidth=1.5, label=name)  # 1.5 pt edge ~ 2 px
        for xi, vi in zip(x, v):
            ax.text(xi, vi * 100, f"{vi * 100:.1f}", ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(range(len(labels)), labels)
    ax.set_ylabel("RMS 3D error [cm]")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left", ncol=n)


def ref_xyz(n):
    tr = generate(n)
    return tr.t, np.stack([tr.x, tr.y, tr.z], 1)


def charts():
    D = {(k, n): load(k, n) for k in (*CTRL, "thesis") for n in TRAJ}
    cont = {key: cont_error(df, key[1]) for key, (df, _) in D.items()}
    rms = {k: [D[k, n][1]["rmse_3d_cont_after10s"] for n in TRAJ] for k in (*CTRL, "thesis")}
    labels = [NAMES[n] for n in TRAJ]

    fig, ax = plt.subplots(figsize=(10, 4.6), constrained_layout=True)
    grouped_bars(ax, [(CTRL[k][0], CTRL[k][1], rms[k]) for k in CTRL], labels)
    ax.set_ylim(0, max(max(v) for k, v in rms.items() if k in CTRL) * 100 * 1.15)
    ax.set_title("NMPC has the lowest RMS error on all 5 trajectories (1.5-6.6 cm vs up to 53 cm for LPV-MPC)")
    save(fig, "rmse_by_trajectory")

    # error vs time
    tmax = {}
    for k in CTRL:
        for n in TRAJ:
            t, e = cont[k, n]
            tmax[n] = max(tmax.get(n, 0), np.percentile(e[t > T_SKIP], 99.5) * 1.1)

    def err_ax(ax, n, small=False):
        ax.axvspan(0, T_SKIP, color="#f0f0f0", zorder=0)
        for k, (name, c) in CTRL.items():
            ax.plot(*cont[k, n], color=c, lw=1.0 if small else 1.4, label=name)
        ax.set_xlim(0, 100)
        return ax

    for n in TRAJ:
        fig, ax = plt.subplots(figsize=(9, 4), constrained_layout=True)
        err_ax(ax, n)
        ax.set_ylim(0, tmax[n])
        ax.text(T_SKIP / 2, tmax[n] * 0.97, "take-off / approach,\nexcluded from RMS", ha="center", va="top", fontsize=7.5)
        ax.set(xlabel="time [s]", ylabel="3D position error [m]")
        ax.set_title(f"Traj {NAMES[n]}: error vs the continuous reference")
        end_labels(ax, [(np.median(cont[k, n][1][(cont[k, n][0] > 90) & (cont[k, n][0] < 98)]), CTRL[k][0]) for k in CTRL])
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3)
        save(fig, f"error_vs_time_traj{n}")

    fig, axs = plt.subplots(2, 3, figsize=(12, 6.5), sharex=True, sharey=True, constrained_layout=True)
    ymax = max(tmax.values())
    for n, ax in zip(TRAJ, axs.flat):
        err_ax(ax, n, small=True)
        ax.set_ylim(0, ymax)
        ax.set_title(NAMES[n], fontsize=9)
    for ax in axs[1]:
        ax.set_xlabel("time [s]")
    for ax in axs[:, 0]:
        ax.set_ylabel("3D error [m]")
    h, lab = axs.flat[0].get_legend_handles_labels()
    axs.flat[5].axis("off")
    axs.flat[5].legend(h, lab, loc="center", fontsize=9)
    axs.flat[5].text(0.5, 0.2, "grey band: first 10 s,\nexcluded from RMS", ha="center", transform=axs.flat[5].transAxes, fontsize=8)
    fig.suptitle("Error vs continuous reference, shared y-scale: LPV-MPC drifts on 2, 4 and 5; NMPC stays under ~9 cm", x=0.01, ha="left", fontweight="bold", fontsize=10)
    save(fig, "error_vs_time_grid")

    # paths
    for n in TRAJ:
        t, rp = ref_xyz(n)
        fig, ax = plt.subplots(figsize=(7, 6), constrained_layout=True)
        ax.plot(rp[:, 0], rp[:, 1], "--", color=REF, lw=1.8, label="reference", zorder=1)
        for k, (name, c) in CTRL.items():
            df = D[k, n][0]
            ax.plot(df.x, df.y, color=c, lw=1.2, label=name)
        ax.set(xlabel="x [m]", ylabel="y [m]")
        if n != 4:
            ax.set_aspect("equal", "datalim")
        else:
            ax.set_xlabel("x [m]  (axes not to scale: path is 200 m long, 4 m wide)")
        ax.set_title(f"Traj {NAMES[n]}: top-down path")
        ax.legend(loc="best")
        save(fig, f"paths_top_traj{n}")
        fig = plt.figure(figsize=(7, 6))
        ax = fig.add_subplot(projection="3d")
        ax.plot(*rp.T, "--", color=REF, lw=1.8, label="reference")
        for k, (name, c) in CTRL.items():
            df = D[k, n][0]
            ax.plot(df.x, df.y, df.z, color=c, lw=1.0, label=name)
        ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]", title=f"Traj {NAMES[n]}: 3D path")
        ax.legend(loc="upper left")
        save(fig, f"paths3d_traj{n}")

    # compute time
    fig, ax = plt.subplots(figsize=(7, 4.6), constrained_layout=True)
    rng = np.random.default_rng(0)
    for i, k in enumerate(CTRL):
        st = np.concatenate([D[k, n][0]["solve_time"].dropna().to_numpy() for n in TRAJ]) * 1e3
        c = CTRL[k][1]
        ax.boxplot(st, positions=[i], widths=0.5, showfliers=False, whis=(1, 99), patch_artist=True,
                   boxprops=dict(facecolor=c, edgecolor=INK, alpha=0.55, linewidth=1), medianprops=dict(color=INK, linewidth=1.5),
                   whiskerprops=dict(color=INK, linewidth=1), capprops=dict(color=INK, linewidth=1))
        ax.plot(i, np.percentile(st, 99), "v", color=INK, ms=6, zorder=5)
        ax.text(i + 0.3, np.median(st) - 0.5, f"median {np.median(st):.1f} ms", va="top", fontsize=8)
        ax.text(i + 0.3, np.percentile(st, 99) + 0.5, f"p99 {np.percentile(st, 99):.1f} ms", va="bottom", fontsize=8)
    ax.axhline(BUDGET_MS, color=INK, ls=":", lw=1.2)
    ax.text(2.45, BUDGET_MS, "20 ms real-time budget", ha="right", va="bottom", fontsize=8)
    ax.set_ylim(0, 22)  # linear: all values are within one decade of the budget, no log needed
    ax.set_xticks(range(3), [CTRL[k][0] for k in CTRL])
    ax.set_xlim(-0.5, 2.5)
    ax.grid(axis="x", visible=False)
    ax.set_ylabel("solve time per step [ms]")
    ax.set_title("All controllers solve far inside the 20 ms budget")
    ax.text(0.99, 0.02, "box = IQR, whiskers = 1-99 %, triangle = p99; all 5 trajectories pooled", transform=ax.transAxes, ha="right", fontsize=7.5)
    save(fig, "compute_time")

    # thesis vs gazebo
    fig, ax = plt.subplots(figsize=(10, 4.8), constrained_layout=True)
    grouped_bars(ax, [(THESIS[0] + ", ideal plant", THESIS[1], rms["thesis"]), ("Gazebo LPV-MPC (X500)", CTRL["lpv"][1], rms["lpv"]),
                      ("Gazebo NMPC (X500)", CTRL["nmpc"][1], rms["nmpc"])], labels)
    ax.set_ylim(0, max(max(v) for v in rms.values()) * 100 * 1.15)
    ax.set_title("LPV-MPC error is large on the curved paths even on the ideal plant; Gazebo NMPC is far lower", pad=20)
    ax.text(0, 1.015, "Thesis bars are a different vehicle (Hummingbird) on an ideal plant, 10 Hz; Gazebo bars are PX4 X500. RMS vs continuous reference, t > 10 s.",
            transform=ax.transAxes, fontsize=8, va="bottom")
    save(fig, "thesis_vs_gazebo_lpv")

    # altitude crown
    fig, ax = plt.subplots(figsize=(9, 4.2), constrained_layout=True)
    t, rp = ref_xyz(5)
    ax.plot(t, rp[:, 2], "--", color=REF, lw=1.8, label="reference")
    for k, (name, c) in CTRL.items():
        df = D[k, 5][0]
        df = df[df.t <= 100]
        ax.plot(df.t, df.z, color=c, lw=1.3, label=name)
    ax.set(xlabel="time [s]", ylabel="altitude z [m]", xlim=(0, 100))
    ax.set_title("Crown: LPV-MPC overshoots the altitude oscillation; NMPC follows it")
    ax.set_ylim(-0.3, 4.8)
    for k, txt in (("lpv", "LPV-MPC peaks ~3.9 m"), ("nmpc", "NMPC / reference peak ~3.5 m")):
        df = D[k, 5][0]
        df = df[(df.t > 80) & (df.t < 100)]
        i = df.z.idxmax()
        ax.annotate(txt, (df.t[i], df.z[i]), (40 if k == "lpv" else 66, 4.5), fontsize=8, arrowprops=dict(arrowstyle="-", color=INK, lw=0.8))
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=4)
    save(fig, "altitude_crown")


def videos(speed=4.0, fps=25):
    (OUT / "videos").mkdir(exist_ok=True)
    for n in TRAJ:
        tg = np.arange(0, 100, speed / fps)
        rt, rp = ref_xyz(n)
        P, E = {}, {}
        for k in CTRL:
            df, _ = load(k, n)
            t, e = cont_error(df, n)
            P[k] = np.stack([np.interp(tg, df.t, df[c]) for c in "xy"], 1)
            E[k] = np.interp(tg, t, e)
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
        a1, a2 = fig.add_axes([0.06, 0.09, 0.50, 0.82]), fig.add_axes([0.64, 0.12, 0.33, 0.70])
        a1.plot(rp[:, 0], rp[:, 1], "--", color=REF, lw=1.8, label="reference")
        allp = np.vstack([*P.values(), rp[:, :2]])
        pad = 0.05 * (allp.max(0) - allp.min(0))
        a1.set(xlim=(allp[0:, 0].min() - pad[0], allp[:, 0].max() + pad[0]), ylim=(allp[:, 1].min() - pad[1], allp[:, 1].max() + pad[1]), xlabel="x [m]", ylabel="y [m]")
        if n != 4:
            a1.set_aspect("equal", "datalim")
        else:
            a1.set_xlabel("x [m]  (axes not to scale)")
        # y-limit ignores the start-up spike (clipped)
        a2.set(xlim=(0, 100), ylim=(0, max(e[tg > T_SKIP].max() for e in E.values()) * 1.15), xlabel="time [s]", ylabel="3D error vs continuous reference [m]")
        a2.axvspan(0, T_SKIP, color="#f0f0f0", zorder=0)
        trails, dots, elines = {}, {}, {}
        for k, (name, c) in CTRL.items():
            trails[k], = a1.plot([], [], color=c, lw=1.5, label=name)
            dots[k], = a1.plot([], [], "o", color=c, ms=7, mec="white")
            elines[k], = a2.plot([], [], color=c, lw=1.5)
        a1.legend(loc="upper right")
        fig.text(0.06, 0.95, f"Trajectory {NAMES[n]}", fontweight="bold", fontsize=14)
        stamp = fig.text(0.64, 0.95, "", family="monospace", fontsize=12)
        a2.set_title("live error (grey: excluded from RMS)", fontsize=9)
        W, H = fig.canvas.get_width_height()
        out = OUT / "videos" / f"compare_traj{n}.mp4"
        proc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{W}x{H}", "-r", str(fps),
                                 "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "30", "-movflags", "+faststart", str(out)],
                                stdin=subprocess.PIPE)
        for i in range(len(tg)):
            for k in CTRL:
                trails[k].set_data(*P[k][: i + 1].T)
                dots[k].set_data(*P[k][i : i + 1].T)
                elines[k].set_data(tg[: i + 1], E[k][: i + 1])
            stamp.set_text(f"t = {tg[i]:5.1f} s ({speed:g}x)")
            fig.canvas.draw()
            proc.stdin.write(fig.canvas.buffer_rgba())
        proc.stdin.close()
        assert proc.wait() == 0, "ffmpeg failed"
        plt.close(fig)
        print(f"{len(tg)} frames -> {out}", flush=True)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    {"charts": charts, "videos": videos}[sys.argv[1]]()
