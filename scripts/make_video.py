"""Matplotlib 3D flight animation from a data.csv: python scripts/make_video.py <data.csv> <out.mp4> [speed=4]."""
import subprocess
import sys

import matplotlib
import numpy as np
import pandas as pd

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

csv, out = sys.argv[1:3]
speed = float(sys.argv[3]) if len(sys.argv) > 3 else 4.0
FPS = 25
df = pd.read_csv(csv)
if "finished" in df:
    df = df[df["finished"] != 1]
df = df.dropna(subset=["t", "x", "y", "z", "x_ref", "y_ref", "z_ref", "phi", "theta", "psi"])
tg = np.arange(df.t.iloc[0], df.t.iloc[-1], speed / FPS)
P = np.stack([np.interp(tg, df.t, df[c]) for c in "xyz"], 1)
R = np.stack([np.interp(tg, df.t, df[f"{c}_ref"]) for c in "xyz"], 1)
A = np.stack([np.interp(tg, df.t, df[c]) for c in ("phi", "theta", "psi")], 1)
allp = np.vstack([P, R])
lo, hi = allp.min(0), allp.max(0)
span = np.maximum(hi - lo, 2.0)
mid = (lo + hi) / 2
L = 0.06 * span.max()  # body-axis length scales with the view so the drone stays visible


def rot(phi, th, psi):  # ZYX body->inertial
    cf, sf, ct, st, cp, sp = np.cos(phi), np.sin(phi), np.cos(th), np.sin(th), np.cos(psi), np.sin(psi)
    return np.array([[ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp],
                     [ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp],
                     [-st, sf * ct, cf * ct]])


fig = plt.figure(figsize=(6.4, 4.8), dpi=100)
ax = fig.add_subplot(projection="3d")
ax.set_xlim(mid[0] - span[0] / 2, mid[0] + span[0] / 2)
ax.set_ylim(mid[1] - span[1] / 2, mid[1] + span[1] / 2)
ax.set_zlim(mid[2] - span[2] / 2, mid[2] + span[2] / 2)
ax.set_box_aspect(span)
ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
ax.plot(*R.T, "b--", lw=1, label="reference")
trail, = ax.plot([], [], [], "r-", lw=1.5, label="actual")
dot, = ax.plot([], [], [], "ko", ms=4)
axes = [ax.plot([], [], [], c, lw=2)[0] for c in ("m", "g", "b")]  # body x (not red: trail is red), y, z
txt = fig.text(0.02, 0.95, "", family="monospace", va="top")
ax.legend(loc="upper right")
W, H = fig.canvas.get_width_height()
proc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{W}x{H}",
                         "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "30",
                         "-movflags", "+faststart", out], stdin=subprocess.PIPE)
for i in range(len(tg)):
    trail.set_data_3d(*P[: i + 1].T)
    dot.set_data_3d(*P[i : i + 1].T)
    Rm = rot(*A[i])
    for k, ln in enumerate(axes):
        ln.set_data_3d(*np.stack([P[i], P[i] + L * Rm[:, k]]).T)
    txt.set_text(f"t = {tg[i]:6.1f} s ({speed:g}x)\nerr = {np.linalg.norm(P[i] - R[i]):6.3f} m")
    fig.canvas.draw()
    proc.stdin.write(fig.canvas.buffer_rgba())
proc.stdin.close()
assert proc.wait() == 0, "ffmpeg failed"
print(f"{len(tg)} frames -> {out}")
