# MPC Quadcopter

Model Predictive Control for a quadcopter: a published MATLAB thesis controller reproduced in Python, then flown — together with a nonlinear MPC — on a PX4 X500 in **ROS 2 + PX4 SITL + Gazebo**, fully containerised on Apple Silicon.

| Stage | What | Status |
|---|---|---|
| 1 | Python port of the thesis LPV-MPC, validated against the original MATLAB | ✅ |
| 2 | Docker image: PX4 v1.16.2 SITL + Gazebo Harmonic + ROS 2 Jazzy + acados (native ARM64) | ✅ |
| 3 | LPV-MPC flying a PX4 X500 in Gazebo, 5 trajectories, constrained and unconstrained | ✅ |
| 4 | Nonlinear MPC (acados, 13-state quaternion model) in Gazebo, compared with stage 3 | ✅ |

**Headline (Gazebo, X500, error after the first 10 s vs the same continuous trajectory):** the nonlinear MPC tracks with **1.5–6.6 cm RMS** on all five trajectories; the thesis LPV-MPC with **4.6–53 cm RMS**, lagging on fast references. All 15 Gazebo runs completed and passed the validity checks (no estimator resets; at most 0.5 % of control steps over the 20 ms budget).

![RMS error by trajectory](results/comparison/rmse_by_trajectory.png)

---

## Contents

1. [Background](#1-background)
2. [Controllers](#2-controllers)
3. [Simulation stack](#3-simulation-stack)
4. [Results](#4-results)
5. [What it took to fly the thesis controller on a real flight stack](#5-what-it-took-to-fly-the-thesis-controller-on-a-real-flight-stack)
6. [Repository layout](#6-repository-layout)
7. [How to run](#7-how-to-run)
8. [Limitations](#8-limitations)
9. [References](#9-references)
10. [License](#license)

---

## 1. Background

The starting point is the master's thesis *"Model Predictive Controller of a UAV using the LPV approach"* (Mark Misin, ETSEIB – UPC, 2020) and the MATLAB code from Mark Misin's course *Applied Control Systems for Engineers 2 – UAV drone control*, which implements it. Neither is redistributed here: the thesis and course code are © Mark Misin and are not covered by this repository's license. The Python port in `src/mpc_quad/` is derived from that MATLAB code. The thesis simulates an AscTec Hummingbird (0.698 kg) in pure MATLAB: ideal plant, true state, no flight stack.

This project:

1. **re-implements** the thesis controller in Python and checks it reproduces the thesis behaviour;
2. **flies it on a realistic stack** — PX4 autopilot in the loop, EKF2 state estimation, Gazebo physics with motor dynamics — on the larger PX4 X500;
3. **adds a nonlinear MPC** from the [design doc](docs/design-doc.md) and compares the two under identical conditions;
4. **records everything** in standard formats: ROS 2 bags (MCAP), CSV, metrics JSON, thesis-style figures (PNG/PDF), flight animations (MP4).

## 2. Controllers

Full equations and step-by-step derivations for all three controllers (LPV-MPC, constrained LPV-MPC, NMPC): [`docs/derivations.md`](docs/derivations.md).

### 2.1 LPV-MPC (thesis)

```
 reference          ┌───────────────────────┐  φ_ref, θ_ref  ┌───────────────────────┐  U2, U3, U4
 x, y, z, ψ   ───►  │ Position controller    │ ─────────────► │ LPV-MPC attitude       │ ───────────┐
                    │ feedback linearisation │                │ QP, model re-linearised│            │
                    │ poles −1, −2 · 2.5 Hz  │ ── U1 thrust ──┼────────────────────────┼─► mixer ──► rotors
                    └───────────▲───────────┘                └───────────▲───────────┘
                                └──────────────── full state ─────────────┘
```

Outer loop: feedback linearisation turns position errors into thrust U1 and roll/pitch references. Inner loop: an MPC on roll, pitch and yaw with a linear-parameter-varying (LPV) model rebuilt every step, solving a QP for the torques U2–U4. The constrained variant adds box limits on the torques from the rotor speed limits (OSQP; the thesis used `quadprog`).

### 2.2 Nonlinear MPC (design doc)

A 13-state model (position, velocity, quaternion, body rates) with collective thrust and body-rate commands as inputs; the body-rate loop is modelled as a first-order lag. Horizon 1 s (20 × 0.05 s), RK4, real-time iteration SQP with HPIPM via **acados**; thrust, rate and soft tilt constraints. It commands PX4's own rate controller (thrust + body rates), whereas the LPV-MPC commands the motors directly.

| | LPV-MPC (Gazebo) | NMPC (Gazebo) |
|---|---|---|
| Model | 6-state attitude LPV + feedback-linearised position loop | 13-state nonlinear, quaternion |
| Rates | attitude 50 Hz, position 2.5 Hz | 50 Hz |
| Horizon | 20 steps (0.4 s), constant | 20 nodes (1.0 s) |
| Output to PX4 | 4 motor speeds (direct actuator) | thrust + body rates (PX4 rate loop) |
| Solver | closed-form QP / OSQP | acados SQP-RTI + HPIPM |
| Delay compensation | 2-step state predictor | 2-step state predictor |

## 3. Simulation stack

Everything runs in one ARM64 Docker container on the Mac (no Rosetta): **PX4 v1.16.2 SITL** with **Gazebo Harmonic** (X500 model), **Micro XRCE-DDS** bridge, **ROS 2 Jazzy**, acados. The controller node subscribes to PX4's EKF2 odometry and publishes offboard setpoints; a launch file starts the whole stack, records an MCAP bag, and shuts down cleanly. One command runs an experiment end to end:

```bash
scripts/run_experiment.sh nmpc 1   # controller: lpv | lpv_constrained | nmpc ; trajectory 1..5
```

Each run produces `results/gazebo/<controller>/traj<N>/`: `bag/` (MCAP), `data.csv`, `metrics.json`, six figures (PNG + PDF), `flight.mp4`, `launch.log`.

## 4. Results

### 4.1 Trajectories

| # | Trajectory | Speed |
|---|---|---|
| 1 | Rising spiral, radius 2 m, 2 → 5 m height | ≈ 0.3 m/s |
| 2 | Expanding spiral, radius 2 → 22 m | up to ≈ 3.5 m/s |
| 3 | Straight line in 3D | ≈ 0.15 m/s |
| 4 | Wavy line, 2 m/s forward | ≈ 2 m/s |
| 5 | Circle with fast height oscillation (± 1.5 m) | ≈ 1.5 m/s vertical |

All runs are 100 s and start from the thesis initial condition (drone 2+ m away from the path start).

### 4.2 Gazebo comparison: LPV-MPC vs NMPC on the X500

RMS position error after the first 10 s, measured against the **same continuous trajectory** for every controller:

| # | LPV-MPC | LPV-MPC constrained | NMPC |
|---|---|---|---|
| 1 Rising spiral | 0.096 m | 0.092 m | **0.016 m** |
| 2 Expanding spiral | 0.525 m | 0.526 m | **0.066 m** |
| 3 Straight line | 0.051 m | 0.046 m | **0.015 m** |
| 4 Wavy line, 2 m/s | 0.471 m | 0.475 m | **0.051 m** |
| 5 Crown | 0.379 m | 0.381 m | **0.027 m** |
| Compute per 20 ms step (median) | 1.7–2.2 ms | 2.3 ms | 3.1–3.4 ms |

| NMPC, rising spiral | LPV-MPC, rising spiral |
|---|---|
| ![NMPC traj 1](results/gazebo/nmpc/traj1/traj3d.png) | ![LPV traj 1](results/gazebo/lpv/traj1/traj3d.png) |

![Error vs time, all trajectories](results/comparison/error_vs_time_grid.png)

The error-vs-time view shows *how* the LPV-MPC falls behind: its error grows steadily on the expanding spiral (2), sits at a constant lag on the 2 m/s wavy line (4), and oscillates on the crown (5), while the NMPC stays under ≈ 9 cm throughout.

**More charts** ([`results/comparison/`](results/comparison/README.md)): per-trajectory error vs time, [top-down path overlays](results/comparison/paths_top_traj4.png) and 3D overlays, [compute time vs the 20 ms budget](results/comparison/compute_time.png), [thesis reproduction vs Gazebo](results/comparison/thesis_vs_gazebo_lpv.png), [crown altitude](results/comparison/altitude_crown.png).

Videos of every run: [§4.3 Simulation videos](#43-simulation-videos). Full tables: [`results/summary.md`](results/summary.md).

**How to read these numbers**

- **The NMPC is 3–14× more accurate**, and the gap is largest on the fast trajectories (2, 4, 5). The LPV-MPC lags fast references by a nearly constant amount (≈ 0.47 m at 2 m/s on trajectory 4, i.e. ≈ 0.24 s): its outer loop is a fixed-gain feedback-linearising controller running at 2.5 Hz, while the NMPC plans the full 3D motion over a 1 s horizon.
- **The LPV-MPC reproduces the thesis behaviour**, including its known weakness: on the crown trajectory it overshoots the height (≈ 0.2–3.9 m vs a 0.5–3.5 m reference), as in the thesis' own Fig. A.22.
- **Constraints don't come into play for the LPV-MPC**: constrained and unconstrained runs are within 5 mm of each other because the torque limits are never reached (peak yaw torque 0.22 vs 0.27 N·m limit, roll/pitch ≤ 0.6 vs 2.9 N·m); the residual difference is run-to-run variation.
- **Max errors** (in `summary.md`) for the NMPC on trajectories 2 and 4 (0.5–0.9 m) occur only in the final second (t ≈ 99–100 s): with a 1 s horizon it sees the reference stop and starts braking early. Before t = 99 s its max error stays below 0.09 m.
- **Compute is far below the 20 ms budget** for both. Offline, the acados solve alone takes 0.3–0.5 ms (§4.5), so most of the ≈ 3 ms NMPC step in Gazebo is Python overhead (state conversion, latency predictor).
- `summary.md` also reports the error "vs logged ref" — what each controller actually tracked. For the LPV-MPC that is the thesis's 0.4 s-held next waypoint; it understates the LPV lag, so the table above uses the continuous reference for all controllers.

### 4.3 Simulation videos

All videos are replays of the recorded Gazebo flights (4× speed; previews below are shortened GIFs, the linked MP4s are full length).

**Gazebo renders** — the PX4 X500 model replayed in Gazebo from the logged poses; green spheres mark the reference path.

| NMPC — rising spiral | LPV-MPC — rising spiral |
|---|---|
| ![NMPC traj 1, Gazebo](results/comparison/gifs/gazebo_nmpc_traj1.gif) | ![LPV-MPC traj 1, Gazebo](results/comparison/gifs/gazebo_lpv_traj1.gif) |

| NMPC — crown (fast height oscillation) |
|---|
| ![NMPC traj 5, Gazebo](results/comparison/gifs/gazebo_nmpc_traj5.gif) |

**Side-by-side comparison** — all three controllers flying the same trajectory in sync (top-down path + live error vs the continuous reference).

![Comparison, wavy line 2 m/s](results/comparison/gifs/compare_traj4.gif)

![Comparison, rising spiral](results/comparison/gifs/compare_traj1.gif)

![Comparison, crown](results/comparison/gifs/compare_traj5.gif)

**All videos** (MP4):

| Trajectory | Side-by-side (all 3) | LPV-MPC: Gazebo · animation | LPV-MPC constrained: Gazebo · animation | NMPC: Gazebo · animation |
|---|---|---|---|---|
| 1 Rising spiral | [▶](results/comparison/videos/compare_traj1.mp4) | [Gazebo](results/gazebo/lpv/traj1/gazebo_render.mp4) · [3D](results/gazebo/lpv/traj1/flight.mp4) | [Gazebo](results/gazebo/lpv_constrained/traj1/gazebo_render.mp4) · [3D](results/gazebo/lpv_constrained/traj1/flight.mp4) | [Gazebo](results/gazebo/nmpc/traj1/gazebo_render.mp4) · [3D](results/gazebo/nmpc/traj1/flight.mp4) |
| 2 Expanding spiral | [▶](results/comparison/videos/compare_traj2.mp4) | [Gazebo](results/gazebo/lpv/traj2/gazebo_render.mp4) · [3D](results/gazebo/lpv/traj2/flight.mp4) | [Gazebo](results/gazebo/lpv_constrained/traj2/gazebo_render.mp4) · [3D](results/gazebo/lpv_constrained/traj2/flight.mp4) | [Gazebo](results/gazebo/nmpc/traj2/gazebo_render.mp4) · [3D](results/gazebo/nmpc/traj2/flight.mp4) |
| 3 Straight line | [▶](results/comparison/videos/compare_traj3.mp4) | [Gazebo](results/gazebo/lpv/traj3/gazebo_render.mp4) · [3D](results/gazebo/lpv/traj3/flight.mp4) | [Gazebo](results/gazebo/lpv_constrained/traj3/gazebo_render.mp4) · [3D](results/gazebo/lpv_constrained/traj3/flight.mp4) | [Gazebo](results/gazebo/nmpc/traj3/gazebo_render.mp4) · [3D](results/gazebo/nmpc/traj3/flight.mp4) |
| 4 Wavy line 2 m/s | [▶](results/comparison/videos/compare_traj4.mp4) | [Gazebo](results/gazebo/lpv/traj4/gazebo_render.mp4) · [3D](results/gazebo/lpv/traj4/flight.mp4) | [Gazebo](results/gazebo/lpv_constrained/traj4/gazebo_render.mp4) · [3D](results/gazebo/lpv_constrained/traj4/flight.mp4) | [Gazebo](results/gazebo/nmpc/traj4/gazebo_render.mp4) · [3D](results/gazebo/nmpc/traj4/flight.mp4) |
| 5 Crown | [▶](results/comparison/videos/compare_traj5.mp4) | [Gazebo](results/gazebo/lpv/traj5/gazebo_render.mp4) · [3D](results/gazebo/lpv/traj5/flight.mp4) | [Gazebo](results/gazebo/lpv_constrained/traj5/gazebo_render.mp4) · [3D](results/gazebo/lpv_constrained/traj5/flight.mp4) | [Gazebo](results/gazebo/nmpc/traj5/gazebo_render.mp4) · [3D](results/gazebo/nmpc/traj5/flight.mp4) |

### 4.4 Thesis reproduction (Python, ideal plant)

Thesis drone (Hummingbird), ideal nonlinear plant, true state, no noise, thesis settings (10 Hz attitude MPC, shrinking 4-step horizon).

| 3D path | Attitude vs reference |
|---|---|
| ![3D path](results/matlab_port/unconstrained/traj1/traj3d.png) | ![Angles](results/matlab_port/unconstrained/traj1/angles.png) |

The drone converges onto the spiral within ≈ 5 s and tracks it; roll/pitch transients peak near ±0.25 rad and settle; thrust settles at 6.85 N (= m·g). This matches the thesis figures in shape. RMS error after 10 s vs the continuous trajectory: 0.13 / 0.88 / 0.06 / 0.81 / 0.43 m on trajectories 1–5; constrained and unconstrained runs are identical because the torque limits are never reached (peak 0.14 N·m vs ±0.39–0.95 N·m limits).

Not an exact numerical match: the published figures used Q = S = R = I and no acceleration feedforward, whereas the MATLAB code shipped with them (ported here) uses 10·I and feedforward; no MATLAB output was available for a point-by-point comparison.

### 4.5 Offline NMPC

The NMPC was first validated offline on its own model with the identified PX4 rate-loop lag (0.07 s) and 2-step command delay, with the 2-step latency predictor and 1 m reference cap: 0.2–3.8 cm RMS on the five trajectories, 0.3–0.5 ms median solve time. Results in [`results/nmpc_offline/`](results/nmpc_offline/).

## 5. What it took to fly the thesis controller on a real flight stack

The thesis controller works on an ideal plant; flying it through PX4 in Gazebo surfaced a chain of issues. Each was diagnosed from logs before being fixed, and the thesis reproduction (§4.4) still uses the original settings.

| Problem | Evidence | Fix |
|---|---|---|
| **Shrinking horizon diverges on the X500** | Diverges in 2 s even on the ideal plant. With forward-Euler discretisation a torque change reaches the angle 2 steps later (∝ Ts²/I), so the 2- and 1-step horizons have almost no authority; fine for the light Hummingbird at 10 Hz (Ts²/I ≈ 2.9), not for the X500 at the same 10 Hz (≈ 0.42) | Constant 20-step horizon, attitude MPC at 50 Hz |
| **Loop latency** | Diverged in < 1 s in Gazebo; reproduced offline with a 2-step command delay plus motor lag | Predict the state forward through the in-flight commands before solving (both controllers) |
| **Motor saturation at start-up** | First thrust request 30–41 N vs 34.2 N maximum → no torque headroom, tilt-aborts | Thrust cap at 85 %, tilt limit 0.5 rad, anti-windup on the incremental MPC, 1 m cap on the position error fed to the outer loop |
| **Estimator resets mid-flight** | ~1 m position jumps every ≈ 36 s; PX4 log showed the land detector declaring "landed" at 2–5 m altitude, because in direct-actuator mode PX4 receives no thrust setpoint | Publish a thrust setpoint alongside the motor commands; arm only after EKF2 has converged; 3 s hover before the trajectory; `EKF2_MAG_TYPE` init-only, `EKF2_GPS_DELAY` 0 |
| **NMPC attitude singularity** | Rate and thrust commands slammed to their limits at every yaw ≡ ±π crossing | Closed-form quaternion frame conversion |
| **Unsafe landing** | PX4's land command never completed; motors were cut at ≈ 5 m | Controller-flown descent, touchdown detection, then disarm |
| **CPU starvation** | Other workloads on the Mac pushed compute from 2 ms to 30–50 ms → crashes | Runs flown on an otherwise idle host; each run flagged invalid if > 1 % of steps exceed 20 ms or the EKF resets |

## 6. Repository layout

```
src/mpc_quad/        controller code in pure Python (no ROS): thesis port, NMPC, frames, latency predictor, metrics, plots
tests/               pytest suite (unit, closed-loop, latency, frames, metrics, lifecycle)
ros2_ws/             ROS 2 package: LPV and NMPC nodes, shared PX4 offboard lifecycle, launch file, configs
docker/              ARM64 image: PX4 v1.16.2 SITL, Gazebo Harmonic, ROS 2 Jazzy, acados
scripts/             run_experiment.sh, bag_to_csv.py, make_report.py, make_video.py, make_comparison.py, render_replay.py
results/             one folder per run (bag, CSV, metrics, figures, video), summary.md, comparison/ (charts + videos)
docs/                controller derivations, NMPC design doc, acados setup notes
```

## 7. How to run

**Python only** (any machine, [uv](https://docs.astral.sh/uv/)):

```bash
uv sync
uv run pytest                                              # tests (NMPC tests skip without acados)
uv run python -m mpc_quad.sim --traj 1 --out /tmp/traj1    # thesis reproduction, one trajectory
uv run python scripts/make_report.py results               # rebuild figures, metrics, summary.md
```

The NMPC needs acados; see [`docs/nmpc-setup.md`](docs/nmpc-setup.md).

**Full simulator** (Docker, native ARM64; details in [`docker/README.md`](docker/README.md)):

```bash
docker compose -f docker/docker-compose.yml build      # ~1 h the first time (builds PX4)
docker compose -f docker/docker-compose.yml up -d
docker compose -f docker/docker-compose.yml exec sim bash -c \
  "source /opt/ros/jazzy/setup.bash && source /opt/px4_ws/install/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install"
scripts/run_experiment.sh lpv 1          # or lpv_constrained / nmpc, trajectory 1..5
uv run python scripts/make_report.py results
uv run python scripts/make_comparison.py charts   # and: ... videos
```

The host needs `uv sync` and `ffmpeg` (for the videos).

## 8. Limitations

- **Simulation only.** No hardware flights; the Gazebo X500 model, PX4 SITL and EKF2 are realistic but idealised (no wind, ideal sensors apart from simulated noise).
- **Videos are replays**: the Gazebo renders replay the logged poses through Gazebo's renderer (software rendering, no GPU in Docker on Apple Silicon); they show the recorded flights, not a live capture during the flight.
- **Thesis comparison is qualitative**: shapes match the thesis figures; no MATLAB output was available for a numerical comparison.
- **Tuning**: the X500 deployment changes (horizon, rates, limits, predictor) are documented above; weights were kept at the MATLAB-code values (Q = S = R = 10·I) for the LPV-MPC and not extensively tuned for the NMPC.
- **Out of scope** from the design doc: obstacle avoidance, disturbance observer, direct-motor NMPC.

## 9. References

- M. Misin, *Model Predictive Controller of a UAV using the LPV approach*, Master's thesis, ETSEIB – Universitat Politècnica de Catalunya, 2020.
- M. Misin, *Applied Control Systems for Engineers 2 – UAV drone control* (online course), source of the MATLAB implementation the Python port follows.
- R. Verschueren et al., *acados — a modular open-source framework for fast embedded optimal control*, Math. Prog. Comp., 2022.
- [PX4 Autopilot](https://px4.io/) · [Gazebo](https://gazebosim.org/) · [ROS 2](https://docs.ros.org/en/jazzy/) · [OSQP](https://osqp.org/) · [acados](https://docs.acados.org/)

## License

The code in this repository is released under the [MIT License](LICENSE). The thesis and course material it builds on are © Mark Misin and are not included or covered by this license.
