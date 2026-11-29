# Results summary

"vs logged ref" = what each controller tracked (LPV: 0.4 s-held next waypoint, includes look-ahead of about speed x 0.2-0.4 s;
NMPC: interpolated reference); "vs continuous ref" = the same continuous trajectory for all controllers - use this column to compare controllers.
">10 s" columns exclude take-off/approach (t < 10 s); peak abs U is over the whole run. Aborted runs are marked as such.
Full metrics: each run's `metrics.json`.
Valid run (PX4 runs): no EKF resets after t=0 and at most 1% of control steps over 20 ms; invalid runs are marked INVALID.
Compute time: the LPV node times predictor + controller, the NMPC node times the whole step. The LPV reference clock counts
control steps, NMPC uses PX4 timestamps (equivalent when no steps are missed, which validity checks).
Offline NMPC config: plant lag 0.07 s + 2-step command delay, model tau 0.07 s, latency predictor 2 steps, reference cap 1.0 m.

## Thesis reproduction – Hummingbird, ideal plant

Compute time = QP solve time per step.

| run | RMSE 3D vs logged ref >10 s [m] | max err vs logged ref >10 s [m] | RMSE 3D vs continuous ref >10 s [m] | max err vs continuous ref >10 s [m] | final err [m] | RMSE phi >10 s [deg] | RMSE theta >10 s [deg] | RMSE psi >10 s [deg] | compute time per step [ms] (median / p99) | peak abs U2 [Nm] | peak abs U3 [Nm] | peak abs U4 [Nm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| matlab_port/constrained/traj1 | 0.087 | 0.128 | 0.127 | 0.128 | 0.127 | 0.00 | 0.00 | 0.00 | 0.25 / 0.33 | 0.070 | 0.049 | 0.027 |
| matlab_port/constrained/traj2 | 0.606 | 1.385 | 0.882 | 1.385 | 1.385 | 0.01 | 0.00 | 0.00 | 0.25 / 0.33 | 0.096 | 0.080 | 0.095 |
| matlab_port/constrained/traj3 | 0.040 | 0.058 | 0.058 | 0.058 | 0.058 | 0.00 | 0.00 | 0.00 | 0.24 / 0.31 | 0.049 | 0.023 | 0.058 |
| matlab_port/constrained/traj4 | 0.552 | 0.810 | 0.805 | 0.810 | 0.800 | 0.01 | 0.00 | 0.00 | 0.24 / 0.32 | 0.143 | 0.135 | 0.129 |
| matlab_port/constrained/traj5 | 0.323 | 0.581 | 0.426 | 0.596 | 0.313 | 0.01 | 0.00 | 0.00 | 0.25 / 0.55 | 0.073 | 0.038 | 0.025 |
| matlab_port/unconstrained/traj1 | 0.087 | 0.128 | 0.127 | 0.128 | 0.127 | 0.00 | 0.00 | 0.00 | 0.06 / 0.10 | 0.070 | 0.049 | 0.027 |
| matlab_port/unconstrained/traj2 | 0.606 | 1.385 | 0.882 | 1.385 | 1.385 | 0.01 | 0.00 | 0.00 | 0.06 / 0.12 | 0.096 | 0.080 | 0.095 |
| matlab_port/unconstrained/traj3 | 0.040 | 0.058 | 0.058 | 0.058 | 0.058 | 0.00 | 0.00 | 0.00 | 0.06 / 0.10 | 0.049 | 0.023 | 0.058 |
| matlab_port/unconstrained/traj4 | 0.552 | 0.810 | 0.805 | 0.810 | 0.800 | 0.01 | 0.00 | 0.00 | 0.06 / 0.10 | 0.143 | 0.135 | 0.129 |
| matlab_port/unconstrained/traj5 | 0.323 | 0.581 | 0.426 | 0.596 | 0.313 | 0.01 | 0.00 | 0.00 | 0.06 / 0.12 | 0.073 | 0.038 | 0.025 |

## Gazebo – X500 LPV-MPC

Compute time = control step time per step, including the latency predictor.

| run | RMSE 3D vs logged ref >10 s [m] | max err vs logged ref >10 s [m] | RMSE 3D vs continuous ref >10 s [m] | max err vs continuous ref >10 s [m] | final err [m] | RMSE phi >10 s [deg] | RMSE theta >10 s [deg] | RMSE psi >10 s [deg] | compute time per step [ms] (median / p99) | peak abs U2 [Nm] | peak abs U3 [Nm] | peak abs U4 [Nm] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gazebo/lpv/traj1 | 0.065 | 0.136 | 0.096 | 0.137 | 0.102 | 0.12 | 0.25 | 0.86 | 1.74 / 2.70 | 0.140 | 0.183 | 0.061 |
| gazebo/lpv/traj2 | 0.282 | 0.846 | 0.525 | 0.872 | 0.834 | 0.25 | 1.52 | 0.85 | 1.79 / 4.26 | 0.196 | 0.241 | 0.260 |
| gazebo/lpv/traj3 | 0.039 | 0.091 | 0.051 | 0.092 | 0.044 | 0.12 | 0.15 | 0.02 | 2.22 / 9.77 | 0.090 | 0.090 | 0.200 |
| gazebo/lpv/traj4 | 0.251 | 0.513 | 0.471 | 0.521 | 0.472 | 0.31 | 1.36 | 0.09 | 1.93 / 2.76 | 0.115 | 0.578 | 0.057 |
| gazebo/lpv/traj5 | 0.283 | 0.577 | 0.379 | 0.597 | 0.281 | 0.14 | 0.25 | 0.86 | 1.89 / 3.80 | 0.166 | 0.122 | 0.061 |
| gazebo/lpv_constrained/traj1 | 0.061 | 0.119 | 0.092 | 0.121 | 0.101 | 0.14 | 0.25 | 0.86 | 2.34 / 2.72 | 0.140 | 0.161 | 0.065 |
| gazebo/lpv_constrained/traj2 | 0.282 | 0.840 | 0.526 | 0.865 | 0.812 | 0.24 | 1.52 | 0.85 | 2.33 / 2.65 | 0.222 | 0.259 | 0.223 |
| gazebo/lpv_constrained/traj3 | 0.033 | 0.085 | 0.046 | 0.087 | 0.035 | 0.13 | 0.16 | 0.02 | 2.32 / 2.69 | 0.090 | 0.087 | 0.198 |
| gazebo/lpv_constrained/traj4 | 0.253 | 0.513 | 0.475 | 0.521 | 0.476 | 0.32 | 1.36 | 0.09 | 2.34 / 2.67 | 0.112 | 0.589 | 0.045 |
| gazebo/lpv_constrained/traj5 | 0.287 | 0.568 | 0.381 | 0.590 | 0.274 | 0.13 | 0.25 | 0.86 | 2.31 / 2.68 | 0.192 | 0.115 | 0.173 |

## Offline NMPC – X500 model

Compute time = NLP solve time per step (U2..U4 are body-rate commands, no attitude reference).

| run | RMSE 3D vs logged ref >10 s [m] | max err vs logged ref >10 s [m] | RMSE 3D vs continuous ref >10 s [m] | max err vs continuous ref >10 s [m] | final err [m] | RMSE psi >10 s [deg] | compute time per step [ms] (median / p99) | max U1 thrust [N] |
|---|---|---|---|---|---|---|---|---|
| nmpc_offline/traj1 | 0.004 | 0.085 | 0.004 | 0.085 | 0.085 | 1.00 | 0.43 / 1.18 | 29.07 |
| nmpc_offline/traj2 | 0.038 | 0.879 | 0.038 | 0.879 | 0.879 | 1.08 | 0.41 / 1.47 | 29.07 |
| nmpc_offline/traj3 | 0.002 | 0.039 | 0.002 | 0.039 | 0.039 | 0.00 | 0.32 / 0.76 | 29.07 |
| nmpc_offline/traj4 | 0.022 | 0.515 | 0.022 | 0.515 | 0.515 | 0.05 | 0.43 / 0.96 | 29.07 |
| nmpc_offline/traj5 | 0.022 | 0.237 | 0.022 | 0.237 | 0.237 | 1.00 | 0.46 / 0.76 | 29.07 |

## Gazebo – X500 NMPC

Compute time = control step time per step, including the latency predictor (U2..U4 are body-rate commands).

| run | RMSE 3D vs logged ref >10 s [m] | max err vs logged ref >10 s [m] | RMSE 3D vs continuous ref >10 s [m] | max err vs continuous ref >10 s [m] | final err [m] | RMSE psi >10 s [deg] | compute time per step [ms] (median / p99) | max U1 thrust [N] |
|---|---|---|---|---|---|---|---|---|
| gazebo/nmpc/traj1 | 0.016 | 0.083 | 0.016 | 0.091 | 0.083 | 0.93 | 3.37 / 4.10 | 29.07 |
| gazebo/nmpc/traj2 | 0.043 | 0.899 | 0.066 | 0.917 | 0.899 | 1.04 | 3.14 / 3.84 | 29.07 |
| gazebo/nmpc/traj3 | 0.015 | 0.043 | 0.015 | 0.045 | 0.043 | 0.03 | 3.27 / 3.98 | 29.07 |
| gazebo/nmpc/traj4 | 0.028 | 0.518 | 0.051 | 0.529 | 0.518 | 0.06 | 3.21 / 3.88 | 29.07 |
| gazebo/nmpc/traj5 | 0.020 | 0.218 | 0.027 | 0.232 | 0.218 | 0.93 | 3.26 / 4.03 | 29.07 |
