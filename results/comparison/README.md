# Controller comparison (Gazebo X500: LPV-MPC, LPV-MPC constrained, NMPC)

All errors are 3D position error vs the continuous reference `mpc_quad.trajectory.generate(n)` (interpolated at t, `mpc_quad.metrics.cont_error`), post-trajectory rows (finished==1) excluded; RMS is for t > 10 s. Regenerate: `uv run python scripts/make_comparison.py charts|videos`. Each chart has a .png and .pdf.

Colours: LPV-MPC blue, LPV-MPC constrained orange, NMPC green, reference grey dashed, thesis reproduction (Hummingbird) amber.

- `rmse_by_trajectory` - RMS 3D error per trajectory, three controllers (cm).
- `error_vs_time_traj{1..5}` - 3D error vs time per trajectory; first 10 s shaded (excluded from RMS).
- `error_vs_time_grid` - the five above as small multiples on a shared y-scale.
- `paths_top_traj{1..5}` - top-down x-y paths against the reference (primary path view).
- `paths3d_traj{1..5}` - the same paths in 3D.
- `compute_time` - per-step solve time per controller (all trajectories pooled) vs the 20 ms budget; linear axis.
- `thesis_vs_gazebo_lpv` - thesis reproduction (Hummingbird, ideal plant, 10 Hz) vs Gazebo LPV-MPC vs Gazebo NMPC, RMS per trajectory; different vehicle, so indicative only.
- `altitude_crown` - trajectory 5 z(t): LPV-MPC overshoots the altitude oscillation (peaks ~3.9 m vs 3.5 m reference).
- `videos/compare_traj{1..5}.mp4` - synchronised flights of the three controllers, 4x speed, 25 fps: top-down trails and markers plus live error vs time.
