# SITL environment (linux/arm64): PX4 v1.16.2 + Gazebo Harmonic + ROS 2 Jazzy + acados

Pins: base image `ros:jazzy-ros-base-noble` by digest (Dockerfile line 2; bump deliberately), PX4 v1.16.2, px4_msgs release/1.16,
Micro-XRCE-DDS-Agent v2.4.3, Gazebo Harmonic (OSRF apt), acados v0.5.3 + t_renderer v0.2.1 in `/opt/acados`
(`ACADOS_SOURCE_DIR`/`LD_LIBRARY_PATH` set by the image; same version as the host, see `docs/nmpc-setup.md`).

## Build and start (host)

    docker compose -f docker/docker-compose.yml build      # full build re-clones PX4: ~1 h, needs ~8 GB Docker RAM (JOBS=4)
    docker compose -f docker/docker-compose.yml up -d
    docker compose -f docker/docker-compose.yml exec sim bash

The repo is mounted at `/workspace`. `PROJECT=<name>` / `FOXGLOVE_PORT=<port>` select a second compose stack
(`docker compose -p <name> ...`); run only one sim at a time on a quiet host, otherwise runs are marked invalid.

## One-command experiment (host)

    scripts/run_experiment.sh <lpv|lpv_constrained|nmpc> <1..5>

Launches inside the container, converts the bag to `data.csv`, renders `flight.mp4` and updates the run's report (not `summary.md`;
run `uv run python scripts/make_report.py results` after all runs). Check `valid` in `metrics.json`.

## Manual use (inside the container)

Sourcing order: `/opt/ros/jazzy/setup.bash`, then `/opt/px4_ws/install/setup.bash` (the image's bashrc does both in `exec sim bash`),
then, after a colcon build, `/workspace/ros2_ws/install/setup.bash`.

    cd /workspace/ros2_ws && colcon build --symlink-install   # re-run after editing anything in the package (install/ holds copies)
    source install/setup.bash
    ros2 launch mpc_quad_ros experiment.launch.py controller:=lpv traj:=1   # lpv | lpv_constrained | nmpc; ~2.5 min wall (RTF ~1)

`mpc_quad` is imported from `/workspace/src` (`MPC_SRC`, set on `PYTHONPATH` by the launch file; no pip install).
Output: bag in `/workspace/results/gazebo/<controller>/traj<N>/bag` (override with `out_dir:=`); `/mpc/log` columns are in
`mpc_quad_ros/log_layout.py`. Convert with `python3 /workspace/scripts/bag_to_csv.py <bag> <data.csv>`.

The launch starts the XRCE agent, PX4 SITL (`tail -f /dev/null | make px4_sitl gz_x500`, headless; stdin must stay open or `pxh>` floods),
the bag recorder and the node, and kills everything when the node exits. At start and exit it kills px4/gz/MicroXRCEAgent by name,
including processes it did not start. Config: `config/x500_lpv.yaml` or `config/x500_nmpc.yaml` (the spawn position `spawn_offset`
feeds both `PX4_GZ_MODEL_POSE` and the node).

Flight sequence and landing: the node arms, flies the trajectory, then a controller-flown descent and disarm (`lifecycle.py`,
`px4_offboard.py`); PX4 NAV_LAND is not used.

## PX4 params (`.post` mechanism)

`config/px4_sitl.params` (`NAME VALUE` lines) is written as `param set` lines into PX4's `airframes/4001_gz_x500.post` at launch
(removed on exit). The `.post` runs after the airframe's `set-default` lines, which override `PX4_PARAM_*` env vars, so env vars do not work.
Before that the launch runs `make px4_sitl` (no-op when up to date) so a ROMFS re-extraction cannot wipe the `.post` or the
`px4-rc.gzsim` yaw-pose patch, and it deletes `rootfs/parameters*.bson`. Current params: no RC/GCS (`COM_RC_IN_MODE 4`, `NAV_DLL_ACT 0`,
`NAV_RCL_ACT 0`, `COM_RCL_EXCEPT 4`, `COM_OF_LOSS_T 5`), no auto-disarm around landing (`COM_DISARM_PRFLT 0`, `COM_DISARM_LAND 0`),
EKF (`EKF2_GPS_DELAY 0`, `EKF2_MAG_TYPE 6`).

## NMPC

Rate controller, Mode A; the node compiles the solver into `/tmp/acados_nmpc` at start (~30 s; delete it after changing `nmpc.py`).
Thrust: `thrust_body[2] = -u`, u = motor command = (sqrt(T/(4 ct)) - 150) / 850.

## Smoke test of the stack

    MicroXRCEAgent udp4 -p 8888 &
    cd /opt/PX4-Autopilot && (tail -f /dev/null | HEADLESS=1 make px4_sitl gz_x500) &   # keep stdin open
    ros2 topic list | grep fmu
    timeout 10 ros2 topic hz /fmu/out/vehicle_odometry

Stop: `pkill -x px4; pkill MicroXRCEAgent; pkill -f 'gz sim'`.
