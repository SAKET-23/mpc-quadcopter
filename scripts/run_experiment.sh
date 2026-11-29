#!/usr/bin/env bash
# Usage (host): [PROJECT=docker] scripts/run_experiment.sh <lpv|lpv_constrained|nmpc> <traj 1-5>
# PROJECT selects the compose project, so two runs can go in parallel (PROJECT=sim2 FOXGLOVE_PORT=8766 docker compose ... up).
# Does not rebuild summary.md; run `uv run python scripts/make_report.py results` once after all runs.
set -euo pipefail
ctrl=${1:?controller}; traj=${2:?traj}
PROJECT=${PROJECT:-docker}
case $ctrl in lpv | lpv_constrained | nmpc) ;; *) echo "controller must be lpv|lpv_constrained|nmpc" >&2; exit 2 ;; esac
case $traj in [1-5]) ;; *) echo "traj must be 1..5" >&2; exit 2 ;; esac
cd "$(dirname "$0")/.."
d=results/gazebo/$ctrl/traj$traj
mkdir -p "$d"
rm -f "$d"/data.csv "$d"/flight.mp4 "$d"/metrics.json "$d"/*.png "$d"/*.pdf
docker compose -p "$PROJECT" -f docker/docker-compose.yml exec -T sim bash -c "
  set -eo pipefail; source /opt/ros/jazzy/setup.bash; source /opt/px4_ws/install/setup.bash
  source /workspace/ros2_ws/install/setup.bash
  ros2 launch mpc_quad_ros experiment.launch.py controller:=$ctrl traj:=$traj
  python3 /workspace/scripts/bag_to_csv.py /workspace/$d/bag /workspace/$d/data.csv"
uv run python scripts/make_video.py "$d/data.csv" "$d/flight.mp4"
uv run python scripts/make_report.py results --runs "$d"
