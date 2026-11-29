# Gazebo replay renders

`scripts/render_replay.py <ctrl> <traj> [--speed 4] [--fps 25] [--csv FILE] [--out FILE]` replays a
logged flight (`results/gazebo/<ctrl>/traj<N>/data.csv`) in Gazebo Harmonic and writes
`gazebo_render.mp4` next to it. These are replays of the recorded flights, not new flights.

Run inside `docker-sim-1` (needs `python3-gz-transport13`, `python3-gz-msgs10`, `gz sim`, `ffmpeg` with drawtext):

    docker exec docker-sim-1 bash -c 'cd /workspace && python3 scripts/render_replay.py nmpc 1'

How it works: PX4 is not started. A generated world holds a static X500 (teleported with
`/world/replay/set_pose` each frame from the interpolated x,y,z,phi,theta,psi), a chase camera sensor,
green spheres along the reference path (1 per second) and posts on a grid for motion cues. The sim is
paused; one `multi_step` per frame, the camera image is read via gz-transport and piped to ffmpeg
(H.264, caption overlay). Headless via `gz sim -s --headless-rendering` with `LIBGL_ALWAYS_SOFTWARE=1`;
`GZ_SIM_RESOURCE_PATH` points at the PX4 models dir (x500 includes `model://x500_base`).

Notes: data.csv positions are already ENU world frame (spawn offset applied), used as-is; the final
descent rows are kept. 25 fps at 4x time compression. Rendering takes about 0.4 s/frame (software GL, ARM64).
Take the shared gazebo lock before running if other flights may be in progress.
