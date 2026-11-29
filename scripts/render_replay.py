#!/usr/bin/env python3
"""Replay a logged flight (data.csv) in Gazebo Harmonic and encode a video.

Run inside docker-sim-1:  python3 scripts/render_replay.py <ctrl> <traj> [--speed 4] [--fps 25]
No PX4: a static X500 is teleported with /world/replay/set_pose, one paused sim step per frame,
rendered by a chase camera sensor (headless ogre2, software GL).
"""
import argparse, csv, math, os, subprocess, sys, tempfile, threading, time
import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

X500 = "/opt/PX4-Autopilot/Tools/simulation/gz/models/x500"
W, H = 1280, 720
CAM_OFF = np.array([0.0, -7.0, 4.0])  # chase camera offset from drone, world frame (ENU)


def sdf(ref, bbox):
    s = ""
    for i, (x, y, z) in enumerate(ref):  # reference path: small green spheres
        s += (f'<model name="r{i}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="l"><visual name="v">'
              '<geometry><sphere><radius>0.06</radius></sphere></geometry><material><ambient>0 0.8 0 1</ambient>'
              '<diffuse>0 0.8 0 1</diffuse></material></visual></link></model>')
    (x0, y0), (x1, y1) = bbox  # posts on a grid give motion cues over the featureless ground
    step = 2.0 if max(x1 - x0, y1 - y0) < 20 else 10.0
    xs = np.arange(math.floor((x0 - 10) / step) * step, x1 + 10, step)
    ys = np.arange(math.floor((y0 - 10) / step) * step, y1 + 10, step)
    for a in xs[:40]:
        for b in ys[:60]:
            if (round(a / step) + round(b / step)) % 2 == 0:
                s += (f'<model name="p{len(s)}"><static>true</static><pose>{a} {b} 0.25 0 0 0</pose><link name="l"><visual name="v">'
                      '<geometry><box><size>0.2 0.2 0.5</size></box></geometry><material><ambient>0.7 0.2 0.2 1</ambient>'
                      '<diffuse>0.7 0.2 0.2 1</diffuse></material></visual></link></model>')
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="replay">
<physics type="ode"><max_step_size>0.004</max_step_size></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>0.5 0.5 0.5 1</ambient><background>0.55 0.7 0.9 1</background><shadows>false</shadows></scene>
<light name="sun" type="directional"><pose>0 0 50 0 0 0</pose><direction>-0.3 0.2 -0.9</direction><diffuse>0.9 0.9 0.9 1</diffuse></light>
<model name="ground"><static>true</static><link name="l"><visual name="v"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
<material><ambient>0.45 0.55 0.4 1</ambient><diffuse>0.45 0.55 0.4 1</diffuse></material></visual></link></model>
<include><uri>file://{X500}</uri><name>x500</name><static>true</static><pose>0 0 0 0 0 0</pose></include>
<model name="cam"><static>true</static><pose>0 -7 4 0 0.5 1.5708</pose><link name="l"><sensor name="c" type="camera">
<camera><horizontal_fov>1.1</horizontal_fov><image><width>{W}</width><height>{H}</height></image><clip><near>0.1</near><far>1000</far></clip></camera>
<always_on>1</always_on><update_rate>1000</update_rate><topic>/replay_cam</topic></sensor></link></model>
{s}</world></sdf>'''


def pose_msg(name, p, rpy=(0, 0, 0)):
    m = Pose(); m.name = name
    m.position.x, m.position.y, m.position.z = map(float, p)
    r, pi, y = rpy  # ZYX -> quaternion
    cr, sr, cp, sp, cy, sy = math.cos(r/2), math.sin(r/2), math.cos(pi/2), math.sin(pi/2), math.cos(y/2), math.sin(y/2)
    m.orientation.w, m.orientation.x = cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy
    m.orientation.y, m.orientation.z = cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ctrl"); ap.add_argument("traj")
    ap.add_argument("--speed", type=float, default=4); ap.add_argument("--fps", type=int, default=25)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--csv"); ap.add_argument("--out")
    a = ap.parse_args()
    d = f"/workspace/results/gazebo/{a.ctrl}/traj{a.traj}"
    rows = list(csv.DictReader(open(a.csv or f"{d}/data.csv")))
    col = lambda k: np.array([float(r[k]) for r in rows])
    t, pos = col("t"), np.c_[col("x"), col("y"), col("z")]
    ang = np.c_[col("phi"), col("theta"), np.unwrap(col("psi"))]
    ref = np.c_[col("x_ref"), col("y_ref"), col("z_ref")]
    ref = ref[~np.isnan(ref).any(1)][::50]  # 1 point per second; shortcut: whole log kept, incl. final descent
    bbox = (pos[:, :2].min(0), pos[:, :2].max(0))
    out = a.out or f"{d}/gazebo_render.mp4"
    n = int(t[-1] * 1.0 / a.speed * a.fps)
    if a.max_frames: n = min(n, a.max_frames)

    tmp = tempfile.mkdtemp(); world = f"{tmp}/replay.sdf"
    open(world, "w").write(sdf(ref, bbox))
    env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1", GZ_SIM_RESOURCE_PATH=os.path.dirname(X500))
    gz = subprocess.Popen(["gz", "sim", "-s", "--headless-rendering", world], env=env,
                          stdout=open(f"{tmp}/gz.log", "w"), stderr=subprocess.STDOUT)
    cap = (f"drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf:fontcolor=white:fontsize=28:box=1:boxcolor=black@0.5:x=20:y=20:"
           f"text='{a.ctrl.upper()}  traj{a.traj}  t=%{{eif\\:n*{a.speed}/{a.fps}\\:d}} s  ({a.speed:g}x)'")
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(a.fps),
                           "-i", "-", "-vf", cap, "-c:v", "libx264", "-crf", "26", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out],
                          stdin=subprocess.PIPE)
    node = Node(); got = threading.Event(); last = {}
    def cb(m): last["d"] = m.data; got.set()
    try:
        assert node.subscribe(Image, "/replay_cam", cb)
        for _ in range(120):  # wait for world services
            if node.request("/world/replay/set_pose", pose_msg("x500", (0, 0, 0)), Pose, Boolean, 1000)[0]: break
            time.sleep(1)
        else: raise RuntimeError("world never came up; see " + tmp + "/gz.log")
        t0 = time.time()
        for i in range(n):
            tt = i * a.speed / a.fps
            p = np.array([np.interp(tt, t, pos[:, k]) for k in range(3)])
            r = [np.interp(tt, t, ang[:, k]) for k in range(3)]
            c = p + CAM_OFF  # look at drone: yaw +90deg, pitch down
            node.request("/world/replay/set_pose", pose_msg("x500", p, r), Pose, Boolean, 1000)
            node.request("/world/replay/set_pose", pose_msg("cam", c, (0, math.atan2(CAM_OFF[2], -CAM_OFF[1]), math.pi / 2)), Pose, Boolean, 1000)
            got.clear()
            wc = WorldControl(); wc.multi_step = 1
            node.request("/world/replay/control", wc, WorldControl, Boolean, 1000)
            # frame after the step carries the new pose; take the second image to be safe
            for _ in range(2):
                got.clear()
                if not got.wait(30): raise RuntimeError("no camera image")
                if _ == 0: node.request("/world/replay/control", wc, WorldControl, Boolean, 1000)
            ff.stdin.write(last["d"])
            if i % 25 == 0: print(f"frame {i}/{n} {(time.time()-t0)/(i+1):.2f} s/frame", flush=True)
        print(f"done {n} frames, {(time.time()-t0)/n:.2f} s/frame -> {out}")
    finally:
        ff.stdin.close(); ff.wait(); gz.terminate()
        try: gz.wait(10)
        except subprocess.TimeoutExpired: gz.kill()


if __name__ == "__main__":
    main()
