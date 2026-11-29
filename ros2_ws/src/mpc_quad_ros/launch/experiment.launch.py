"""Run one Gazebo experiment: XRCE agent + PX4 SITL (headless) + LPV-MPC or NMPC node (controller:=nmpc) + rosbag; shuts down when the node exits."""
import os
import shutil
import subprocess
import sys

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

PX4_DIR = "/opt/PX4-Autopilot"
MPC_SRC = os.environ.get("MPC_SRC", "/workspace/src")  # makes mpc_quad importable (no pip install needed)
POST = PX4_DIR + "/build/px4_sitl_default/etc/init.d-posix/airframes/4001_gz_x500.post"
# stale processes from an earlier run are killed by name (also ones not started by this launch)
KILL = "pkill -x px4; pkill -f '[g]z sim'; pkill -f '[r]uby.*gz'; pkill -x MicroXRCEAgent; pkill -f '[t]ail -f /dev/null'; true"
# rc.gzsim only honours x,y,z of PX4_GZ_MODEL_POSE; add the yaw (6th field) as an orientation (idempotent)
RC_GZSIM = PX4_DIR + "/build/px4_sitl_default/etc/init.d-posix/px4-rc.gzsim"
POSE_OLD = "pose: { position: { x: ${pos_x}, y: ${pos_y}, z: ${pos_z} } }"
POSE_NEW = ("pose: { position: { x: ${pos_x}, y: ${pos_y}, z: ${pos_z} }, orientation: { "
            "z: $(echo ${PX4_GZ_MODEL_POSE} | awk -F, '{printf \"%.6f\", sin(($6+0)/2)}'), "
            "w: $(echo ${PX4_GZ_MODEL_POSE} | awk -F, '{printf \"%.6f\", cos(($6+0)/2)}') } }")


def _setup(context):
    sys.path.insert(0, MPC_SRC)
    from mpc_quad.trajectory import generate  # noqa: E402

    subprocess.run(KILL, shell=True)
    # build first (no-op when up to date): a ROMFS re-extraction would wipe the .post and the pose patch below
    subprocess.run(["make", "px4_sitl"], cwd=PX4_DIR, check=True)
    text = open(RC_GZSIM).read()
    if POSE_OLD in text:
        open(RC_GZSIM, "w").write(text.replace(POSE_OLD, POSE_NEW))
    share = get_package_share_directory("mpc_quad_ros")
    ctrl, traj = LC("controller").perform(context), int(LC("traj").perform(context))
    out = LC("out_dir").perform(context) or f"/workspace/results/gazebo/{ctrl}/traj{traj}"
    os.makedirs(out, exist_ok=True)
    nmpc = ctrl == "nmpc"
    cfg_yaml = os.path.join(share, "config", "x500_nmpc.yaml" if nmpc else "x500_lpv.yaml")
    spawn = yaml.safe_load(open(cfg_yaml))["nmpc_node" if nmpc else "lpv_mpc_node"]["ros__parameters"]["spawn_offset"]  # single source
    old_pp = os.environ.get("PYTHONPATH")
    node_env = {"PYTHONPATH": MPC_SRC + (":" + old_pp if old_pp else "")}
    # PX4 sources <airframe>.post after the airframe's own set-default lines, so these win (env PX4_PARAM_* does not)
    with open(POST, "w") as f:
        for line in open(os.path.join(share, "config", "px4_sitl.params")):
            if line.strip() and not line.startswith("#"):
                f.write("param set " + line)
    shutil.rmtree(os.path.join(out, "bag"), ignore_errors=True)  # ros2 bag refuses an existing dir
    yaw = generate(traj).psi[0]  # thesis start: spawn_offset, facing psi_ref(0) (ENU yaw)
    env = {"HEADLESS": "1", "PX4_GZ_MODEL_POSE": f"{spawn[0]},{spawn[1]},{spawn[2]},0,0,{yaw:.6f}"}
    px4 = ExecuteProcess(cmd=["bash", "-c", f"cd {PX4_DIR} && rm -f build/px4_sitl_default/rootfs/parameters*.bson; "
                              "tail -f /dev/null | make px4_sitl gz_x500"], additional_env=env, output="screen")
    agent = ExecuteProcess(cmd=["MicroXRCEAgent", "udp4", "-p", "8888"], output="log")
    node = Node(package="mpc_quad_ros", executable="nmpc_node" if nmpc else "lpv_mpc_node", output="screen",
                additional_env=node_env, parameters=[cfg_yaml, {"traj": traj} if nmpc else {"controller": ctrl, "traj": traj}])
    bag = ExecuteProcess(cmd=["ros2", "bag", "record", "-s", "mcap", "-o", os.path.join(out, "bag"),
                              "/fmu/out/vehicle_odometry", "/mpc/log", "/fmu/in/actuator_motors",
                              "/fmu/out/vehicle_status_v1"] + (["/fmu/in/vehicle_rates_setpoint", "/fmu/out/vehicle_angular_velocity"]
                                                              if nmpc else []), output="log")
    return [px4, agent, bag, node,
            RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[Shutdown()])),
            RegisterEventHandler(OnShutdown(on_shutdown=[ExecuteProcess(cmd=["bash", "-c", f"{KILL}; rm -f {POST}"])]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="lpv"),
        DeclareLaunchArgument("traj", default_value="1"),
        DeclareLaunchArgument("out_dir", default_value=""),
        OpaqueFunction(function=_setup),
    ])
