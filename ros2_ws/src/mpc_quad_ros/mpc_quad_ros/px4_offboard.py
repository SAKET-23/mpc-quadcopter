"""Shared PX4 offboard lifecycle: heartbeat, arm + OFFBOARD sequence, status/heartbeat gating, fixed step grid on PX4
timestamps, controlled descent and disarm. Subclasses implement `publish_idle(live)` and `control(msg)`; once
`self.life.start_descent` was called, `control` flies `self.life.descent_window(...)` instead of the trajectory, and
when `self.life.cut` is set it commands minimum thrust (the base class then disarms)."""
import rclpy
from px4_msgs.msg import OffboardControlMode, VehicleCommand, VehicleLocalPosition, VehicleOdometry, VehicleStatus
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Float64MultiArray

from mpc_quad.lifecycle import Lifecycle

START_TIMEOUT_S, MAX_TILT = 120.0, 1.2  # START_TIMEOUT_S: wall time to reach armed + OFFBOARD


class OffboardNode(Node):
    def __init__(self, name, **mode_flags):  # subclasses set self.Ts (control step) from their parameters
        super().__init__(name)
        self.mode_flags = mode_flags  # OffboardControlMode fields set True in the heartbeat
        px4 = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT, durability=QoSDurabilityPolicy.VOLATILE,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", self.on_odom, px4)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", self.on_status, px4)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.on_lpos, px4)
        self.pub_mode = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.pub_cmd = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.pub_log = self.create_publisher(Float64MultiArray, "/mpc/log", 100)
        self.armed, self.nav_state = False, -1
        self.life = Lifecycle()
        self.next_step_us = None
        self.done, self.exit_code = False, 0
        self.force_disarm = False  # sent repeatedly by run() before shutdown
        self.last_step_s = -1e9    # node time of the last controller step (heartbeat watchdog)
        self.t_start, self.last_cmd_s = self.now_s(), -1e9
        self.create_timer(0.05, self.on_timer)  # 20 Hz heartbeat + offboard/arm sequence

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def now_us(self):
        return int(self.get_clock().now().nanoseconds // 1000)

    def command(self, cmd, p1=0.0, p2=0.0):
        m = VehicleCommand()
        m.timestamp, m.command, m.param1, m.param2 = self.now_us(), cmd, float(p1), float(p2)
        m.target_system = m.target_component = m.source_system = m.source_component = 1
        m.from_external = True
        self.pub_cmd.publish(m)

    def on_status(self, msg):
        self.armed, self.nav_state = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED, msg.nav_state

    def on_lpos(self, msg):
        self.life.on_lpos(msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.heading_good_for_control)

    def descent_check(self, z, vz):
        if (m := self.life.descent_check(z, vz)):
            self.get_logger().info(m)

    def tilt_abort(self, state):
        """True (and the flight is ended with a forced disarm) when roll/pitch exceed MAX_TILT."""
        if max(abs(state[9]), abs(state[10])) <= MAX_TILT:
            return False
        self.get_logger().error("tilt abort, forcing disarm")
        self.force_disarm = True
        self.finish(0)
        return True

    def on_timer(self):
        now, L = self.now_s(), self.life
        # offboard heartbeat; stops if the controller stalls (PX4's offboard-loss failsafe)
        if not L.started or now - self.last_step_s < 0.1:
            hb = OffboardControlMode()
            hb.timestamp = self.now_us()
            for k in self.mode_flags:
                setattr(hb, k, True)
            self.pub_mode.publish(hb)
        if not L.started:
            self.publish_idle(L.live)
            L.update_live(now, self.armed, self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        if L.live:
            if (why := L.watchdog(now)):
                self.get_logger().error(f"watchdog: {why}; forcing disarm")
                L.disarm_path, self.force_disarm = "watchdog", True
                self.finish(1)
            elif L.cut and (act := L.cut_action()):  # minimum thrust for CUT_S, then disarm; force as last resort
                if act == "force":
                    self.get_logger().warn("disarm refused, forcing")
                    L.disarm_path, self.force_disarm = "forced", self.armed
                    self.finish(0)
                else:
                    self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0)
        elif now - self.t_start > START_TIMEOUT_S:
            self.get_logger().error("never reached armed+OFFBOARD")
            self.finish(1)
        elif now - self.t_start >= 1.0 and L.ready() and now - self.last_cmd_s >= 1.0:  # heartbeat streamed >= 1 s first
            self.last_cmd_s = now
            self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
            self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm_forced(self):
        self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0, 21196)

    def finish(self, code):
        self.get_logger().info(f"finish: exit code {code}, disarm_path={self.life.disarm_path}")
        self.done, self.exit_code = True, code

    def on_odom(self, msg):
        L, ts_us = self.life, int(msg.timestamp)
        if self.done:
            return
        L.last_odom_s = self.now_s()  # liveness even for samples dropped below
        if not L.accept_ts(ts_us):
            return
        if L.on_odom(self.now_s(), ts_us * 1e-6, msg.reset_counter, -msg.position[2]):
            self.get_logger().info("armed + OFFBOARD + airborne: controller started")
        if not L.started:
            return
        if L.cut and not self.armed:
            self.get_logger().info("disarmed after descent")
            self.finish(0)
            return
        if not (self.armed and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD):
            self.get_logger().error("PX4 left armed+OFFBOARD; stopping (not fighting the allocator)")
            self.finish(0)
            return
        if self.next_step_us is None or ts_us < self.next_step_us - 2e6 * self.Ts:  # first sample / clock stepped back
            self.next_step_us = ts_us
        if ts_us < self.next_step_us:
            return
        # fixed grid (odometry at 125 Hz is not a multiple of ts, so no drift); after a stall resume at ts + Ts/2, no burst
        self.next_step_us = max(self.next_step_us + self.Ts * 1e6, ts_us + self.Ts * 0.5e6)
        self.control(msg)
        self.last_step_s = self.now_s()


def run(node):
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    code = node.exit_code
    for _ in range(4 if node.force_disarm else 0):  # make sure the disarm leaves before the publisher is destroyed
        node.disarm_forced()
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(code)
