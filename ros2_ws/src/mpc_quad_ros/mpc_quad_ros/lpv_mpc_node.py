"""Offboard direct-actuator LPV-MPC node: PX4 odometry -> LPVMPCController -> ActuatorMotors.

Lifecycle (readiness gate, arm/OFFBOARD, hover, controlled descent, disarm) is in px4_offboard.OffboardNode."""
import math
import time

import numpy as np
import rclpy
from px4_msgs.msg import ActuatorMotors, VehicleThrustSetpoint
from std_msgs.msg import Float64MultiArray

from mpc_quad import mixer
from mpc_quad.controller import LPVMPCController
from mpc_quad.frames import YawUnwrapper, odometry_to_state
from mpc_quad.latency import LatencyPredictor
from mpc_quad.params import X500, MPCConfig
from mpc_quad.trajectory import generate

from .log_layout import LOG_COLUMNS
from .px4_offboard import OffboardNode, run

HOLD_S = 3.0
LIFTOFF_THRUST = 1.1  # open-loop climb (x hover rotor speed) before the controller takes over


class LpvMpcNode(OffboardNode):
    def __init__(self):
        super().__init__("lpv_mpc_node", direct_actuator=True)
        decl = self.declare_parameter
        kind = decl("controller", "lpv").value
        if kind not in ("lpv", "lpv_constrained"):
            raise ValueError(f"controller must be lpv or lpv_constrained, got {kind!r}")
        traj_id = decl("traj", 1).value
        ts, ni, hz = decl("ts", 0.02).value, decl("inner_steps", 20).value, decl("hz", 20).value
        self.Ts = ts
        n_delay = decl("delay_steps", 2).value
        shrink, q, r = decl("shrinking_horizon", False).value, decl("q", 10.0).value, decl("r", 10.0).value
        self.offset = np.array(decl("spawn_offset", [0.0, -1.0, 0.0]).value, float)
        cfg = MPCConfig(Ts=ts, hz=hz, inner_steps=ni, Q=q * np.eye(3), S=q * np.eye(3), R=r * np.eye(3),
                        shrinking_horizon=shrink,
                        tilt_max=decl("tilt_max", 0.5).value, thrust_max_frac=decl("thrust_max_frac", 0.85).value,
                        anti_windup=decl("anti_windup", True).value, pos_err_max=decl("pos_err_max", 1.0).value)
        self.tr = tr = generate(traj_id)
        omega_hover = math.sqrt(X500.m * X500.g / (4 * X500.ct))
        self.ctrl = LPVMPCController(X500, cfg, tr, kind == "lpv_constrained", omega0=np.full(4, omega_hover))
        self.unwrap = YawUnwrapper(tr.psi[0])
        # latency predictor: the state is propagated through the last `delay_steps` commands (see config yaml)
        self.pred = LatencyPredictor(X500, ts, n_delay, self.ctrl.U, self.ctrl.omega_total)
        self.liftoff = float(mixer.omega_to_actuator(LIFTOFF_THRUST * omega_hover, X500))
        self.pub_motors = self.create_publisher(ActuatorMotors, "/fmu/in/actuator_motors", 10)
        # PX4's land detector reads vehicle_thrust_setpoint; in direct-actuator mode nothing else publishes it
        self.pub_thrust = self.create_publisher(VehicleThrustSetpoint, "/fmu/in/vehicle_thrust_setpoint", 10)
        self.finish_calls = None  # controller call count when `finished` first seen
        self.traj_on = False      # trajectory clock (ctrl.calls) starts after the hover
        self.prev = None          # info of the previous step, logged next to the state it produced

    def publish_motors(self, control4):
        m = ActuatorMotors()
        m.timestamp = self.now_us()
        m.control = [float(c) for c in control4] + [float("nan")] * 8
        self.pub_motors.publish(m)
        th = VehicleThrustSetpoint()
        th.timestamp = m.timestamp
        th.xyz = [0.0, 0.0, -float(np.mean(control4))]  # normalised collective thrust = mean motor command
        self.pub_thrust.publish(th)

    def publish_idle(self, live):
        self.publish_motors([self.liftoff if live else 0.0] * 4)

    def control(self, msg):
        state = odometry_to_state(msg.position, msg.q, msg.velocity, msg.angular_velocity)
        state[6:9] += self.offset
        state[11] = self.unwrap(state[11])
        if self.tilt_abort(state):
            return
        hover = self.life.hovering(state[6:9])
        if not hover and not self.traj_on:
            self.traj_on, self.ctrl.calls = True, 0  # t = 0 and the outer-loop phase start here
        ref = None
        if self.life.desc or hover:  # hover at the lift-off point / controlled descent replace the trajectory
            L = self.life
            w = (L.descent_window(0, 0.0, self.tr.psi[-1]) if L.desc else L.hover_window(0, self.tr.psi[0]))[0]
            ref = [*w[:6], 0.0, 0.0, 0.0, w[6]]
            if L.desc:
                self.descent_check(state[8], abs(float(msg.velocity[2])))
        t = self.ctrl.calls * self.Ts
        t0 = time.perf_counter()
        omegas, info = self.ctrl.step(self.pred.predict(state), ref)
        info["solve_time"] = time.perf_counter() - t0  # predictor + controller
        self.pred.push(omegas)
        self.publish_motors(np.zeros(4) if self.life.cut else mixer.omega_to_actuator(omegas, X500))
        if hover:
            return
        info["finished"] = info["finished"] or bool(self.life.desc)  # descent rows are excluded from the metrics
        # same pairing as sim.to_frame: the state is logged with the refs/U/omegas applied to reach it (NaN at t=0)
        pv = self.prev or {"pos_ref": (math.nan,) * 6, "ref_angles": (math.nan,) * 3, "U": (math.nan,) * 4,
                           "solve_time": math.nan, "omegas": (math.nan,) * 4, "finished": math.nan}
        self.prev = {**info, "omegas": omegas}
        row = [t, *state, *pv["pos_ref"], *pv["ref_angles"], *pv["U"], pv["solve_time"], *pv["omegas"],
               float(pv["finished"]), float(msg.reset_counter)]
        assert len(row) == len(LOG_COLUMNS)
        self.pub_log.publish(Float64MultiArray(data=[float(v) for v in row]))
        if info["finished"] and self.finish_calls is None:
            self.finish_calls = self.ctrl.calls
        if self.finish_calls and (self.ctrl.calls - self.finish_calls) * self.Ts >= HOLD_S and not self.life.desc:
            self.get_logger().info("trajectory done, descending")
            self.life.start_descent(state[6:9])


def main():
    rclpy.init()
    run(LpvMpcNode())
