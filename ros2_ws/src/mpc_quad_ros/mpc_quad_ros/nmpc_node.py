"""Offboard body-rate NMPC node (design-doc Mode A): PX4 odometry -> acados NMPC -> VehicleRatesSetpoint.

/mpc/log (layout: log_layout.py): U1 = thrust [N], U2..U4 = rate commands [rad/s] FLU; phi_ref/theta_ref and omega1..4
are NaN; psi_ref from the trajectory; solve_time = full compute time of the step (state conversion + solve)."""
import math
import time

import numpy as np
import rclpy
from px4_msgs.msg import VehicleRatesSetpoint
from std_msgs.msg import Float64MultiArray

from mpc_quad.frames import YawUnwrapper, nmpc_state, odometry_to_state, rates_flu_to_frd, thrust_to_norm
from mpc_quad.latency import NmpcLatencyPredictor, cap_reference
from mpc_quad.nmpc import NMPC, NMPCConfig, reference_window
from mpc_quad.params import X500
from mpc_quad.trajectory import generate

from .log_layout import LOG_COLUMNS
from .px4_offboard import OffboardNode, run

HOLD_S, LIFTOFF_THRUST = 3.0, 1.1  # LIFTOFF_THRUST: x hover normalised thrust, open loop until z > 0.3 m


class NmpcNode(OffboardNode):
    def __init__(self):
        super().__init__("nmpc_node", body_rate=True)
        decl = self.declare_parameter
        traj_id, self.Ts = decl("traj", 1).value, decl("ts", 0.02).value
        self.offset = np.array(decl("spawn_offset", [0.0, -1.0, 0.0]).value, float)
        cfg = NMPCConfig(N=decl("N", 20).value, dt=decl("dt", 0.05).value, tau=(decl("tau", 0.07).value,) * 3,
                         tilt_max=decl("tilt_max", 0.6).value, thrust_max_frac=decl("thrust_max_frac", 0.85).value,
                         code_dir=decl("code_dir", "/tmp/acados_nmpc").value)
        self.tr, self.cfg = generate(traj_id), cfg
        self.nmpc = NMPC(X500, cfg)
        self.unwrap = YawUnwrapper(self.tr.psi[0])
        self.hover_norm = thrust_to_norm(X500.m * X500.g)
        self.pub_rates = self.create_publisher(VehicleRatesSetpoint, "/fmu/in/vehicle_rates_setpoint", 10)
        self.n_delay, self.pos_err_max = decl("delay_steps", 2).value, decl("pos_err_max", 1.0).value
        self.pred = NmpcLatencyPredictor(self.nmpc.f, self.Ts, self.n_delay, self.nmpc.hover)
        self.t0_us, self.t_last, self.finish_t, self.prev = None, None, None, None
        self.t_start = self.now_s()  # the solver build above takes ~30 s; the >= 1 s heartbeat guard starts now

    def publish_rates(self, rates_flu, thrust_norm):
        m = VehicleRatesSetpoint()
        m.timestamp = self.now_us()
        m.roll, m.pitch, m.yaw = (float(v) for v in rates_flu_to_frd(rates_flu))
        m.thrust_body = [0.0, 0.0, -float(thrust_norm)]
        self.pub_rates.publish(m)

    def publish_idle(self, live):
        self.publish_rates(np.zeros(3), LIFTOFF_THRUST * self.hover_norm if live else 0.0)

    def control(self, msg):
        t0 = time.perf_counter()
        state = odometry_to_state(msg.position, msg.q, msg.velocity, msg.angular_velocity)
        state[6:9] += self.offset
        state[11] = self.unwrap(state[11])
        x0 = nmpc_state(msg.position, msg.q, msg.velocity, msg.angular_velocity, self.offset)
        if self.tilt_abort(state):
            return
        if self.t0_us is not None:
            self.t0_us += self.life.shift_us  # accepted clock jump: keep the trajectory time continuous
        hover = self.life.hovering(state[6:9])  # hold the lift-off point first; the trajectory clock starts after
        if not hover and self.t0_us is None:
            self.t0_us = int(msg.timestamp)
        t = 0.0 if hover else (int(msg.timestamp) - self.t0_us) * 1e-6
        Ts = self.Ts if self.t_last is None else min(t - self.t_last, 0.2)
        self.t_last = None if hover else t
        xp = self.pred.predict(x0)  # state (and reference) n_delay steps ahead
        if hover:
            u, _ = self.nmpc.solve(xp, self.life.hover_window(self.cfg.N, self.tr.psi[0]), Ts=self.Ts)
            self.pred.push(u)
            self.publish_rates(u[1:], thrust_to_norm(u[0]))
            return
        ref0 = reference_window(self.tr, t, 0, self.cfg.dt)[0]
        if self.life.desc:  # controlled descent replaces the trajectory
            ref = self.life.descent_window(self.cfg.N, self.cfg.dt, ref0[6])
            self.descent_check(x0[2], x0[5])
        else:
            ref = reference_window(self.tr, t + self.n_delay * self.Ts, self.cfg.N, self.cfg.dt)
            ref = cap_reference(ref, xp[:3], self.pos_err_max)
        u, info = self.nmpc.solve(xp, ref, Ts=Ts)
        if info["status"] not in (0, 2):
            self.get_logger().warn(f"NMPC status {info['status']}; reusing last command")
        self.pred.push(u)
        self.publish_rates(np.zeros(3) if self.life.cut else u[1:], 0.0 if self.life.cut else thrust_to_norm(u[0]))
        solve_time = time.perf_counter() - t0
        finished = float(t >= self.tr.t[-1])
        nan = (math.nan,)
        pv = self.prev or {"pos_ref": nan * 6, "ref_angles": nan * 3, "U": nan * 4, "solve_time": math.nan,
                           "finished": math.nan}
        self.prev = {"pos_ref": ref0[:6], "ref_angles": (math.nan, math.nan, ref0[6]), "U": u,
                     "solve_time": solve_time, "finished": finished}
        row = [t, *state, *pv["pos_ref"], *pv["ref_angles"], *pv["U"], pv["solve_time"], *nan * 4, pv["finished"], float(msg.reset_counter)]
        assert len(row) == len(LOG_COLUMNS)
        self.pub_log.publish(Float64MultiArray(data=[float(v) for v in row]))
        if finished and self.finish_t is None:
            self.finish_t = t
        if self.finish_t is not None and t - self.finish_t >= HOLD_S and not self.life.desc:
            self.get_logger().info("trajectory done, descending")
            self.life.start_descent(x0[:3])


def main():
    rclpy.init()
    run(NmpcNode())
