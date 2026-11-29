"""13-state nonlinear MPC (acados SQP_RTI + HPIPM), design-doc Mode A: u = [T, wx_cmd, wy_cmd, wz_cmd].

Frames: world ENU (z up), body FLU, quaternion [w,x,y,z] body->world. No ROS imports.
Cost: nonlinear least squares on y = [p, v, q, w, T, w_cmd] vs [p_ref, v_ref, q_ref(psi), 0, m*g, 0], q_ref = pure yaw
quaternion (level roll/pitch). A linear cost on q is smooth, singularity-free and standard; q_w gets a small weight
since for small tilt it only encodes tilt^2. solve() flips q0 into q_ref's hemisphere (q and -q are the same attitude).
"""
import time
from dataclasses import dataclass

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

from .params import QuadParams
from .trajectory import Trajectory


@dataclass
class NMPCConfig:
    N: int = 20
    dt: float = 0.05
    tau: tuple = (0.07, 0.07, 0.07)  # PX4 rate-loop lag
    w_p: float = 100.0
    w_v: float = 10.0
    w_q: tuple = (1.0, 20.0, 20.0, 20.0)  # qw, qx, qy, qz
    w_w: float = 0.1
    w_T: float = 1.0  # per N^2
    w_wcmd: float = 1.0
    w_term: float = 10.0  # terminal multiplier on the p, v, q weights
    tilt_max: float = 0.6
    tilt_slack: float = 1e3  # slack weights (linear, quadratic)
    rate_max: tuple = (4.0, 4.0, 2.0)
    thrust_max_frac: float = 0.85
    code_dir: str = "build/acados_nmpc"


def quat_from_euler(phi, theta, psi):
    """ZYX (R = Rz Ry Rx), [w,x,y,z]."""
    cr, sr, cp, sp, cy, sy = np.cos(phi / 2), np.sin(phi / 2), np.cos(theta / 2), np.sin(theta / 2), np.cos(psi / 2), np.sin(psi / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def euler_from_quat(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return (np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
            np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
            np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _model(p: QuadParams, tau):
    x, u, d = ca.SX.sym("x", 13), ca.SX.sym("u", 4), ca.SX.sym("d", 3)
    v, (qw, qx, qy, qz), w = x[3:6], ca.vertsplit(x[6:10]), x[10:13]
    zb = ca.vertcat(2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx**2 + qy**2))  # R e_z
    qd = 0.5 * ca.vertcat(-qx * w[0] - qy * w[1] - qz * w[2], qw * w[0] + qy * w[2] - qz * w[1],
                          qw * w[1] - qx * w[2] + qz * w[0], qw * w[2] + qx * w[1] - qy * w[0])
    f = ca.vertcat(v, u[0] / p.m * zb - ca.vertcat(0, 0, p.g) + d / p.m, qd, (u[1:] - w) / ca.DM(tau))
    return x, u, d, f


class NMPC:
    def __init__(self, p: QuadParams, cfg: NMPCConfig = NMPCConfig()):
        self.p, self.cfg, N = p, cfg, cfg.N
        x, u, d, f = _model(p, cfg.tau)
        self.f = ca.Function("f", [x, u, d], [f])  # continuous dynamics, reused by nmpc_sim
        self.hover = np.array([p.m * p.g, 0, 0, 0])
        self.T_min, self.T_max = 4 * p.ct * p.omega_min**2, cfg.thrust_max_frac * 4 * p.ct * p.omega_max**2

        m = AcadosModel()
        m.name, m.x, m.u, m.p = "nmpc_quad", x, u, d
        m.f_expl_expr = f
        m.con_h_expr = ca.vertcat(1 - 2 * (x[7] ** 2 + x[8] ** 2))
        m.cost_y_expr = ca.vertcat(x[:10], x[10:13], u)  # 17
        m.cost_y_expr_e = x[:10]

        ocp = AcadosOcp()
        ocp.model, ocp.solver_options.N_horizon = m, N
        ocp.solver_options.tf = N * cfg.dt
        ocp.parameter_values = np.zeros(3)
        wq = np.array(cfg.w_q)
        W_x = np.concatenate([[cfg.w_p] * 3, [cfg.w_v] * 3, wq])
        ocp.cost.cost_type = ocp.cost.cost_type_e = "NONLINEAR_LS"
        ocp.cost.W = np.diag(np.concatenate([W_x, [cfg.w_w] * 3, [cfg.w_T / (p.m * p.g) ** 2], [cfg.w_wcmd] * 3]))
        ocp.cost.W_e = np.diag(cfg.w_term * W_x)
        ocp.cost.yref, ocp.cost.yref_e = np.zeros(17), np.zeros(10)
        rm = np.array(cfg.rate_max)
        ocp.constraints.x0 = np.zeros(13)
        ocp.constraints.idxbu = np.arange(4)
        ocp.constraints.lbu = np.concatenate([[self.T_min], -rm])
        ocp.constraints.ubu = np.concatenate([[self.T_max], rm])
        ocp.constraints.lh, ocp.constraints.uh = np.array([np.cos(cfg.tilt_max)]), np.array([1.0])
        ocp.constraints.idxsh = np.array([0])
        ocp.cost.zl = ocp.cost.zu = np.array([cfg.tilt_slack])
        ocp.cost.Zl = ocp.cost.Zu = np.array([cfg.tilt_slack])
        so = ocp.solver_options
        so.integrator_type, so.nlp_solver_type = "ERK", "SQP_RTI"
        so.qp_solver, so.hessian_approx = "PARTIAL_CONDENSING_HPIPM", "GAUSS_NEWTON"
        so.sim_method_num_stages, so.sim_method_num_steps = 4, 1
        ocp.code_export_directory = f"{cfg.code_dir}/c_generated_code"
        json_file = f"{cfg.code_dir}/nmpc_quad.json"
        self.solver = AcadosOcpSolver(ocp, json_file=json_file)
        self._warm, self._u_last = False, self.hover

    def _fail_u(self):
        """Failure command: last good thrust, zero body rates (repeating the last rates would keep rotating the vehicle)."""
        return np.array([self._u_last[0], 0.0, 0.0, 0.0])

    def solve(self, x0, ref, d_ext=None, Ts=None):
        """Ts: time since the previous call (default cfg.dt); the warm start is shifted by Ts/dt of a node."""
        N, s = self.cfg.N, self.solver
        a = 1.0 if Ts is None else float(np.clip(Ts / self.cfg.dt, 0.0, 1.0))
        x0 = np.array(x0, float)
        if not np.all(np.isfinite(x0)):
            self._warm = False
            return self._fail_u(), {"solve_time": 0.0, "status": -1, "x_pred": None}
        qref = np.array([quat_from_euler(0, 0, psi) for psi in ref[:, 6]])
        if x0[6:10] @ qref[0] < 0:
            x0[6:10] *= -1
        if not self._warm:
            for k in range(N + 1):
                s.set(k, "x", x0)
            for k in range(N):
                s.set(k, "u", self.hover)
            self._warm = True
        else:  # shift previous solution one step
            X = [s.get(k, "x") for k in range(N + 1)]
            U = [s.get(k, "u") for k in range(N)]
            for k in range(N):
                s.set(k, "x", (1 - a) * X[k] + a * X[k + 1])
            for k in range(N - 1):
                s.set(k, "u", (1 - a) * U[k] + a * U[k + 1])
        d = np.zeros(3) if d_ext is None else np.asarray(d_ext, float)
        for k in range(N + 1):
            s.set(k, "p", d)
            y = np.concatenate([ref[k, :6], qref[k]])
            s.set(k, "yref", y if k == N else np.concatenate([y, np.zeros(3), [self.hover[0]], np.zeros(3)]))
        s.set(0, "lbx", x0)
        s.set(0, "ubx", x0)
        t0 = time.perf_counter()
        status = s.solve()
        dt = time.perf_counter() - t0
        u0, xp = s.get(0, "u"), np.array([s.get(k, "x") for k in range(N + 1)])
        if status not in (0, 2) or not (np.all(np.isfinite(u0)) and np.all(np.isfinite(xp))):
            self._warm = False  # restart from x0/hover next call
            s.reset()           # drop the failed iterate / QP memory
            u0 = self._fail_u()
        else:
            self._u_last = u0
        return u0, {"solve_time": dt, "status": status, "x_pred": xp}


def reference_window(traj: Trajectory, t: float, N: int, dt: float) -> np.ndarray:
    tk = t + np.arange(N + 1) * dt  # np.interp holds the end values
    return np.stack([np.interp(tk, traj.t, a) for a in (traj.x, traj.y, traj.z, traj.xd, traj.yd, traj.zd, traj.psi)], 1)
