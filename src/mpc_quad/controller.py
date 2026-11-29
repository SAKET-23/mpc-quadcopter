"""Stateful LPV-MPC controller: one call to step() per inner period Ts (extracted from sim.simulate)."""
import time

import numpy as np

from . import mixer
from .lpv_model import attitude_lpv
from .mpc import build_qp, solve
from .params import MPCConfig, QuadParams
from .position_controller import position_control
from .trajectory import Trajectory


class LPVMPCController:
    def __init__(self, p: QuadParams, cfg: MPCConfig, traj: Trajectory, constrained: bool,
                 omega0: np.ndarray | None = None):
        from .sim import horizon_plan  # local: sim imports this module
        self.p, self.cfg, self.tr, self.constrained = p, cfg, traj, constrained
        tr = traj
        self.ref = np.stack([tr.x, tr.y, tr.z, tr.xd, tr.yd, tr.zd, tr.xdd, tr.ydd, tr.zdd, tr.psi], 1)
        self.U_min, self.U_max = mixer.input_bounds(p)
        self.bounds = (self.U_min[1:], self.U_max[1:]) if constrained else None
        w0 = np.full(4, 110 * np.pi / 3) if omega0 is None else np.asarray(omega0, float)
        self.U = mixer.inputs_from_speeds(w0, p)
        self.omega_total = mixer.omega_total(w0, p)
        ni = cfg.inner_steps
        self.plan = horizon_plan(ni, cfg.hz) if cfg.shrinking_horizon else [(3 * (j + 1) + 1, cfg.hz) for j in range(ni)]
        self.n_outer = len(tr.t) - 1
        self.calls = 0

    def step(self, state, ref=None):
        """`ref` (x y z xd yd zd xdd ydd zdd psi) replaces the trajectory (hover/descent); `calls` is then not a clock."""
        cfg, p, ni = self.cfg, self.p, self.cfg.inner_steps
        j, i = self.calls % ni, self.calls // ni
        self.calls += 1
        finished = ref is None and i >= self.n_outer
        i = min(i, self.n_outer - 1)  # past the end: hold the last reference
        rr = self.ref[i + 1] if ref is None else np.asarray(ref, float)
        if j == 0:
            s = state
            if cfg.pos_err_max is not None:  # large offsets would saturate thrust/tilt: pull pos onto the cap sphere
                e = rr[:3] - state[6:9]
                n = np.linalg.norm(e)
                if n > cfg.pos_err_max:
                    s = np.array(state, float)
                    s[6:9] = rr[:3] - e * cfg.pos_err_max / n
            self._phi_r, self._th_r, U1 = position_control(rr, s, p, cfg.poles)
            if cfg.tilt_max is not None:
                self._phi_r, self._th_r = np.clip([self._phi_r, self._th_r], -cfg.tilt_max, cfg.tilt_max)
            if cfg.thrust_max_frac is not None:
                U1 = min(U1, cfg.thrust_max_frac * self.U_max[0])
            if self.constrained:
                U1 = float(np.clip(U1, self.U_min[0], self.U_max[0]))
            self._U1 = U1
            psi0, psi1 = (self.tr.psi[i], self.tr.psi[i + 1]) if ref is None else (rr[9], rr[9])
            if finished:
                psi0 = psi1
            psi_r = psi0 + (psi1 - psi0) * np.arange(ni + 1) / ni
            self._psi_r = psi_r
            sig = np.stack([np.full(ni + 1, self._phi_r), np.full(ni + 1, self._th_r), psi_r], 1)
            if not cfg.shrinking_horizon:
                sig = np.vstack([sig, np.repeat(sig[-1:], cfg.hz, 0)])  # keep every slice full
            self._ref_signals = sig.ravel()
        k, hz = self.plan[j]
        t0 = time.perf_counter()
        Ad, Bd, Cd, _, x_att = attitude_lpv(state, self.omega_total, p, cfg.Ts)  # OLD omega_total (LPV_cont_discrete.m:25)
        x_aug = np.concatenate([x_att, self.U[1:]])
        r = self._ref_signals[k - 1:k - 1 + 3 * hz]
        du = solve(build_qp(Ad, Bd, Cd, hz, cfg.Q, cfg.S, cfg.R), x_aug, r, self.bounds)
        solve_time = time.perf_counter() - t0
        self.U = np.array([self._U1, *(self.U[1:] + du[:3])])
        omegas = mixer.speeds_from_inputs(self.U, p)
        if cfg.anti_windup:  # else Du integrates past what the motors can produce
            omegas = np.clip(omegas, p.omega_min, p.omega_max)
            self.U[1:] = mixer.inputs_from_speeds(omegas, p)[1:]
        self.omega_total = mixer.omega_total(omegas, p)  # MAIN:216; the applied omegas use the new one
        info = {"U": self.U.copy(), "ref_angles": np.array([self._phi_r, self._th_r, self._psi_r[j + 1]]),
                "pos_ref": tuple(rr[:6]), "solve_time": solve_time, "finished": finished}
        return omegas, info
