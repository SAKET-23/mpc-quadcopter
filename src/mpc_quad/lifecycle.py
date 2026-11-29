"""Pure (ROS-free) offboard flight lifecycle decisions: EKF readiness, lift-off/odometry watchdogs, hover, controlled
descent, thrust cut. Two clocks: `t` = latest odometry timestamp [s] (PX4 time, drives hover/descent/cut/readiness) and
the wall time `now` passed to `watchdog` (odometry time stops when odometry stops, so it cannot detect that)."""
import numpy as np

LIFTOFF_Z = 0.3
READY_S, HOVER_S = 5.0, 3.0  # EKF-converged margin before arming; hover at the lift-off point before t = 0
DESCENT_V, TOUCH_Z, TOUCH_VZ, CUT_S, DISARM_WAIT_S = 0.5, 0.15, 0.3, 1.0, 3.0
LIFTOFF_WATCHDOG_S, ODOM_WATCHDOG_S = 10.0, 1.0
CUT_MIN_Z, HARD_TIMEOUT_S = 0.5, 40.0  # descent timeout cuts only below CUT_MIN_Z; above it keep descending until hard
MAX_JUMP_US = 1e6


class Lifecycle:
    def __init__(self):
        self.t, self.lpos_ok, self.ok_since, self.reset_counter = None, False, None, None
        self.live, self.started, self.t_live, self.last_odom_s = False, False, None, None
        self.hold, self.desc, self.cut, self.disarm_path = None, None, False, None
        self.last_ts, self.cand, self.n_bad, self.shift_us = 0, None, 0, 0

    # ---- inputs
    def on_lpos(self, ok):
        self.lpos_ok = bool(ok)
        if not ok:
            self.ok_since = None

    def accept_ts(self, ts_us):
        """False for an isolated odometry sample whose timestamp jumps > 1 s (seen in traj 4); 3 consecutive samples that
        agree with each other = the clock really jumped: accept, and expose the jump as `shift_us`."""
        self.shift_us = 0
        if self.last_ts and abs(ts_us - self.last_ts) > MAX_JUMP_US:
            self.n_bad = self.n_bad + 1 if self.cand is not None and abs(ts_us - self.cand) < MAX_JUMP_US else 1
            self.cand = ts_us
            if self.n_bad < 3:
                return False
            self.shift_us = ts_us - self.last_ts
            self.shift(self.shift_us * 1e-6)
        self.n_bad, self.cand, self.last_ts = 0, None, ts_us
        return True

    def shift(self, dt):
        """Clock jump of dt seconds: keep the running timers continuous."""
        if self.ok_since is not None:
            self.ok_since += dt
        if self.hold:
            self.hold["t_end"] += dt
        if self.desc:
            self.desc["t0"] += dt
            if "tc" in self.desc:
                self.desc["tc"] += dt

    def update_live(self, now, armed, offboard):
        """Call while not started."""
        live = armed and offboard
        if live and not self.live:
            self.t_live = self.last_odom_s = now
        self.live = live

    def on_odom(self, now, t, reset_counter, z_up):
        """Accepted odometry sample. True the first time the vehicle is airborne under offboard control."""
        self.t, self.last_odom_s = t, now
        if reset_counter != self.reset_counter:  # EKF reset: restart the readiness margin
            self.reset_counter, self.ok_since = reset_counter, None
        if self.lpos_ok and self.ok_since is None:
            self.ok_since = t
        if self.live and not self.started and z_up > LIFTOFF_Z:
            self.started = True
            return True
        return False

    # ---- decisions
    def ready(self):
        """EKF position/velocity/heading valid and no reset for READY_S (EKF yaw/GNSS alignment and mag mode settle)."""
        return self.ok_since is not None and self.t - self.ok_since >= READY_S

    def watchdog(self, now):
        """Reason string when the flight must be aborted, else None."""
        if not self.live:
            return None
        if not self.started and now - self.t_live > LIFTOFF_WATCHDOG_S:
            return f"lift-off never reached z > {LIFTOFF_Z} m within {LIFTOFF_WATCHDOG_S:.0f} s"
        if self.started and now - self.last_odom_s > ODOM_WATCHDOG_S:
            return f"no odometry for {now - self.last_odom_s:.1f} s"
        return None

    def hovering(self, pos):
        """True while holding the lift-off point (first call fixes it) for HOVER_S: any in-flight EKF mode switch
        happens before the trajectory clock starts."""
        if self.hold is None:
            self.hold = {"p0": np.array(pos, float), "t_end": self.t + HOVER_S}
        return self.t < self.hold["t_end"]

    def hover_window(self, N, psi):
        """Same layout as descent_window, constant at the hold point."""
        p0 = self.hold["p0"]
        return np.stack([np.full(N + 1, p0[0]), np.full(N + 1, p0[1]), np.full(N + 1, p0[2]), np.zeros(N + 1),
                         np.zeros(N + 1), np.zeros(N + 1), np.full(N + 1, psi)], 1)

    def start_descent(self, pos):
        self.desc = {"p0": np.array(pos, float), "t0": self.t, "phase": "descend"}

    def descent_window(self, N, dt, psi):
        """[x, y, z, xd, yd, zd, psi] x (N+1): hold x/y, z ramps down at DESCENT_V to 0."""
        p0, el = self.desc["p0"], self.t - self.desc["t0"] + np.arange(N + 1) * dt
        z = np.maximum(p0[2] - DESCENT_V * el, 0.0)
        return np.stack([np.full(N + 1, p0[0]), np.full(N + 1, p0[1]), z, np.zeros(N + 1), np.zeros(N + 1),
                         np.where(z > 0, -DESCENT_V, 0.0), np.full(N + 1, psi)], 1)

    def descent_check(self, z, vz):
        """Call every control step while descending. Switches to the minimum-thrust phase on touchdown, or on timeout
        only when low (z < CUT_MIN_Z) or past the hard timeout. Returns a log line on a transition/notice, else None."""
        d = self.desc
        if d["phase"] != "descend":
            return None
        touch = z < TOUCH_Z and abs(vz) < TOUCH_VZ
        nominal = d["p0"][2] / DESCENT_V + 10.0
        el = self.t - d["t0"]
        if touch or (el > nominal and z < CUT_MIN_Z) or el > nominal + HARD_TIMEOUT_S:
            d.update(phase="cut", tc=self.t)
            self.cut, self.disarm_path = True, "touchdown" if touch else "timeout"
            return f"descent end ({self.disarm_path}) at z={z:.2f}, minimum thrust"
        if el > nominal and not d.get("warned"):
            d["warned"] = True
            return f"descent timeout at z={z:.2f} m (> {CUT_MIN_Z} m): not cutting, still descending"
        return None

    def cut_action(self):
        """While cut: 'disarm' (request disarm), 'force' (refused for DISARM_WAIT_S), or None (still in the CUT_S dwell)."""
        el = self.t - self.desc["tc"]
        return None if el < CUT_S else "force" if el >= CUT_S + DISARM_WAIT_S else "disarm"
