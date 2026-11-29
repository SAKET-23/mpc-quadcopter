from collections import deque

import numpy as np
import pytest

from mpc_quad import mixer, plant
from mpc_quad.controller import LPVMPCController
from mpc_quad.latency import LatencyPredictor
from mpc_quad.params import X500, MPCConfig
from mpc_quad.trajectory import generate


def fly(use_predictor, traj=1, delay=2, secs=20, limits=True, constrained=False):
    """Deployed config (Ts=0.02, 20x20 constant horizon) on X500 with a `delay`-step command latency."""
    cfg = MPCConfig(Ts=0.02, inner_steps=20, hz=20, shrinking_horizon=False,
                    tilt_max=0.5 if limits else None, thrust_max_frac=0.85 if limits else None,
                    anti_windup=limits, pos_err_max=1.0 if limits else None)
    tr = generate(traj)
    w0 = np.full(4, np.sqrt(X500.m * X500.g / (4 * X500.ct)))
    c = LPVMPCController(X500, cfg, tr, constrained, omega0=w0)
    lp = LatencyPredictor(X500, cfg.Ts, delay if use_predictor else 0, c.U, c.omega_total)
    inflight = deque([(c.U.copy(), c.omega_total)] * delay)
    state = np.zeros(12)
    state[7], state[11] = -1.0, tr.psi[0]
    err = tilt = 0.0
    for _ in range(int(secs / cfg.Ts)):
        om, info = c.step(lp.predict(state))
        lp.push(om)
        w = np.clip(om, X500.omega_min, X500.omega_max)
        inflight.append((mixer.inputs_from_speeds(w, X500), mixer.omega_total(w, X500)))
        U, wt = inflight.popleft()
        state = plant.step(state, U, wt, X500, cfg.Ts)
        tilt = max(tilt, abs(state[9]), abs(state[10]))
        if not np.all(np.isfinite(state)) or tilt > 1.2:
            return np.inf, tilt
        err = np.linalg.norm(state[6:9] - np.array(info["pos_ref"][:3]))
    return err, tilt


def test_predictor_stabilises_delayed_x500():
    # raw config: the deployed anti-windup/error cap mask the latency, so isolate the predictor
    (with_p, _), (without, _) = fly(True, limits=False), fly(False, limits=False)
    assert with_p < 0.3
    assert without > 2 * with_p


# traj 4's ~0.73 m is a look-ahead artifact: error is measured against the next 0.4 s waypoint at 2 m/s
@pytest.mark.parametrize("traj", [1, 2, 3, 4, 5])
def test_deployed_limits_stay_stable(traj):
    err, tilt = fly(True, traj)
    print(f"traj{traj} err={err:.3f} tilt={tilt:.3f}")
    assert np.isfinite(err) and tilt < 0.8 and err < 0.9, (err, tilt)
