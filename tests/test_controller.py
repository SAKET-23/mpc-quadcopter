import numpy as np

from mpc_quad import plant
from mpc_quad.controller import LPVMPCController
from mpc_quad.params import HUMMINGBIRD, MPCConfig
from mpc_quad.trajectory import generate


def test_step_info_and_hold_after_end():
    tr, cfg = generate(1), MPCConfig()
    c = LPVMPCController(HUMMINGBIRD, cfg, tr, constrained=True)
    state = np.zeros(12)
    state[7], state[11] = -1.0, tr.psi[0]
    n = c.n_outer * cfg.inner_steps
    assert n == 1000
    om, info = c.step(state)
    assert om.shape == (4,) and info["U"].shape == (4,) and not info["finished"]
    assert info["pos_ref"] == (tr.x[1], tr.y[1], tr.z[1], tr.xd[1], tr.yd[1], tr.zd[1])
    c.calls = n  # jump to the end of the trajectory
    for _ in range(cfg.inner_steps + 1):
        state = plant.step(state, info["U"], c.omega_total, HUMMINGBIRD, cfg.Ts)
        om, info = c.step(state)
        assert info["finished"] and np.all(np.isfinite(om))
        assert info["pos_ref"][:3] == (tr.x[-1], tr.y[-1], tr.z[-1])


def test_constant_horizon_stable_on_x500():
    from mpc_quad import mixer
    from mpc_quad.params import X500
    cfg = MPCConfig(Ts=0.02, inner_steps=20, hz=20, shrinking_horizon=False)
    tr = generate(1)
    c = LPVMPCController(X500, cfg, tr, constrained=False, omega0=np.full(4, 700.0))
    state = np.zeros(12)
    state[7], state[11] = -1.0, tr.psi[0]
    tilt = 0.0
    for _ in range(1500):
        _, info = c.step(state)
        state = plant.step(state, info["U"], c.omega_total, X500, cfg.Ts)
        tilt = max(tilt, abs(state[9]), abs(state[10]))
    ref = np.array(info["pos_ref"][:3])
    assert tilt < 0.5 and np.linalg.norm(state[6:9] - ref) < 0.3


def _x500_ctrl(**kw):
    from mpc_quad.params import X500
    cfg = MPCConfig(Ts=0.02, inner_steps=20, hz=20, shrinking_horizon=False, **kw)
    state = np.zeros(12)
    state[11] = generate(1).psi[0]
    return X500, LPVMPCController(X500, cfg, generate(1), False, omega0=np.full(4, 700.0)), state


def test_anti_windup_clamps_U_to_deliverable():
    from mpc_quad import mixer
    p, c, state = _x500_ctrl(anti_windup=True)
    state[7] = -1.0
    for _ in range(40):
        om, info = c.step(state)
        assert np.all((om >= p.omega_min) & (om <= p.omega_max))
        assert np.allclose(c.U[1:], mixer.inputs_from_speeds(om, p)[1:])


def test_pos_err_cap_limits_effective_error():
    seen = []
    import mpc_quad.controller as mod
    orig = mod.position_control
    mod.position_control = lambda ref, s, *a: (seen.append(np.linalg.norm(ref[:3] - s[6:9])), orig(ref, s, *a))[1]
    try:
        _, c, state = _x500_ctrl(pos_err_max=1.0)
        state[6:9] = 10.0
        c.step(state)
    finally:
        mod.position_control = orig
    assert np.isclose(seen[0], 1.0)
