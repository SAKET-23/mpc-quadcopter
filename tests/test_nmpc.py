from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("acados_template")
from mpc_quad.latency import NmpcLatencyPredictor, cap_reference  # noqa: E402
from mpc_quad.nmpc import NMPC, NMPCConfig, euler_from_quat, quat_from_euler, reference_window  # noqa: E402
from mpc_quad.nmpc_sim import DT, simulate, to_frame  # noqa: E402
from mpc_quad.params import X500  # noqa: E402

cfg = NMPCConfig(code_dir=str(Path(__file__).resolve().parents[1] / "build/acados_nmpc"))


@pytest.fixture(scope="module")
def nmpc():
    try:
        return NMPC(X500, cfg)
    except Exception as e:  # missing acados library / env (source scripts/acados_env.sh) / compiler
        pytest.skip(f"acados solver unavailable: {e}")


def rk4(f, x, u, h=0.005, n=4):
    z = np.zeros(3)
    for _ in range(n):
        k1 = f(x, u, z).full().ravel(); k2 = f(x + h / 2 * k1, u, z).full().ravel()
        k3 = f(x + h / 2 * k2, u, z).full().ravel(); k4 = f(x + h * k3, u, z).full().ravel()
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def test_euler_roundtrip():
    e = (0.1, -0.2, 2.5)
    assert np.allclose(euler_from_quat(quat_from_euler(*e)), e)


def test_positive_z_rate_yaws_ccw(nmpc):
    x = np.concatenate([np.zeros(6), [1, 0, 0, 0], [0, 0, 1.0]])
    for _ in range(20):
        x = rk4(nmpc.f, x, [nmpc.hover[0], 0, 0, 1.0])  # command = state rate: lag settles
    assert euler_from_quat(x[6:10])[2] > 0.1


def test_hover_stays(nmpc):
    x = np.concatenate([[0, 0, 1], np.zeros(3), [1, 0, 0, 0], np.zeros(3)])
    ref = np.tile([0, 0, 1, 0, 0, 0, 0.0], (cfg.N + 1, 1))
    for _ in range(50):
        u, _ = nmpc.solve(x, ref)
        x = rk4(nmpc.f, x, u, n=4)
    assert np.linalg.norm(x[:3] - [0, 0, 1]) < 1e-3


def test_step_response(nmpc):
    x = np.concatenate([[0, 0, 1], np.zeros(3), [1, 0, 0, 0], np.zeros(3)])
    ref = np.tile([1, 0, 1, 0, 0, 0, 0.0], (cfg.N + 1, 1))
    tilt = []
    for _ in range(int(3 / DT)):
        u, _ = nmpc.solve(x, ref)
        x = rk4(nmpc.f, x, u)
        tilt.append(np.arccos(1 - 2 * (x[7] ** 2 + x[8] ** 2)))
    assert np.linalg.norm(x[:3] - [1, 0, 1]) < 0.05
    assert max(tilt) < cfg.tilt_max + 0.02  # soft constraint


def test_traj1_closed_loop(nmpc):
    tr, rows = simulate(1, t_end=15.0, nmpc=nmpc)
    d = to_frame(tr, rows)
    d = d[d.t > 10]
    err = np.sqrt((d.x - d.x_ref) ** 2 + (d.y - d.y_ref) ** 2 + (d.z - d.z_ref) ** 2)
    assert np.sqrt((err**2).mean()) < 0.15


def test_reference_window_holds_end():
    from mpc_quad.trajectory import generate
    tr = generate(1)
    w = reference_window(tr, 99.9, 20, 0.05)
    assert w.shape == (21, 7) and np.allclose(w[-1], w[-1] * 0 + [tr.x[-1], tr.y[-1], tr.z[-1], tr.xd[-1], tr.yd[-1], tr.zd[-1], tr.psi[-1]])


def toy_f(x, u, d):  # double integrator in position; quaternion and rates frozen
    return np.concatenate([x[3:6], u[1:4], np.zeros(7)])


def test_predictor_propagates_applied_commands():
    pr = NmpcLatencyPredictor(toy_f, 0.02, 2, [0, 0, 0, 0])
    pr.push([0, 1, 0, 0]); pr.push([0, 0, 2, 0])  # in flight now: both new commands
    x = np.concatenate([np.zeros(6), [1, 0, 0, 0], np.zeros(3)])
    xp = pr.predict(x)
    assert xp[3:6] == pytest.approx([0.02, 0.04, 0])
    assert NmpcLatencyPredictor(toy_f, 0.02, 0, [0] * 4).predict(x) == pytest.approx(x)


def test_predictor_matches_nmpc_model(nmpc):
    x = np.concatenate([[0, 0, 1], [1, 0, 0], [1, 0, 0, 0], np.zeros(3)])
    u = np.array([nmpc.hover[0] * 1.05, 0.3, 0, 0])
    pr = NmpcLatencyPredictor(nmpc.f, DT, 2, u)
    assert pr.predict(x) == pytest.approx(rk4(nmpc.f, rk4(nmpc.f, x, u, h=DT / 4), u, h=DT / 4), abs=1e-9)


def test_cap_reference_translates_window():
    ref = np.array([[2.0, 0, 0, 1, 0, 0, 0], [3.0, 0, 0, 1, 0, 0, 0]])
    c = cap_reference(ref, np.zeros(3), 1.0)
    assert np.linalg.norm(c[0, :3]) == pytest.approx(1.0) and c[1, 0] == pytest.approx(2.0)
    assert np.array_equal(c[:, 3:], ref[:, 3:])
    assert cap_reference(ref, np.array([1.5, 0, 0]), 1.0) is ref and cap_reference(ref, np.zeros(3), 0) is ref


def test_nonfinite_state_returns_last_command(nmpc):
    u, info = nmpc.solve(np.full(13, np.nan), np.zeros((cfg.N + 1, 7)))
    assert np.all(np.isfinite(u)) and info["status"] == -1


def test_delay_predictor_with_cap_reduces_startup_tilt(nmpc):
    """Plant: lag 0.07 + 2 steps delay; traj 4 starts at 2 m/s 2 m away."""
    tilt = {}
    for pred, cap in ((0, 0.0), (2, 1.0)):
        nmpc._warm = False
        tr, rows = simulate(4, t_end=6.0, nmpc=nmpc, pred_steps=pred, pos_err_max=cap)
        d = to_frame(tr, rows)
        tilt[pred] = np.arccos(np.cos(d.phi) * np.cos(d.theta)).max()
    assert tilt[2] < tilt[0]


def test_warm_start_interpolates_for_short_ts(nmpc, monkeypatch):
    N, s = cfg.N, nmpc.solver
    for k in range(N + 1):
        s.set(k, "x", np.full(13, float(k)))
    for k in range(N):
        s.set(k, "u", np.full(4, float(k)))
    seen = {}

    def fake_solve():
        seen["x"], seen["u"] = s.get(3, "x"), s.get(3, "u")
        return 0

    monkeypatch.setattr(s, "solve", fake_solve)
    monkeypatch.setattr(nmpc, "_warm", True)
    nmpc.solve(np.zeros(13), np.zeros((N + 1, 7)), Ts=0.4 * cfg.dt)  # a = 0.4
    assert np.allclose(seen["x"], 3.4) and np.allclose(seen["u"], 3.4)  # 0.6 * 3 + 0.4 * 4
    monkeypatch.setattr(nmpc, "_warm", False)


def test_failure_returns_zero_rates_and_resets(nmpc, monkeypatch):
    monkeypatch.setattr(nmpc.solver, "solve", lambda: 4)
    monkeypatch.setattr(nmpc, "_u_last", np.array([10.0, 1.0, 2.0, 3.0]))
    x0 = np.concatenate([np.zeros(6), [1, 0, 0, 0], np.zeros(3)])
    u, info = nmpc.solve(x0, np.zeros((cfg.N + 1, 7)))
    assert info["status"] == 4 and np.allclose(u, [10.0, 0, 0, 0]) and not nmpc._warm
