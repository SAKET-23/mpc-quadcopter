import numpy as np
import pytest

from mpc_quad.frames import (_FRD2FLU, _NED2ENU, YawUnwrapper, _quat_to_R, nmpc_state, odometry_to_state,
                             quat_ned_frd_to_enu_flu, rates_flu_to_frd, thrust_to_norm)


def q_yaw(a):  # NED yaw about +z(down)
    return [np.cos(a / 2), 0, 0, np.sin(a / 2)]


def test_facing_north_and_east():
    z = np.zeros(3)
    assert odometry_to_state(z, [1, 0, 0, 0], z, z)[11] == pytest.approx(np.pi / 2)
    s = odometry_to_state(z, q_yaw(np.pi / 2), z, z)
    assert s[11] == pytest.approx(0, abs=1e-12) and s[9:11] == pytest.approx([0, 0], abs=1e-12)


def test_position_and_rates():
    s = odometry_to_state([1, 2, -3], [1, 0, 0, 0], np.zeros(3), [0.1, 0.2, 0.3])
    np.testing.assert_allclose(s[6:9], [2, 1, 3])
    np.testing.assert_allclose(s[3:6], [0.1, -0.2, -0.3])


def test_velocity_body():
    # facing North (ENU psi pi/2), flying North at 1 m/s -> forward u = 1
    s = odometry_to_state(np.zeros(3), [1, 0, 0, 0], [1, 0, -0.5], np.zeros(3))
    np.testing.assert_allclose(s[:3], [1, 0, 0.5], atol=1e-12)


def test_round_trip_angles():
    from mpc_quad.plant import dynamics  # noqa: F401  (R convention documented there)
    rng = np.random.default_rng(0)
    for _ in range(20):
        phi, th, psi = rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-3, 3)
        c, s_ = np.cos, np.sin
        R = (np.array([[c(psi), -s_(psi), 0], [s_(psi), c(psi), 0], [0, 0, 1]])
             @ np.array([[c(th), 0, s_(th)], [0, 1, 0], [-s_(th), 0, c(th)]])
             @ np.array([[1, 0, 0], [0, c(phi), -s_(phi)], [0, s_(phi), c(phi)]]))  # FLU->ENU
        P = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])  # involution: ENU<->NED
        F = np.diag([1, -1, -1])
        Rn = P @ R @ F  # FRD->NED
        w = np.sqrt(1 + np.trace(Rn)) / 2
        q = [w, (Rn[2, 1] - Rn[1, 2]) / (4 * w), (Rn[0, 2] - Rn[2, 0]) / (4 * w), (Rn[1, 0] - Rn[0, 1]) / (4 * w)]
        out = odometry_to_state(np.zeros(3), q, np.zeros(3), np.zeros(3))[9:]
        np.testing.assert_allclose(out, [phi, th, psi], atol=1e-9)


def test_yaw_unwrapper():
    u = YawUnwrapper(2 * np.pi + 0.1)
    assert u(0.1) == pytest.approx(2 * np.pi + 0.1)
    assert u(3.0) == pytest.approx(2 * np.pi + 3.0)
    assert u(-3.0) == pytest.approx(4 * np.pi - 3.0)  # crossed +-pi, keeps growing
    assert u(3.0) == pytest.approx(2 * np.pi + 3.0)


def test_velocity_body_rotated_attitude():
    # NED velocity -> body (FLU) for a yawed + pitched + rolled vehicle: |v| preserved, and R @ v_body == v_enu
    phi, th, psi = 0.3, -0.2, 0.9
    c, s = np.cos, np.sin
    R = (np.array([[c(psi), -s(psi), 0], [s(psi), c(psi), 0], [0, 0, 1]])
         @ np.array([[c(th), 0, s(th)], [0, 1, 0], [-s(th), 0, c(th)]])
         @ np.array([[1, 0, 0], [0, c(phi), -s(phi)], [0, s(phi), c(phi)]]))  # FLU->ENU
    P, F = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]]), np.diag([1, -1, -1])
    Rn = P @ R @ F
    w = np.sqrt(1 + np.trace(Rn)) / 2
    q = [w, (Rn[2, 1] - Rn[1, 2]) / (4 * w), (Rn[0, 2] - Rn[2, 0]) / (4 * w), (Rn[1, 0] - Rn[0, 1]) / (4 * w)]
    v_ned = np.array([1.0, -2.0, 0.5])
    s_ = odometry_to_state(np.zeros(3), q, v_ned, np.zeros(3))
    np.testing.assert_allclose(R @ s_[:3], P @ v_ned, atol=1e-9)


def test_quat_matches_matrix_chain_incl_yaw_pi():
    rng = np.random.default_rng(0)
    qs = list(rng.normal(size=(200, 4))) + [q_yaw(np.pi / 2 + 1e-9 * k) for k in range(3)] + [[0, 0, 0, 1.0], [0, 1.0, 0, 0]]
    for q in qs:
        R = _NED2ENU @ _quat_to_R(q) @ _FRD2FLU
        assert _quat_to_R(quat_ned_frd_to_enu_flu(q)) == pytest.approx(R, abs=1e-12)  # NED yaw pi/2 == ENU yaw 0, +-pi cases below


def test_level_yaw_pi_enu_is_finite_unit_quat():
    q = quat_ned_frd_to_enu_flu(q_yaw(-np.pi / 2))  # ENU yaw = pi/2 - (-pi/2) = pi
    assert np.all(np.isfinite(q)) and np.linalg.norm(q) == pytest.approx(1.0) and abs(q[3]) == pytest.approx(1.0)


def test_nmpc_state_layout():
    x = nmpc_state([1, 2, -3], [1, 0, 0, 0], [0.5, 0.25, -0.1], [0.1, 0.2, 0.3], np.array([0, -1.0, 0]))
    np.testing.assert_allclose(x[:3], [2, 0, 3])
    np.testing.assert_allclose(x[3:6], [0.25, 0.5, 0.1])
    np.testing.assert_allclose(x[10:], [0.1, -0.2, -0.3])


def test_thrust_and_rate_conversion():
    pytest.importorskip("casadi")  # nmpc imports casadi at module level (optional 'nmpc' extra)
    from mpc_quad.nmpc import NMPCConfig
    from mpc_quad.params import X500
    assert thrust_to_norm(X500.m * X500.g) == pytest.approx(0.729, abs=2e-3)
    assert thrust_to_norm(0.85 * 4 * X500.ct * X500.omega_max**2) == pytest.approx(0.908, abs=2e-3)
    assert thrust_to_norm(0.0) == 0.0
    np.testing.assert_allclose(rates_flu_to_frd([1, 2, 3]), [1, -2, -3])
