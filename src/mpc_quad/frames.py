"""PX4 odometry (NED world, FRD body) -> controller state (ENU world, FLU body, ZYX Euler)."""
import numpy as np

_NED2ENU = np.array([[0.0, 1, 0], [1, 0, 0], [0, 0, -1]])
_FRD2FLU = np.diag([1.0, -1, -1])


def _quat_to_R(q):
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def odometry_to_state(pos_ned, q_ned_frd, vel_ned, omega_frd):
    R = _NED2ENU @ _quat_to_R(q_ned_frd) @ _FRD2FLU  # FLU body -> ENU world
    uvw = R.T @ (_NED2ENU @ np.asarray(vel_ned, float))
    pqr = _FRD2FLU @ np.asarray(omega_frd, float)
    xyz = _NED2ENU @ np.asarray(pos_ned, float)
    theta = -np.arcsin(np.clip(R[2, 0], -1, 1))  # R = Rz(psi) Ry(theta) Rx(phi), as plant.py
    phi, psi = np.arctan2(R[2, 1], R[2, 2]), np.arctan2(R[1, 0], R[0, 0])
    return np.concatenate([uvw, pqr, xyz, [phi, theta, psi]])


def quat_ned_frd_to_enu_flu(q):
    """[w,x,y,z] FRD->NED  ->  FLU->ENU (closed form of NED2ENU R FRD2FLU; no singularity at any yaw)."""
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([w + z, x + y, x - y, w - z]) / np.sqrt(2)


def nmpc_state(pos_ned, q_ned_frd, vel_ned, omega_frd, offset):
    """13-state [p_enu + offset, v_enu, q_flu->enu, w_flu] of the NMPC."""
    return np.concatenate([_NED2ENU @ np.asarray(pos_ned, float) + offset, _NED2ENU @ np.asarray(vel_ned, float),
                           quat_ned_frd_to_enu_flu(q_ned_frd), _FRD2FLU @ np.asarray(omega_frd, float)])


def rates_flu_to_frd(r):
    return _FRD2FLU @ np.asarray(r, float)  # the flip is its own inverse


def thrust_to_norm(T):
    """Collective thrust [N] -> PX4 normalised thrust (T_norm = motor command u for all four motors, THR_MDL_FAC = 0,
    gz: omega = 150 + 850 u, per-motor thrust ct omega^2)."""
    from . import mixer
    from .params import X500
    return float(mixer.omega_to_actuator(np.sqrt(max(T, 0.0) / (4 * X500.ct)), X500))


class YawUnwrapper:
    """Keeps psi continuous (the thesis reference psi is unwrapped and grows past 2*pi)."""

    def __init__(self, psi0_ref):
        self._ref, self._last = psi0_ref, None

    def __call__(self, psi_wrapped):
        if self._last is None:
            self._last = psi_wrapped + 2 * np.pi * round((self._ref - psi_wrapped) / (2 * np.pi))
        else:
            self._last += (psi_wrapped - self._last + np.pi) % (2 * np.pi) - np.pi
        return float(self._last)
