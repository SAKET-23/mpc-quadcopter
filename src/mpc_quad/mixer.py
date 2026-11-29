"""Motor mapping: omega^2 -> U = [U1, U2, U3, U4] (port of MAIN_LPV_MPC_drone.m)."""
import numpy as np

from mpc_quad.params import X500_ARM as A, QuadParams

# PX4 x500 SDF, FLU body frame; index i = ActuatorMotors control[i] = gz motorNumber i
# (spin +1 = gz "ccw", counter-clockwise seen from above)
X500_GEOMETRY = (
    A * np.array([[1.0, -1.0], [-1.0, 1.0], [1.0, 1.0], [-1.0, -1.0]]),
    np.array([1.0, 1.0, -1.0, -1.0]),
)


def x_allocation(positions_xy, spin_dirs, ct, cq):
    """4x4 matrix mapping omega^2 -> U in FLU body frame (spin +1 = CCW from above)."""
    x, y = positions_xy[:, 0], positions_xy[:, 1]
    return np.array([ct * np.ones(4), ct * y, -ct * x, -cq * np.asarray(spin_dirs)])


def _geometry(p):
    if p.layout == "plus":
        # MAIN lines 63-66: U2=ct*l*(w2^2-w4^2), U3=ct*l*(w3^2-w1^2), U4=cq*(-w1^2+w2^2-w3^2+w4^2)
        l = p.l
        return np.array([[l, 0], [0, l], [-l, 0], [0, -l]]), np.array([1.0, -1.0, 1.0, -1.0])
    return X500_GEOMETRY


def _alloc(p):
    return x_allocation(*_geometry(p), p.ct, p.cq)


def inputs_from_speeds(omegas, p):
    return _alloc(p) @ np.asarray(omegas, float) ** 2


def speeds_from_inputs(U, p):
    w2 = np.linalg.solve(_alloc(p), np.asarray(U, float))
    return np.sqrt(np.clip(w2, 0.0, None))  # MATLAB goes imaginary here; we clip


def omega_total(omegas, p):
    # MAIN: w1 - w2 + w3 - w4 == sum(spin_i * w_i)
    return float(_geometry(p)[1] @ np.asarray(omegas, float))


def input_bounds(p):
    A = _alloc(p)
    lo, hi = p.omega_min**2, p.omega_max**2
    ext = np.stack([np.where(A > 0, A * lo, A * hi).sum(1), np.where(A > 0, A * hi, A * lo).sum(1)])
    return ext[0], ext[1]


def omega_to_actuator(omegas, p):
    """PX4 ActuatorMotors control in [0, 1] <- rotor speed (linear map omega_min..omega_max)."""
    return np.clip((np.asarray(omegas, float) - p.omega_min) / (p.omega_max - p.omega_min), 0.0, 1.0)
