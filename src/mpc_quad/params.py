"""Ports initial_constants.m."""
from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class QuadParams:
    Ix: float
    Iy: float
    Iz: float
    m: float
    g: float
    Jtp: float
    ct: float
    cq: float
    l: float
    omega_min: float  # rotor speed limits [rad/s]
    omega_max: float
    layout: str  # "plus" (thesis Hummingbird) or "x" (X500)


@dataclass(frozen=True)
class MPCConfig:
    Ts: float = 0.1
    hz: int = 4
    inner_steps: int = 4  # innerDyn_length; outer period = Ts*inner_steps
    Q: np.ndarray = field(default_factory=lambda: 10 * np.eye(3))
    S: np.ndarray = field(default_factory=lambda: 10 * np.eye(3))
    R: np.ndarray = field(default_factory=lambda: 10 * np.eye(3))
    poles: tuple = (-1.0, -2.0)
    shrinking_horizon: bool = True  # False: constant hz, reference padded by holding its last sample
    tilt_max: float | None = None  # [rad] clip phi_ref/theta_ref (None: thesis behaviour)
    thrust_max_frac: float | None = None  # clip U1 to this fraction of U1_max (torque headroom)
    anti_windup: bool = False  # keep U2..U4 at what the clipped motors deliver (incremental MPC)
    pos_err_max: float | None = None  # [m] cap |ref - pos| fed to the outer loop (start-up offsets)


HUMMINGBIRD = QuadParams(
    Ix=0.0034, Iy=0.0034, Iz=0.006, m=0.698, g=9.81, Jtp=1.302e-6,
    ct=7.6184e-8 * (60 / (2 * np.pi)) ** 2,
    cq=2.6839e-9 * (60 / (2 * np.pi)) ** 2,
    l=0.171,
    omega_min=110 * np.pi / 3, omega_max=860 * np.pi / 3,
    layout="plus",
)

# PX4 v1.16.2 x500 SDF (Gazebo): thrust = ct*omega^2, torque = cq*omega^2
X500_ARM = 0.174  # rotor x/y offset from base_link origin [m]
_M_BASE, _M_ROT, _ROT_Z = 2.0, 0.016076923076923075, 0.06
_I_BASE = np.array([0.02166666666666667, 0.02166666666666667, 0.04000000000000001])  # about base_link origin (CoM)
_I_ROT = np.array([3.8464910483993325e-07, 2.6115851691700804e-05, 2.649858234714004e-05])  # rotor link frame (unrotated)


def _x500_inertia():
    """Base + 4 rotors, parallel axis about the composite CoM (rotors at (+-ARM, +-ARM, ROT_Z))."""
    m = _M_BASE + 4 * _M_ROT
    zc = 4 * _M_ROT * _ROT_Z / m
    ix, iy, iz = _I_BASE + _M_BASE * np.array([zc**2, zc**2, 0.0])
    for sx in (1, -1):
        for sy in (1, -1):
            d = np.array([sx * X500_ARM, sy * X500_ARM, _ROT_Z - zc])
            ix, iy, iz = np.array([ix, iy, iz]) + _I_ROT + _M_ROT * np.array(
                [d[1]**2 + d[2]**2, d[0]**2 + d[2]**2, d[0]**2 + d[1]**2])
    return m, ix, iy, iz


_M, _IX, _IY, _IZ = _x500_inertia()
X500 = QuadParams(
    Ix=_IX, Iy=_IY, Iz=_IZ,
    m=_M, g=9.81, Jtp=_I_ROT[2],
    ct=8.54858e-06, cq=8.54858e-06 * 0.016, l=X500_ARM * np.sqrt(2),
    omega_min=150.0, omega_max=1000.0,  # PX4 SIM_GZ_EC_MIN/MAX
    layout="x",
)
