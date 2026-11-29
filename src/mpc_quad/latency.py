"""Latency predictor: propagate the measured state through the commands still in flight."""
from collections import deque

import numpy as np

from . import mixer, plant


class LatencyPredictor:
    def __init__(self, p, Ts, n_delay, U0, omega_total0):
        self.p, self.Ts = p, Ts
        self.hist = deque([(np.asarray(U0, float), omega_total0)] * n_delay, maxlen=n_delay)

    def predict(self, state):
        for U, wt in self.hist:
            state = plant.step(state, U, wt, self.p, self.Ts)
        return state

    def push(self, omegas):
        """Record the command as applied (after rotor-speed clipping)."""
        w = np.clip(omegas, self.p.omega_min, self.p.omega_max)
        self.hist.append((mixer.inputs_from_speeds(w, self.p), mixer.omega_total(w, self.p)))


class NmpcLatencyPredictor:
    """Same idea for the NMPC: RK4 over Ts per in-flight command u = [T, w_cmd] with the NMPC dynamics f(x, u, d)."""

    def __init__(self, f, Ts, n_delay, u0, substeps=4):
        self.f, self.Ts, self.substeps = f, Ts, substeps
        self.hist = deque([np.asarray(u0, float)] * n_delay, maxlen=n_delay or None)

    def predict(self, x):
        x, h, z = np.array(x, float), self.Ts / self.substeps, np.zeros(3)
        g = lambda x, u: np.asarray(self.f(x, u, z), float).ravel()
        for u in self.hist:
            for _ in range(self.substeps):
                k1 = g(x, u); k2 = g(x + h / 2 * k1, u); k3 = g(x + h / 2 * k2, u); k4 = g(x + h * k3, u)
                x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
                x[6:10] /= np.linalg.norm(x[6:10])
        return x

    def push(self, u):
        if self.hist.maxlen:
            self.hist.append(np.asarray(u, float))


def cap_reference(ref, pos, err_max):
    """Translate the whole reference window so its first point is within err_max of pos (velocity feed-forward kept)."""
    e = ref[0, :3] - pos
    n = np.linalg.norm(e)
    if err_max <= 0 or n <= err_max:
        return ref
    ref = ref.copy()
    ref[:, :3] -= e * (1 - err_max / n)
    return ref
