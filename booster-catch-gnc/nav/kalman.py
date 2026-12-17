"""Linear Kalman filter and the 1-D landing-burn example (Chapter 11, Section 11.3)."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from sim.constants import G0


def predict(x, P, F, Q, u_term=None):
    x = F @ x + (0 if u_term is None else u_term)
    P = F @ P @ F.T + Q
    return x, 0.5 * (P + P.T)


def update(x, P, z, H, R):
    """Kalman update in Joseph form, which keeps P symmetric and positive definite
    even with rounding errors. Returns x, P, innovation, S and NIS."""
    y = z - H @ x
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T            # K = P H^T S^-1
    I_KH = np.eye(len(x)) - K @ H
    P = I_KH @ P @ I_KH.T + K @ R @ K.T
    nis = float(y @ np.linalg.solve(S, y))
    return x + K @ y, 0.5 * (P + P.T), y, S, nis


# ---------------------------------------------------------------------------
# 1-D example: vertical landing burn, accelerometer + radar altimeter.
# State x = [h, v, b] (height above the catch point, vertical speed, accelerometer bias).
# ---------------------------------------------------------------------------

@dataclass
class Burn1D:
    h0: float = 1500.0          # m [A]
    v0: float = -150.0          # m/s [A]
    dt: float = 0.01            # s, IMU at 100 Hz
    alt_rate: float = 20.0      # Hz, inside the 10 to 60 Hz of Frick (2021) [P]
    acc_bias: float = 1.0e-3 * G0   # 1 mg, HG1700 class [P]
    acc_vrw: float = 0.02 / 60      # m/s/sqrt(s), HG1700 class [P]
    alt_floor: float = 0.23         # m, 1 sigma: +-1.5 ft read as 2 sigma [A]
    alt_frac: float = 0.01          # 1 sigma: +-2% read as 2 sigma [A]

    @property
    def T(self):                    # constant deceleration to stop at h = 0
        return 2 * self.h0 / -self.v0

    @property
    def a(self):
        return self.v0**2 / (2 * self.h0)

    def alt_sigma(self, h):
        return max(self.alt_floor, self.alt_frac * abs(h))


def run_1d(cfg: Burn1D, rng, q_scale=1.0, model_bias=True, P0_scale=1.0, r_scale=1.0):
    """Simulate truth and run the filter. Returns a dict of arrays.
    q_scale and model_bias create deliberately mistuned filters for Fig. 11.4."""
    n = int(round(cfg.T / cfg.dt))
    every = int(round(1 / (cfg.alt_rate * cfg.dt)))
    dt = cfg.dt
    b_true = rng.normal(0, cfg.acc_bias)
    h, v = cfg.h0, cfg.v0
    # initial knowledge [A]: 5 m and 1 m/s (1 sigma), e.g. from GNSS before the burn
    sig0 = np.array([5.0, 1.0, cfg.acc_bias])
    x = np.array([h, v, 0.0]) + rng.normal(0, sig0) * np.array([1, 1, 0])
    P = np.diag(sig0**2) * P0_scale
    F = np.array([[1, dt, -0.5 * dt**2], [0, 1, -dt], [0, 0, 1.0]])
    if not model_bias:
        F[:, 2] = 0
        F[2, 2] = 1
        P[2, 2] = 1e-20
    G = np.array([0.5 * dt**2, dt, 0])
    Q = q_scale * cfg.acc_vrw**2 * dt * np.outer(G / dt, G / dt) + np.diag([0, 0, 1e-14])
    H = np.array([[1.0, 0, 0]])
    out = {k: [] for k in ("t", "h", "v", "b", "xh", "P", "nis", "z")}
    for k in range(n):
        t = k * dt
        a_true = cfg.a                      # net vertical acceleration (up positive)
        f_meas = a_true + G0 + b_true + cfg.acc_vrw / np.sqrt(dt) * rng.normal()
        # filter prediction uses measured specific force minus gravity
        x, P = predict(x, P, F, Q, u_term=G * (f_meas - G0))
        # truth propagation (exact for constant acceleration)
        h, v = h + v * dt + 0.5 * a_true * dt**2, v + a_true * dt
        if (k + 1) % every == 0:
            z = h + rng.normal(0, cfg.alt_sigma(h))
            R = np.array([[r_scale * cfg.alt_sigma(x[0]) ** 2]])
            x, P, _, _, nis = update(x, P, np.array([z]), H, R)
            out["nis"].append(nis)
            out["z"].append((t + dt, z))
        out["t"].append(t + dt); out["h"].append(h); out["v"].append(v); out["b"].append(b_true)
        out["xh"].append(x.copy()); out["P"].append(P.copy())
    return {k: np.array(v) for k, v in out.items()}


def nees(run, idx=(0, 1)) -> np.ndarray:
    """Normalised estimation error squared over the states in idx (default h, v).
    The bias is left out by default so that a filter that does not model the bias
    (P_bb ~ 0) can be compared on the same two states."""
    idx = list(idx)
    e = (np.stack([run["h"], run["v"], run["b"]], axis=1) - run["xh"])[:, idx]
    P = run["P"][:, idx][:, :, idx]
    return np.einsum("ki,kij,kj->k", e, np.linalg.inv(P), e)
