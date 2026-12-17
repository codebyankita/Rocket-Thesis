"""Dead-reckoning drift along one horizontal axis (Chapter 11, Section 11.2).

Error equations for a vehicle whose specific force f points up (a landing burn,
f about g or more):

    d(dv)/dt   = b_a + n_a + f * dtheta      (tilt error leaks thrust sideways)
    d(dtheta)/dt = b_g + n_g

With constant biases and white noise of densities N_a, N_g, the position error
variance after time t is

    sigma_p^2 = (b_a t^2 / 2)^2 + (f b_g t^3 / 6)^2 + N_a^2 t^3 / 3 + f^2 N_g^2 t^5 / 20.
"""
from __future__ import annotations

import numpy as np

from nav.imu import IMUSpec


def drift_sigma(spec: IMUSpec, t: np.ndarray, f: float = 9.80665) -> dict:
    ba, bg = spec.ba, spec.bg
    terms = dict(acc_bias=(ba * t**2 / 2) ** 2, gyro_bias=(f * bg * t**3 / 6) ** 2,
                 acc_noise=spec.na**2 * t**3 / 3, gyro_noise=f**2 * spec.ng**2 * t**5 / 20)
    terms["total"] = sum(terms.values())
    return {k: np.sqrt(v) for k, v in terms.items()}


def drift_mc(spec: IMUSpec, T: float, runs: int, rng, f: float = 9.80665, dt: float = 0.01):
    """Monte Carlo of the error equations (biases drawn per run, white noise per step)."""
    n = int(round(T / dt))
    ba = rng.normal(0, spec.ba, runs)
    bg = rng.normal(0, spec.bg, runs)
    p = np.zeros(runs); v = np.zeros(runs); th = np.zeros(runs)
    out = np.empty((n, runs))
    for k in range(n):
        na = spec.na / np.sqrt(dt) * rng.normal(size=runs)
        ng = spec.ng / np.sqrt(dt) * rng.normal(size=runs)
        a = ba + na + f * th
        p += v * dt + 0.5 * a * dt**2
        v += a * dt
        th += (bg + ng) * dt
        out[k] = p
    return (np.arange(n) + 1) * dt, out
