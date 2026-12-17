"""US Standard Atmosphere 1976, layers 0 to 86 km (geopotential altitude).

This is the textbook layered model: temperature is piecewise linear in
geopotential altitude, pressure follows from hydrostatic balance and the
ideal gas law. Above 86 km we return a small exponential tail; Chapter 2
only needs pressure for the thrust model and density for drag.
"""
from __future__ import annotations

import numpy as np

from .constants import G0, P_SL, R_EARTH

R_AIR = 287.05287  # J/(kg K), specific gas constant used by US76
GAMMA_AIR = 1.4

# Layer base geopotential altitude (m) and temperature lapse rate (K/m).
_H_BASE = np.array([0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0])
_LAPSE = np.array([-0.0065, 0.0, 0.0010, 0.0028, 0.0, -0.0028, -0.0020])

# Precompute base temperature and pressure of each layer.
_T_BASE = [288.15]
_P_BASE = [P_SL]
for i, L in enumerate(_LAPSE):
    dh = _H_BASE[i + 1] - _H_BASE[i]
    T0, p0 = _T_BASE[-1], _P_BASE[-1]
    T1 = T0 + L * dh
    if L == 0.0:
        p1 = p0 * np.exp(-G0 * dh / (R_AIR * T0))
    else:
        p1 = p0 * (T1 / T0) ** (-G0 / (L * R_AIR))
    _T_BASE.append(T1)
    _P_BASE.append(p1)


def geopotential(z: float) -> float:
    """Geometric altitude z (m) to geopotential altitude h (m)."""
    return R_EARTH * z / (R_EARTH + z)


def atmosphere(z: float) -> tuple[float, float, float, float]:
    """Return (temperature K, pressure Pa, density kg/m^3, speed of sound m/s)
    at geometric altitude z (m). Valid 0 to 86 km; exponential tail above."""
    z = max(float(z), 0.0)
    h = geopotential(z)
    if h >= _H_BASE[-1]:
        T = _T_BASE[-1]
        p = _P_BASE[-1] * np.exp(-G0 * (h - _H_BASE[-1]) / (R_AIR * T))
    else:
        i = int(np.searchsorted(_H_BASE, h, side="right") - 1)
        L, T0, p0 = _LAPSE[i], _T_BASE[i], _P_BASE[i]
        dh = h - _H_BASE[i]
        T = T0 + L * dh
        if L == 0.0:
            p = p0 * np.exp(-G0 * dh / (R_AIR * T0))
        else:
            p = p0 * (T / T0) ** (-G0 / (L * R_AIR))
    rho = p / (R_AIR * T)
    a = np.sqrt(GAMMA_AIR * R_AIR * T)
    return T, p, rho, a
