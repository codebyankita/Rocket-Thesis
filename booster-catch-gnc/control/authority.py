"""Which actuator can turn the booster when (Chapter 14, Sections 14.3 and 14.4).

Compares the largest pitch torque available from grid fins, cold-gas thrusters
and gimballed engines along a simple engines-first descent. All aerodynamic
numbers are assumptions [A]; the transonic loss follows the reported cell
choking of grid fins (Hiroshima and Tatsumi, ICAS 2004) [E].
"""
from __future__ import annotations

import numpy as np

from control.vehicle import Booster
from sim.atmosphere import atmosphere
from sim.constants import G0

FIN_AREA = 20.0          # m^2 per fin, planform [A]
FIN_CNA = 2.0            # normal-force slope per rad on fin area [A]
FIN_DEFL = np.radians(20.0)   # deflection limit [A]
FINS_PITCH = 2           # fins that act in pitch [A]
CD_BODY = 1.0            # engines-first axial drag coefficient [A]
RCS_FORCE = 2_000.0      # N per thruster, cold gas [A]
RCS_PAIR = 2             # thrusters firing for pitch [A]


def transonic_factor(mach: float) -> float:
    """Loss of grid-fin effectiveness from cell choking near Mach 1 [A, shape from E]."""
    return 1.0 - 0.4 * np.exp(-((mach - 1.0) / 0.2) ** 2)


def descent(B: Booster, h0=40_000.0, v0=900.0, h_burn=1_500.0, dt=0.05):
    """Vertical ballistic fall with drag from h0 at speed v0 down to h_burn."""
    A = np.pi * (B.diameter / 2) ** 2
    m = B.m + 60_000.0    # extra landing propellant on board during the fall [A]
    h, v = h0, v0
    rows = []
    while h > h_burn:
        _, _, rho, a = atmosphere(h)
        q = 0.5 * rho * v**2
        acc = G0 - q * CD_BODY * A / m          # downward positive
        v += acc * dt
        h -= v * dt
        rows.append((h, v, q, v / a))
    return np.array(rows)


def fin_torque(B: Booster, q: float, mach: float) -> float:
    return FINS_PITCH * q * FIN_AREA * FIN_CNA * FIN_DEFL * transonic_factor(mach) * B.l_fin


def rcs_torque(B: Booster) -> float:
    return RCS_PAIR * RCS_FORCE * B.l_fin


def gimbal_torque(B: Booster, n_engines: int, throttle: float) -> float:
    return n_engines * throttle * B.T_engine * B.l_gimbal * np.sin(B.gimbal_max)
