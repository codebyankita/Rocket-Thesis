"""Super Heavy-class booster near the catch, for the control examples of Chapter 14.

Labels: [P] primary source, [E] secondary (encyclopedia), [A] our assumption.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from sim.constants import G0
from sim.rigid_body import cylinder_inertia


@dataclass(frozen=True)
class Booster:
    m_dry: float = 275_000.0     # kg, Block 1/2 empty mass [E]
    m_prop: float = 25_000.0     # kg, propellant left near the catch [A]
    length: float = 71.0         # m, Block 1/2 height [E]
    diameter: float = 9.0        # m [E]
    l_gimbal: float = 25.0       # m, CoM above the gimbal plane [A]
    l_fin: float = 43.0          # m, grid fins above the CoM [A]
    T_engine: float = 2_452e3    # N, Raptor 3 sea-level thrust, nominal [E]
    throttle_min: float = 0.40   # Raptor family 40 to 100 % [E]
    gimbal_max: float = np.radians(15.0)     # rad [A]
    gimbal_rate: float = np.radians(30.0)    # rad/s [A]
    act_tau: float = 0.05        # s, gimbal actuator first-order lag [A]
    delay: float = 0.03          # s, sensing + computation + transport delay [A]

    @property
    def m(self):
        return self.m_dry + self.m_prop

    @property
    def J(self):
        return cylinder_inertia(self.m, self.diameter / 2, self.length)

    @property
    def Jyy(self):
        return float(self.J[1, 1])

    def hover_throttle(self, n_engines=3):
        return self.m * G0 / (n_engines * self.T_engine)

    def control_gain(self, n_engines=3, throttle=None):
        """Pitch angular acceleration per radian of gimbal, b = T l / J (small angles)."""
        thr = self.hover_throttle(n_engines) if throttle is None else throttle
        return n_engines * thr * self.T_engine * self.l_gimbal / self.Jyy
