"""Teaching vehicle for Chapter 2: a "Falcon 9-class" two-stage rocket.

LABELS (see docs/ch02_claims_ledger.md):
  [P]  public, official SpaceX page (accessed 2026-10-23)
  [E]  public estimate (Wikipedia, citing older user guides; flagged
       "needs update" there) -- not confirmed by SpaceX
  [D]  derived by this code from [P]/[E] values
  [A]  assumption made for this thesis

This is NOT a model of the real Falcon 9. It is a vehicle with roughly
Falcon 9-like numbers, used to teach the physics. Results computed with it
are labelled MODEL.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .constants import G0, P_SL


@dataclass
class Stage:
    name: str
    m_dry: float          # kg
    m_prop: float         # kg
    n_engines: int
    thrust_sl_engine: float   # N, sea-level thrust per engine (nan if vacuum-only)
    isp_sl: float             # s
    isp_vac: float            # s
    thrust_vac_engine: float = field(default=np.nan)  # N, set for vacuum engines

    def __post_init__(self):
        if np.isnan(self.thrust_vac_engine):
            # Sea-level engine: mass flow from sea-level data, vacuum thrust
            # from vacuum Isp, exit area from the pressure-thrust difference.
            self.mdot_engine = self.thrust_sl_engine / (self.isp_sl * G0)   # [D]
            self.thrust_vac_engine = self.mdot_engine * self.isp_vac * G0  # [D]
            self.A_e_engine = (self.thrust_vac_engine - self.thrust_sl_engine) / P_SL  # [D]
        else:
            # Vacuum engine: no sea-level operation in this model.
            self.mdot_engine = self.thrust_vac_engine / (self.isp_vac * G0)
            self.A_e_engine = 0.0  # [A] back-pressure neglected (operates above ~60 km)

    @property
    def mdot(self) -> float:
        return self.n_engines * self.mdot_engine

    @property
    def thrust_vac(self) -> float:
        return self.n_engines * self.thrust_vac_engine

    @property
    def A_e(self) -> float:
        return self.n_engines * self.A_e_engine

    @property
    def c_vac(self) -> float:
        return self.isp_vac * G0

    @property
    def c_sl(self) -> float:
        return self.isp_sl * G0

    def thrust(self, p_a: float) -> float:
        return self.thrust_vac - p_a * self.A_e


def falcon9_class() -> tuple[Stage, Stage]:
    s1 = Stage(
        name="Stage 1",
        m_dry=22_200.0,        # [E] Wikipedia Falcon 9 Full Thrust spec table
        m_prop=410_900.0,      # [E] same table (gross 433,100 minus dry)
        n_engines=9,           # [P] SpaceX Falcon 9 page
        thrust_sl_engine=845e3,  # [P] SpaceX Falcon 9 page, Merlin 845 kN
        isp_sl=282.0,          # [E] Wikipedia SpaceX Merlin infobox
        isp_vac=311.0,         # [E] Wikipedia SpaceX Merlin infobox
    )
    s2 = Stage(
        name="Stage 2",
        m_dry=4_000.0,         # [E]
        m_prop=107_500.0,      # [E]
        n_engines=1,
        thrust_sl_engine=np.nan,
        isp_sl=np.nan,
        isp_vac=348.0,         # [E] SpaceX product page (2017 archive), via Wikipedia
        thrust_vac_engine=981e3,  # [P] SpaceX Falcon 9 page
    )
    return s1, s2


# Aerodynamics [A]: body diameter is public [P] (3.7 m); the drag
# coefficient curve below is a generic slender-body assumption.
DIAMETER = 3.7
AREA = np.pi * (DIAMETER / 2.0) ** 2


def drag_coefficient(mach: float) -> float:
    """Generic axial drag coefficient vs Mach [A]. Peak near Mach 1.2."""
    pts_m = np.array([0.0, 0.8, 1.2, 2.0, 3.0, 5.0, 10.0])
    pts_c = np.array([0.30, 0.32, 0.50, 0.40, 0.32, 0.25, 0.22])
    return float(np.interp(mach, pts_m, pts_c))
