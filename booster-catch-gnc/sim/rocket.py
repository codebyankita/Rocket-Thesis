"""Closed-form rocket physics from Chapter 2.

Each function matches one numbered equation in thesis/ch02/ch02.tex.
SI units: m, s, kg, N, Pa.
"""
from __future__ import annotations

import numpy as np

from .constants import G0, MU_EARTH, OMEGA_EARTH, R_EARTH


# --- Thrust and specific impulse (Sections 2.2 and 2.3) -------------------

def thrust(mdot: float, v_e: float, p_e: float, p_a: float, A_e: float) -> float:
    """Eq. (2.thrust): F = mdot v_e + (p_e - p_a) A_e."""
    return mdot * v_e + (p_e - p_a) * A_e


def effective_exhaust_velocity(F: float, mdot: float) -> float:
    """Eq. (2.c): c = F / mdot."""
    return F / mdot


def isp_from_c(c: float) -> float:
    """Eq. (2.isp): Isp = c / g0, in seconds."""
    return c / G0


def c_from_isp(isp: float) -> float:
    return isp * G0


def thrust_at_pressure(F_vac: float, A_e: float, p_a: float) -> float:
    """Thrust of a fixed nozzle at ambient pressure p_a: F = F_vac - p_a A_e."""
    return F_vac - p_a * A_e


# --- Rocket equation (Section 2.4) ----------------------------------------

def delta_v(c: float, m0: float, mf: float) -> float:
    """Tsiolkovsky: dv = c ln(m0/mf)."""
    return c * np.log(m0 / mf)


def mass_ratio_for(dv: float, c: float) -> float:
    """Inverse rocket equation: m0/mf = exp(dv/c)."""
    return np.exp(dv / c)


def propellant_fraction_for(dv: float, c: float) -> float:
    """Fraction of initial mass that must be propellant: 1 - exp(-dv/c)."""
    return 1.0 - np.exp(-dv / c)


def burn_time(m_prop: float, mdot: float) -> float:
    return m_prop / mdot


# --- Hover and landing burn (Section 2.6) ---------------------------------

def hover_mass_flow(m: float, c: float, g: float = G0) -> float:
    """Propellant flow needed to hover: mdot = m g / c."""
    return m * g / c


def hover_time(m0: float, m_prop: float, c: float, g: float = G0) -> float:
    """Time a vehicle can hover on m_prop of propellant (thrust tracks weight).
    From m dv = 0 and T = m g: dm/dt = -m g / c  =>  t = (c/g) ln(m0/(m0-m_prop))."""
    return (c / g) * np.log(m0 / (m0 - m_prop))


def stopping_distance(v: float, a_thrust: float, g: float = G0) -> float:
    """Constant-acceleration stop from downward speed v: h = v^2 / (2 (a_T - g))."""
    net = a_thrust - g
    if net <= 0:
        return np.inf
    return v * v / (2.0 * net)


def stopping_time(v: float, a_thrust: float, g: float = G0) -> float:
    net = a_thrust - g
    return np.inf if net <= 0 else v / net


# --- Staging (Section 2.7) -------------------------------------------------

def stage_delta_v(c: float, m_dry: float, m_prop: float, m_above: float) -> float:
    """Delta-v of one stage carrying m_above (upper stages + payload)."""
    m0 = m_dry + m_prop + m_above
    return delta_v(c, m0, m_dry + m_above)


def multistage_delta_v(stages: list[dict], payload: float) -> list[float]:
    """stages: list from bottom to top of dicts with keys c, m_dry, m_prop.
    Returns the delta-v of each stage (bottom first)."""
    out = []
    for i, s in enumerate(stages):
        above = payload + sum(t["m_dry"] + t["m_prop"] for t in stages[i + 1:])
        out.append(stage_delta_v(s["c"], s["m_dry"], s["m_prop"], above))
    return out


def payload_fraction_equal_stages(dv_total: float, c: float, eps: float, n: int) -> float:
    """Overall payload fraction of n identical-c, identical-eps stages that
    split dv_total equally (the optimum for equal c and eps).
    eps = m_dry / (m_dry + m_prop) is the structural coefficient.
    Per stage: payload ratio pi = (exp(-dv/c) - eps) / (1 - eps)."""
    r = np.exp(-dv_total / (n * c))
    pi = (r - eps) / (1.0 - eps)
    if np.any(pi <= 0):
        return 0.0
    return float(pi ** n)


# --- Orbits (Section 2.8) --------------------------------------------------

def v_circular(r: float, mu: float = MU_EARTH) -> float:
    return np.sqrt(mu / r)


def vis_viva(r: float, a: float, mu: float = MU_EARTH) -> float:
    return np.sqrt(mu * (2.0 / r - 1.0 / a))


def v_escape(r: float, mu: float = MU_EARTH) -> float:
    return np.sqrt(2.0 * mu / r)


def earth_rotation_speed(lat_deg: float) -> float:
    """Eastward surface speed at latitude: omega R cos(phi)."""
    return OMEGA_EARTH * R_EARTH * np.cos(np.radians(lat_deg))


# --- Price of reuse (Section 2.9) -----------------------------------------

def reserve_propellant(dv_return: float, c: float, m_dry: float) -> float:
    """Propellant the booster must still carry at separation to give its
    empty mass dv_return later: m_res = m_dry (exp(dv/c) - 1)."""
    return m_dry * (np.exp(dv_return / c) - 1.0)
