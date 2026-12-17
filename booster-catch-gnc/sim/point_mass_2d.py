"""2D point-mass ascent model over a spherical, non-rotating Earth.

Teaching model for Chapter 2 (MODEL label). It is replaced by the 6-DoF
simulator in Chapter 10. What it captures: variable mass, inverse-square
gravity, layered atmosphere, Mach-dependent drag, thrust that changes with
ambient pressure. What it ignores: Earth rotation, lift, attitude dynamics,
throttling, engine-out, staging coast.

State y = [v, gamma, h, x, m, L_grav, L_drag, L_steer, L_press]
  v      speed (m/s)
  gamma  flight-path angle above local horizontal (rad)
  h      altitude (m)
  x      downrange distance along the surface (m)
  m      mass (kg)
  L_*    running loss integrals (m/s), Section 2.5

Angle alpha (rad) is the angle from the velocity vector to the thrust
vector, positive when thrust points below the velocity (toward the horizon).

The bookkeeping identity of Eq. (2.losses) holds exactly for each burn:
  c_vac ln(m0/mf) = (v_f - v_0) + L_grav + L_drag + L_steer + L_press
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np
from scipy.integrate import solve_ivp

from .atmosphere import atmosphere
from .constants import MU_EARTH, R_EARTH
from .vehicles import AREA, Stage, drag_coefficient


@dataclass
class BurnResult:
    t: np.ndarray
    y: np.ndarray  # shape (9, N)

    @property
    def final(self) -> dict:
        v, g, h, x, m, lg, ld, ls, lp = self.y[:, -1]
        return dict(t=self.t[-1], v=v, gamma=g, h=h, x=x, m=m,
                    L_grav=lg, L_drag=ld, L_steer=ls, L_press=lp)


def _rhs(t, y, stage: Stage, m_above: float, alpha_fn: Callable[[float, np.ndarray], float]):
    v, gam, h, x, m, *_ = y
    v = max(v, 1e-3)
    r = R_EARTH + h
    g = MU_EARTH / r**2
    _, p_a, rho, a_snd = atmosphere(h)
    T = stage.thrust(p_a)
    T_vac = stage.thrust_vac
    D = 0.5 * rho * v * v * drag_coefficient(v / a_snd) * AREA
    alpha = alpha_fn(t, y)

    dv = T * np.cos(alpha) / m - D / m - g * np.sin(gam)
    dgam = -T * np.sin(alpha) / (m * v) - (g / v - v / r) * np.cos(gam)
    dh = v * np.sin(gam)
    dx = R_EARTH * v * np.cos(gam) / r
    dm = -stage.mdot
    return [dv, dgam, dh, dx, dm,
            g * np.sin(gam),               # gravity loss rate
            D / m,                          # drag loss rate
            T * (1 - np.cos(alpha)) / m,    # steering loss rate
            (T_vac - T) / m]                # back-pressure loss rate


def _crash(t, y, *args):
    """Stop the integration if the vehicle falls 1 km below the surface
    (only happens for bad steering guesses inside a solver)."""
    return y[2] + 1000.0


_crash.terminal = True


def burn(stage: Stage, y0: np.ndarray, m_above: float, duration: float,
         alpha_fn: Callable[[float, np.ndarray], float], t0: float = 0.0,
         max_step: float = 0.5) -> BurnResult:
    """Integrate one constant-mass-flow burn. y0[4] must already include
    the mass above (upper stages and payload)."""
    sol = solve_ivp(_rhs, (t0, t0 + duration), y0, args=(stage, m_above, alpha_fn),
                    rtol=1e-8, atol=1e-6, max_step=max_step, dense_output=False,
                    events=_crash)
    if not sol.success:
        raise RuntimeError(sol.message)
    return BurnResult(sol.t, sol.y)


def burn_segments(stage: Stage, y0: np.ndarray, m_above: float, breaks: list[float],
                  alpha_fn, max_step: float = 5.0) -> BurnResult:
    """Integrate a burn in pieces split at the times in `breaks`, so that steps
    never straddle a discontinuity in the steering command."""
    ts, ys, y = [], [], y0
    for i in range(len(breaks) - 1):
        r = burn(stage, y, m_above, breaks[i + 1] - breaks[i], alpha_fn,
                 t0=breaks[i], max_step=max_step)
        ts.append(r.t if i == 0 else r.t[1:])
        ys.append(r.y if i == 0 else r.y[:, 1:])
        y = r.y[:, -1]
    return BurnResult(np.concatenate(ts), np.concatenate(ys, axis=1))


# --- Standard two-stage ascent used throughout Chapter 2 -----------------

def stage1_alpha(t_kick: float = 8.0, dt_kick: float = 6.0, alpha_kick_deg: float = 2.0):
    """Vertical rise, then a short pitch-over (alpha = alpha_kick for dt_kick
    seconds), then a pure gravity turn (alpha = 0)."""
    a = np.radians(alpha_kick_deg)

    def fn(t, y):
        return a if t_kick <= t < t_kick + dt_kick else 0.0
    return fn


def linear_tangent_alpha(a: float, b: float, t0: float):
    """Pitch angle theta from the local horizontal follows tan(theta) = a + b (t - t0).
    alpha = gamma - theta."""
    def fn(t, y):
        theta = np.arctan(a + b * (t - t0))
        return y[1] - theta
    return fn


def fly_two_stage(s1: Stage, s2: Stage, payload: float, lt_a: float, lt_b: float,
                  reserve: float = 0.0, kick: dict | None = None,
                  s2_prop: float | None = None) -> tuple[BurnResult, BurnResult]:
    """Fly stage 1 (gravity turn) then stage 2 (linear tangent steering).
    reserve: stage-1 propellant held back for recovery (kg).
    s2_prop: stage-2 propellant actually burned (default: all of it)."""
    kick = kick or {}
    m_upper = s2.m_dry + s2.m_prop + payload
    m0 = s1.m_dry + s1.m_prop + m_upper
    y0 = np.array([1.0, np.pi / 2, 0.0, 0.0, m0, 0.0, 0.0, 0.0, 0.0])
    t1 = (s1.m_prop - reserve) / s1.mdot
    k = dict(dict(t_kick=8.0, dt_kick=6.0, alpha_kick_deg=2.0), **kick)
    b1 = burn_segments(s1, y0, m_upper, [0.0, k["t_kick"], k["t_kick"] + k["dt_kick"], t1],
                       stage1_alpha(**k))

    f = b1.final
    m2 = s2.m_dry + s2.m_prop + payload
    y2 = np.array([f["v"], f["gamma"], f["h"], f["x"], m2, 0, 0, 0, 0])
    prop2 = s2.m_prop if s2_prop is None else s2_prop
    t2 = prop2 / s2.mdot
    b2 = burn(s2, y2, payload, t2, linear_tangent_alpha(lt_a, lt_b, f["t"]), t0=f["t"],
              max_step=10.0)
    return b1, b2
