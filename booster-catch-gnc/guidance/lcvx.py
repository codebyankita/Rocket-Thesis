"""Lossless convexification (LCvx) for 3-DoF minimum-fuel powered descent.

Formulation of Acikmese and Ploen (2007), "Convex programming approach to
powered descent guidance for Mars landing", J. Guidance, Control, and
Dynamics 30(5):1353-1366, in the change of variables they introduce
(Chapter 13 of the thesis):

  u = T/m (thrust acceleration), sigma = Gamma/m (slack), z = ln m

Non-convex thrust bounds rho1 <= |T| <= rho2 are replaced by the convex
  |u| <= sigma,
  rho1 e^{-z0}[1 - dz + dz^2/2] <= sigma <= rho2 e^{-z0}[1 - dz],  dz = z - z0(t),
with z0(t) = ln(m_wet - alpha rho2 t). The theory says the optimum satisfies
|u| = sigma (the relaxation is lossless); the code checks this numerically.

Discretisation: zero-order hold on u and sigma (exact for the double integrator).
Frame: Up-East-North, e1 = Up.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cvxpy as cp
import numpy as np

from sim.constants import G0


@dataclass
class PDGProblem:
    """Mars-lander-scale values chosen by the authors [A] for teaching."""
    g: np.ndarray = field(default_factory=lambda: np.array([-3.7114, 0.0, 0.0]))  # Mars surface gravity [A]
    m_wet: float = 1905.0          # kg [A]
    m_fuel: float = 400.0          # kg [A]
    isp: float = 225.0             # s [A]
    T_bar: float = 6 * 3100.0 * np.cos(np.radians(27.0))   # N, six canted engines [A]
    throttle_min: float = 0.3
    throttle_max: float = 0.8
    gamma_gs_deg: float = 30.0     # glide-slope cone half-angle from the horizontal [A]
    theta_point_deg: float = 90.0  # thrust pointing limit from vertical [A]
    r0: np.ndarray = field(default_factory=lambda: np.array([1500.0, 2000.0, 0.0]))
    v0: np.ndarray = field(default_factory=lambda: np.array([-75.0, -40.0, 0.0]))
    N: int = 60

    @property
    def alpha(self):
        return 1.0 / (self.isp * G0)

    @property
    def rho1(self):
        return self.throttle_min * self.T_bar

    @property
    def rho2(self):
        return self.throttle_max * self.T_bar


def solve_fixed_tf(p: PDGProblem, tf: float, solver: str = "CLARABEL"):
    """Minimum-fuel LCvx problem for a fixed time of flight. Returns None if infeasible."""
    N, dt = p.N, tf / p.N
    r = cp.Variable((3, N + 1))
    v = cp.Variable((3, N + 1))
    z = cp.Variable(N + 1)
    u = cp.Variable((3, N))
    s = cp.Variable(N)
    t = np.arange(N) * dt
    z0 = np.log(p.m_wet - p.alpha * p.rho2 * t)
    mu1 = p.rho1 * np.exp(-z0)
    mu2 = p.rho2 * np.exp(-z0)
    tan_gs = np.tan(np.radians(p.gamma_gs_deg))
    c = [r[:, 0] == p.r0, v[:, 0] == p.v0, z[0] == np.log(p.m_wet),
         r[:, N] == 0, v[:, N] == 0, z[N] >= np.log(p.m_wet - p.m_fuel)]
    for k in range(N):
        a = u[:, k] + p.g
        c += [v[:, k + 1] == v[:, k] + dt * a,
              r[:, k + 1] == r[:, k] + dt * v[:, k] + 0.5 * dt**2 * a,
              z[k + 1] == z[k] - p.alpha * dt * s[k]]
    dz = z[:N] - z0
    c += [cp.norm(u, axis=0) <= s,
          s >= cp.multiply(mu1, 1 - dz + cp.square(dz) / 2),
          s <= cp.multiply(mu2, 1 - dz),
          u[0, :] >= np.cos(np.radians(p.theta_point_deg)) * s,
          tan_gs * cp.norm(r[1:3, :], axis=0) <= r[0, :]]
    prob = cp.Problem(cp.Maximize(z[N]), c)
    try:
        prob.solve(solver=solver)
    except cp.SolverError:
        return None
    if prob.status not in ("optimal", "optimal_inaccurate"):
        return None
    m = np.exp(z.value)
    T = u.value * m[:N]                 # thrust (N)
    Gamma = s.value * m[:N]
    return dict(tf=tf, t=np.arange(N + 1) * dt, r=r.value, v=v.value, m=m, u=u.value, sigma=s.value,
                T=T, Tmag=np.linalg.norm(T, axis=0), Gamma=Gamma, fuel=p.m_wet - m[-1],
                gap=np.max(np.abs(np.linalg.norm(u.value, axis=0) - s.value)),
                solve_time=prob.solver_stats.solve_time)


def tf_bounds(p: PDGProblem):
    """Bracket for the time of flight (Acikmese and Ploen 2007, Eq. 31-style):
    t_min from the fastest possible fuel use is not needed for a search, so we
    use simple physical bounds: [m_dry |v0| / rho2, m_fuel / (alpha rho1)]."""
    m_dry = p.m_wet - p.m_fuel
    return m_dry * np.linalg.norm(p.v0) / p.rho2, p.m_fuel / (p.alpha * p.rho1)


def solve_min_fuel(p: PDGProblem, n_grid: int = 40, refine: int = 25):
    """Outer search over t_f: coarse grid, then golden-section refinement."""
    lo, hi = tf_bounds(p)
    grid = np.linspace(lo, hi, n_grid)
    sweep = []
    for tf in grid:
        sol = solve_fixed_tf(p, tf)
        sweep.append((tf, sol["fuel"] if sol else np.nan))
    fuels = np.array([f for _, f in sweep])
    if np.all(np.isnan(fuels)):
        raise RuntimeError("no feasible time of flight in the bracket")
    i = int(np.nanargmin(fuels))
    a, b = grid[max(i - 1, 0)], grid[min(i + 1, n_grid - 1)]
    gr = (np.sqrt(5) - 1) / 2

    def fuel(tf):
        s = solve_fixed_tf(p, tf)
        return np.inf if s is None else s["fuel"]
    c, d = b - gr * (b - a), a + gr * (b - a)
    fc, fd = fuel(c), fuel(d)
    for _ in range(refine):
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - gr * (b - a)
            fc = fuel(c)
        else:
            a, c, fc = c, d, fd
            d = a + gr * (b - a)
            fd = fuel(d)
    best = solve_fixed_tf(p, (a + b) / 2)
    return best, np.array(sweep)
