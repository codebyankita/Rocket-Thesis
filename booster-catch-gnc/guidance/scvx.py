"""Successive convexification (SCvx) for free-final-time 6-DoF powered landing.

Implements the method of Szmuk and Acikmese, "Successive Convexification for
6-DoF Mars Rocket Powered Landing with Free-Final-Time", AIAA SciTech 2018,
arXiv:1802.03827 (Chapter 13 of the thesis):

  * state x = [m, r_I, v_I, q_{B/I}, omega_B] (14), control u = T_B (3)
  * time dilation sigma = t_f; dynamics x' = sigma f(x, u) on tau in [0, 1]
  * first-order-hold (FOH) control, exact discretisation of the linearised
    dynamics by integrating the state transition matrix
  * virtual control nu (all 14 states), soft trust regions on (x, u) and sigma
  * the non-convex minimum-thrust bound is linearised about the last iterate
  * each iteration is a second-order cone program (SOCP), solved with CVXPY

Conventions: inertial frame Up-East-North (e1 = Up), body X = vehicle axis.
All quantities are the paper's non-dimensional units unless stated.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import cvxpy as cp
import numpy as np
import sympy as sp


@dataclass
class LandingProblem:
    """Problem data. Defaults are Table 1 and Table 2 of Szmuk and Acikmese
    (2018). Values the paper does not state are marked UNSTATED [A]."""
    m_wet: float = 2.0
    m_dry: float = 1.0
    T_min: float = 0.3
    T_max: float = 5.0
    delta_max_deg: float = 20.0          # gimbal
    theta_max_deg: float = 90.0          # tilt
    gamma_gs_deg: float = 20.0           # glide slope
    omega_max_deg: float = 60.0          # deg per time unit
    J: np.ndarray = field(default_factory=lambda: 1e-2 * np.eye(3))
    r_T: np.ndarray = field(default_factory=lambda: np.array([-1e-2, 0.0, 0.0]))
    g: np.ndarray = field(default_factory=lambda: np.array([-1.0, 0.0, 0.0]))
    alpha_m: float = 0.01                # UNSTATED [A]: 1/(Isp g0) not given in the paper
    r0: np.ndarray = field(default_factory=lambda: np.array([4.0, 4.0, 0.0]))
    v0: np.ndarray = field(default_factory=lambda: np.array([0.0, -4.0, 0.0]))  # 4 west; vertical UNSTATED [A]
    w0: np.ndarray = field(default_factory=lambda: np.zeros(3))
    vf: np.ndarray = field(default_factory=lambda: np.array([-0.1, 0.0, 0.0]))
    qf: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    # algorithm (Table 2)
    K: int = 50
    w_nu: float = 1e5
    w_delta: float = 1e-3
    w_delta_sigma: float = 1e-1
    nu_tol: float = 1e-10
    delta_tol: float = 1e-3
    max_iter: int = 15


class Rocket6DoF:
    """Symbolic dynamics and Jacobians, compiled to NumPy with SymPy."""

    def __init__(self, p: LandingProblem):
        self.p = p
        x = sp.Matrix(sp.symbols("m rx ry rz vx vy vz q0 q1 q2 q3 wx wy wz", real=True))
        u = sp.Matrix(sp.symbols("ux uy uz", real=True))
        m, v, q, w = x[0], x[4:7, 0], x[7:11, 0], x[11:14, 0]
        q0, q1, q2, q3 = q
        C_IB = sp.Matrix([
            [1 - 2 * (q2**2 + q3**2), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)],
            [2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1**2 + q3**2), 2 * (q2 * q3 - q0 * q1)],
            [2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1**2 + q2**2)]])
        wx, wy, wz = w
        Om = sp.Matrix([[0, -wx, -wy, -wz], [wx, 0, wz, -wy], [wy, -wz, 0, wx], [wz, wy, -wx, 0]])
        J = sp.Matrix(p.J)
        rT = sp.Matrix(p.r_T)
        g = sp.Matrix(p.g)
        f = sp.Matrix.vstack(
            sp.Matrix([-p.alpha_m * sp.sqrt(u.dot(u))]),
            v,
            C_IB * u / m + g,
            Om * q / 2,
            J.inv() * (rT.cross(u) - w.cross(J * w)))
        self.f = sp.lambdify((x, u), f, "numpy")
        self.A = sp.lambdify((x, u), f.jacobian(x), "numpy")
        self.B = sp.lambdify((x, u), f.jacobian(u), "numpy")

    def fx(self, x, u):
        return np.asarray(self.f(x, u), float).ravel()


def discretize(model: Rocket6DoF, X, U, sigma, substeps: int = 10):
    """FOH exact discretisation about (X, U, sigma):
       x[k+1] = A_k x[k] + B_k u[k] + C_k u[k+1] + S_k sigma + z_k
    The augmented ODE (in tau) is integrated with RK4."""
    n, mu = X.shape[0], U.shape[0]
    K = X.shape[1]
    dtau = 1.0 / (K - 1)
    A_, B_, C_, S_, z_ = [], [], [], [], []
    for k in range(K - 1):
        uk, uk1 = U[:, k], U[:, k + 1]

        def rhs(s, y):
            xs = y[:n]
            Phi = y[n:n + n * n].reshape(n, n)
            Bm = y[n + n * n:n + n * n + n * mu].reshape(n, mu)
            Bp = y[n + n * n + n * mu:n + n * n + 2 * n * mu].reshape(n, mu)
            S = y[n + n * n + 2 * n * mu:n + n * n + 2 * n * mu + n]
            z = y[n + n * n + 2 * n * mu + n:]
            us = (1 - s) * uk + s * uk1
            f = model.fx(xs, us)
            A = sigma * np.asarray(model.A(xs, us), float)
            B = sigma * np.asarray(model.B(xs, us), float)
            return np.concatenate([
                sigma * f,
                (A @ Phi).ravel(),
                (A @ Bm + B * (1 - s)).ravel(),
                (A @ Bp + B * s).ravel(),
                A @ S + f,
                A @ z - A @ xs - B @ us])

        y = np.concatenate([X[:, k], np.eye(n).ravel(), np.zeros(2 * n * mu + 2 * n)])
        h = 1.0 / substeps
        s = 0.0
        for _ in range(substeps):  # s runs over [0, 1] across the interval
            k1 = rhs(s, y)
            k2 = rhs(s + h / 2, y + h / 2 * k1 * dtau)
            k3 = rhs(s + h / 2, y + h / 2 * k2 * dtau)
            k4 = rhs(s + h, y + h * k3 * dtau)
            y = y + h * dtau / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            s += h
        A_.append(y[n:n + n * n].reshape(n, n))
        B_.append(y[n + n * n:n + n * n + n * mu].reshape(n, mu))
        C_.append(y[n + n * n + n * mu:n + n * n + 2 * n * mu].reshape(n, mu))
        S_.append(y[n + n * n + 2 * n * mu:n + n * n + 2 * n * mu + n])
        z_.append(y[n + n * n + 2 * n * mu + n:])
    return A_, B_, C_, S_, z_


def integrate_nonlinear(model: Rocket6DoF, x0, U, sigma, substeps: int = 50):
    """Propagate the true nonlinear dynamics with FOH controls; returns states
    at the nodes (used to check dynamic feasibility of a converged solution)."""
    K = U.shape[1]
    dtau = 1.0 / (K - 1)
    X = np.zeros((x0.size, K))
    X[:, 0] = x0
    for k in range(K - 1):
        x = X[:, k].copy()
        h = 1.0 / substeps
        s = 0.0
        for _ in range(substeps):
            def F(s_, x_):
                return sigma * model.fx(x_, (1 - s_) * U[:, k] + s_ * U[:, k + 1])
            k1 = F(s, x)
            k2 = F(s + h / 2, x + h / 2 * dtau * k1)
            k3 = F(s + h / 2, x + h / 2 * dtau * k2)
            k4 = F(s + h, x + h * dtau * k3)
            x = x + h * dtau / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            s += h
        X[:, k + 1] = x
    return X


def initial_guess(p: LandingProblem, tf_guess: float):
    """Algorithm 1 of the paper: straight-line interpolation of m, r, v;
    identity quaternion; zero rates; thrust that cancels gravity."""
    K = p.K
    a = np.linspace(0.0, 1.0, K)
    X = np.zeros((14, K))
    X[0] = (1 - a) * p.m_wet + a * p.m_dry
    X[1:4] = np.outer(p.r0, 1 - a)
    X[4:7] = np.outer(p.v0, 1 - a) + np.outer(p.vf, a)
    X[7] = 1.0
    U = -X[0] * p.g[:, None]
    return X, U, float(tf_guess)


class SCvxSolver:
    """Each SCvx iteration builds one SOCP with numeric data and solves it.
    (Rebuilding is simpler and, for K = 50, cheaper in memory than CVXPY
    parameters, whose DPP compilation of 49 dense 14x14 products is large.)"""

    def __init__(self, p: LandingProblem, solver: str = "CLARABEL"):
        self.p = p
        self.model = Rocket6DoF(p)
        self.solver = solver

    def subproblem(self, Xh, Uh, sh, disc):
        p, K = self.p, self.p.K
        n, mu = 14, 3
        A_, B_, C_, S_, z_ = disc
        X = cp.Variable((n, K))
        U = cp.Variable((mu, K))
        sig = cp.Variable(nonneg=True)
        nu = cp.Variable((n, K - 1))
        D = cp.Variable(K, nonneg=True)
        Ds = cp.Variable(nonneg=True)
        tan_gs = np.tan(np.radians(p.gamma_gs_deg))
        c = [X[0, 0] == p.m_wet, X[1:4, 0] == p.r0, X[4:7, 0] == p.v0, X[11:14, 0] == p.w0,
             X[1:4, -1] == 0, X[4:7, -1] == p.vf, X[7:11, -1] == p.qf, X[11:14, -1] == 0,
             U[1:3, -1] == 0]
        # Dynamics, all intervals at once: x[k+1] = A x[k] + B u[k] + C u[k+1] + S sigma + z + nu
        Ab = np.stack(A_)  # (K-1, n, n)
        for k in range(K - 1):
            c.append(X[:, k + 1] == Ab[k] @ X[:, k] + B_[k] @ U[:, k] + C_[k] @ U[:, k + 1]
                     + S_[k] * sig + z_[k] + nu[:, k])
        Bg = Uh / np.linalg.norm(Uh, axis=0)
        c += [X[0, :] >= p.m_dry,
              tan_gs * cp.norm(X[2:4, :], axis=0) <= X[1, :],
              cp.norm(X[9:11, :], axis=0) <= np.sqrt((1 - np.cos(np.radians(p.theta_max_deg))) / 2),
              cp.norm(X[11:14, :], axis=0) <= np.radians(p.omega_max_deg),
              np.cos(np.radians(p.delta_max_deg)) * cp.norm(U, axis=0) <= U[0, :],
              cp.norm(U, axis=0) <= p.T_max,
              cp.sum(cp.multiply(Bg, U), axis=0) >= p.T_min,
              cp.sum(cp.square(X - Xh), axis=0) + cp.sum(cp.square(U - Uh), axis=0) <= D,
              cp.abs(sig - sh) <= Ds]
        cost = sig + p.w_nu * cp.norm1(nu) + p.w_delta * cp.norm(D) + p.w_delta_sigma * Ds
        prob = cp.Problem(cp.Minimize(cost), c)
        return prob, X, U, sig, nu, D

    def solve(self, tf_guess: float, verbose: bool = False, init=None):
        p = self.p
        X, U, sigma = initial_guess(p, tf_guess) if init is None else init
        history = []
        d2 = nu1 = np.inf
        for it in range(1, p.max_iter + 1):
            t0 = time.perf_counter()
            disc = discretize(self.model, X, U, sigma)
            t_disc = time.perf_counter() - t0
            prob, Xv, Uv, sv, nuv, Dv = self.subproblem(X, U, sigma, disc)
            t0 = time.perf_counter()
            prob.solve(solver=self.solver)
            t_solve = time.perf_counter() - t0
            if prob.status not in ("optimal", "optimal_inaccurate"):
                raise RuntimeError(f"iteration {it}: {prob.status}")
            X, U, sigma = Xv.value.copy(), Uv.value.copy(), float(sv.value)
            nu1 = float(np.abs(nuv.value).sum())
            d2 = float(np.linalg.norm(Dv.value))
            history.append(dict(iter=it, tf=sigma, nu=nu1, delta=d2, t_disc=t_disc,
                                t_total=t_solve, solver_time=prob.solver_stats.solve_time))
            if verbose:
                print(f"it {it:2d}  tf={sigma:.4f}  |nu|_1={nu1:.2e}  |Delta|_2={d2:.2e}  "
                      f"disc {t_disc:.2f}s  solve {t_solve:.2f}s", flush=True)
            if d2 <= p.delta_tol and nu1 <= p.nu_tol:
                break
        return dict(X=X, U=U, tf=sigma, history=history,
                    converged=bool(d2 <= p.delta_tol and nu1 <= p.nu_tol))
