"""Guidance law S: 6-DoF successive convexification with the Chapter 17 catch envelope (Chapter 18).

Model (simulation frame Up-East-North, body x = booster axis), as Szmuk and Acikmese (2018)
with the catch-specific changes listed below:
  state  x = [m, r (3), v (3), q_{B/I} (4), omega_B (3)]          (14)
  input  u = [T_B (3), M_roll]                                    (4)
    m'     = -|T_B| / (Isp g0)
    r'     = v
    v'     = C(q) T_B / m + g + d            d: disturbance estimate of the tracker's observer
    q'     = 0.5 Omega(omega) q
    omega' = J^-1 ( r_T x T_B + [M_roll, 0, 0] - omega x J omega )
  T_B is the total thrust of the three centre engines, acting at the gimbal plane r_T = (-l, 0, 0);
  M_roll is the roll torque the three engines can make by differential gimbal.

Catch-specific changes:
  * fixed final time T_arr (the arm-closing window is fixed by the pre-registered trigger);
  * the terminal state must satisfy the convex catch envelope (capture.envelope.convex_constraints,
    nominal geometry), written on the pin point: this is where attitude, rate and roll enter;
  * re-planned from the estimated state every replan_dt seconds (model-predictive use), warm-started
    from the previous plan; a few SCvx iterations per replan.

Discretisation: zero-order-hold input, exact for the linearisation (state transition matrix
integrated with RK4 along the previous iterate). Jacobians by forward finite differences.
Each convex subproblem has virtual control (L1 penalty) and a quadratic trust-region penalty;
it is built once with CVXPY parameters (DPP) and cached across flights.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import cvxpy as cp
import numpy as np

from capture.envelope import G as G_ENV, Geometry, convex_constraints
from nav.ins_gnss import attitude_from_thrust
from sim.constants import G0
from simulator.campaign import G_I, Est, Guidance, TrackGains


@dataclass
class SCvxParams:
    h_aim: float = 1.8
    v_aim: float = 0.2
    T_arr: float = 23.0
    K: int = 12                     # nodes
    replan_dt: float = 2.0
    freeze: float = 3.0
    beta: float = 0.0               # dev-seed default; replan start = planned state + beta (estimate - planned state)
    iters: int = 3                  # SCvx iterations per replan (first plan: iters_first)
    iters_first: int = 8
    tilt_max_deg: float = 10.0
    rate_max_deg: float = 4.0
    gimbal_plan_deg: float = 1.0    # planned thrust stays within this angle of the body axis: the common
                                    # inner loop points the axis along the thrust command and uses the
                                    # gimbal only to steer attitude, so planned side force must be small
    w_term: float = 1.0             # terminal aim penalty on position (m) and velocity (per 0.5 m/s)
    w_att: float = 1.0              # terminal attitude/rate penalty, normalised by the envelope limits
    w_fuel: float = 1.0
    w_run: float = 1.0              # running cost on tilt, angular rate and side force (smooth plans)
    w_nu: float = 1e4
    w_tr: float = 1.0
    soft_state: bool = False        # Chapter 19 exploratory fix: tilt and rate limits become soft (L1 slack,
                                    # weight w_soft), so a start state already beyond them stays feasible.
                                    # False = the pre-registered campaign version.
    w_soft: float = 1e3
    track: TrackGains = field(default_factory=TrackGains)


# scaling: x = SX * xs, u = SU * us
SX = np.array([1e5, 100, 100, 100, 10, 10, 10, 1, 1, 1, 1, 0.1, 0.1, 0.1])
SU = np.array([1e6, 1e6, 1e6, 1e6])


def f_batch(X, U, J, Jinv, l_gim, isp, acc):
    """Vectorised dynamics. X (n, 14), U (n, 4), acc = g + d (3,). Returns (n, 14)."""
    m = X[:, 0]
    q = X[:, 7:11]
    w = X[:, 11:14]
    T = U[:, 0:3]
    q0, q1, q2, q3 = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    # C(q) T
    Tx, Ty, Tz = T[:, 0], T[:, 1], T[:, 2]
    a0 = (1 - 2 * (q2**2 + q3**2)) * Tx + 2 * (q1 * q2 - q0 * q3) * Ty + 2 * (q1 * q3 + q0 * q2) * Tz
    a1 = 2 * (q1 * q2 + q0 * q3) * Tx + (1 - 2 * (q1**2 + q3**2)) * Ty + 2 * (q2 * q3 - q0 * q1) * Tz
    a2 = 2 * (q1 * q3 - q0 * q2) * Tx + 2 * (q2 * q3 + q0 * q1) * Ty + (1 - 2 * (q1**2 + q2**2)) * Tz
    dX = np.empty_like(X)
    dX[:, 0] = -np.sqrt(Tx**2 + Ty**2 + Tz**2) / (isp * G0)
    dX[:, 1:4] = X[:, 4:7]
    dX[:, 4] = a0 / m + acc[0]
    dX[:, 5] = a1 / m + acc[1]
    dX[:, 6] = a2 / m + acc[2]
    wx, wy, wz = w[:, 0], w[:, 1], w[:, 2]
    dX[:, 7] = 0.5 * (-wx * q1 - wy * q2 - wz * q3)
    dX[:, 8] = 0.5 * (wx * q0 + wz * q2 - wy * q3)
    dX[:, 9] = 0.5 * (wy * q0 - wz * q1 + wx * q3)
    dX[:, 10] = 0.5 * (wz * q0 + wy * q1 - wx * q2)
    # torque: r_T x T with r_T = (-l, 0, 0)  ->  (0, l Tz, -l Ty); plus roll torque
    Mx = U[:, 3]
    My = l_gim * Tz
    Mz = -l_gim * Ty
    Jw = w * np.diag(J)
    gyro = np.c_[wy * Jw[:, 2] - wz * Jw[:, 1], wz * Jw[:, 0] - wx * Jw[:, 2], wx * Jw[:, 1] - wy * Jw[:, 0]]
    dX[:, 11:14] = (np.c_[Mx, My, Mz] - gyro) / np.diag(J)
    return dX


def jac_batch(X, U, args):
    """Forward-difference Jacobians A (n, 14, 14), B (n, 14, 4)."""
    n = X.shape[0]
    f0 = f_batch(X, U, *args)
    A = np.empty((n, 14, 14))
    B = np.empty((n, 14, 4))
    for i in range(14):
        h = 1e-7 * SX[i]
        Xp = X.copy(); Xp[:, i] += h
        A[:, :, i] = (f_batch(Xp, U, *args) - f0) / h
    for i in range(4):
        h = 1e-7 * SU[i]
        Up = U.copy(); Up[:, i] += h
        B[:, :, i] = (f_batch(X, Up, *args) - f0) / h
    return f0, A, B


def discretize(X, U, dt, args, ns=3):
    """ZOH discretisation along (X, U): x_{k+1} ~ Phi x_k + Gam u_k + z (exact for the linearisation).
    Returns Phi (K-1,14,14), Gam (K-1,14,4), z (K-1,14), and the nonlinear one-step propagation."""
    Km = X.shape[0] - 1
    x = X[:-1].copy()
    u = U[:-1]
    Phi = np.repeat(np.eye(14)[None], Km, axis=0)
    Gam = np.zeros((Km, 14, 4))
    h = dt / ns

    def rhs(x, Phi, Gam):
        f, A, B = jac_batch(x, u, args)
        return f, A @ Phi, A @ Gam + B

    for _ in range(ns):
        k1 = rhs(x, Phi, Gam)
        k2 = rhs(x + 0.5 * h * k1[0], Phi + 0.5 * h * k1[1], Gam + 0.5 * h * k1[2])
        k3 = rhs(x + 0.5 * h * k2[0], Phi + 0.5 * h * k2[1], Gam + 0.5 * h * k2[2])
        k4 = rhs(x + h * k3[0], Phi + h * k3[1], Gam + h * k3[2])
        x = x + h / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        Phi = Phi + h / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        Gam = Gam + h / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
    z = x - np.einsum("kij,kj->ki", Phi, X[:-1]) - np.einsum("kij,kj->ki", Gam, u)
    return Phi, Gam, z, x


_CACHE: dict = {}


def build_problem(prm: SCvxParams, geom: Geometry, ctx: dict):
    key = (prm.K, prm.tilt_max_deg, prm.rate_max_deg, prm.w_term, prm.w_fuel, prm.w_nu, prm.w_tr,
           prm.h_aim, prm.v_aim, prm.w_att, prm.gimbal_plan_deg, prm.w_run, prm.soft_state, prm.w_soft, geom, ctx["T_engine"], ctx["thr_min"], ctx["gimbal_max"])
    if key in _CACHE:
        return _CACHE[key]
    K = prm.K
    Xs = cp.Variable((K, 14)); Us = cp.Variable((K, 4)); nu = cp.Variable((K - 1, 14))
    A = [cp.Parameter((14, 14)) for _ in range(K - 1)]
    B = [cp.Parameter((14, 4)) for _ in range(K - 1)]
    z = cp.Parameter((K - 1, 14))
    x0 = cp.Parameter(14)
    Xb = cp.Parameter((K, 14)); Ub = cp.Parameter((K, 4))
    nT = cp.Parameter((K, 3))                  # unit vectors of the previous thrust (min-thrust linearisation)
    X = cp.multiply(Xs, np.tile(SX, (K, 1)))
    U = cp.multiply(Us, np.tile(SU, (K, 1)))
    Tmax = 3 * ctx["T_engine"]
    Tmin = ctx["thr_min"] * Tmax
    tan_g = np.tan(np.radians(prm.gimbal_plan_deg))
    C = [Xs[0] == x0]
    for k in range(K - 1):
        C += [Xs[k + 1] == A[k] @ Xs[k] + B[k] @ Us[k] + z[k] + nu[k]]
    s_tilt = np.sqrt((1 - np.cos(np.radians(prm.tilt_max_deg))) / 2)
    Mroll = 0.2 * Tmax                         # N m, roll-torque bound [A]
    su = SU[0]
    r_lim = np.radians(prm.rate_max_deg) / SX[11]
    if prm.soft_state:
        sl_t = cp.Variable(K, nonneg=True); sl_r = cp.Variable(K, nonneg=True)
    for k in range(K):
        Ts = Us[k, 0:3]                      # thrust in MN (scaled), all thrust constraints scaled
        C += [cp.norm(Ts) <= Tmax / su, nT[k] @ Ts >= Tmin / su, cp.norm(Ts[1:3]) <= tan_g * Ts[0],
              cp.abs(Us[k, 3]) <= Mroll / SU[3]]
        if prm.soft_state:
            C += [cp.norm(Xs[k, 9:11]) <= s_tilt + sl_t[k], cp.norm(Xs[k, 11:14]) <= r_lim + sl_r[k]]
        else:
            C += [cp.norm(Xs[k, 9:11]) <= s_tilt, cp.norm(Xs[k, 11:14]) <= r_lim]
    # terminal catch envelope (tower frame: x = East, y = North, z = Up; pins along body z)
    xf = X[K - 1]
    p_t = cp.hstack([xf[2], xf[3], xf[1] - geom.l_pin])
    v_t = cp.hstack([xf[5], xf[6], xf[4]])
    th = cp.hstack([2 * xf[9], 2 * xf[10]])
    phi = 2 * xf[8]
    w_t = cp.hstack([xf[12], xf[13], xf[11]])
    C += convex_constraints(geom, p_t, v_t, th, phi, w_t)
    aim = np.array([prm.h_aim, 0.0, 0.0])
    aim_v = np.array([-prm.v_aim, 0.0, 0.0])
    # running cost: without it the plan's sideways path is nearly free (fuel hardly depends on it),
    # so successive plans wander and the receding-horizon loop drifts (Chapter 18, Section 18.4)
    run = (cp.sum_squares(Xs[:, 9:11]) / s_tilt**2 + cp.sum_squares(Xs[:, 11:14]) * (SX[11] / np.radians(prm.rate_max_deg)) ** 2
           + cp.sum_squares(Us[:, 1:3]) / (tan_g * Tmin / su) ** 2) / K
    cost = (-prm.w_fuel * Xs[K - 1, 0] + prm.w_run * run
            + prm.w_nu * cp.sum(cp.abs(nu))
            + prm.w_tr * (cp.sum_squares(Xs - Xb) + cp.sum_squares(Us - Ub))
            + (prm.w_soft * (cp.sum(sl_t) / s_tilt + cp.sum(sl_r) / r_lim) if prm.soft_state else 0)
            + prm.w_term * (cp.sum_squares((xf[1:4] - aim) / 1.0) + cp.sum_squares((xf[4:7] - aim_v) / 0.5))
            + prm.w_att * (cp.sum_squares(th) / geom.tilt_tower**2 + cp.square(phi) / geom.roll_max**2
                           + cp.sum_squares(w_t[:2]) * (geom.t_c / geom.tilt_tower) ** 2
                           + cp.square(w_t[2]) * (geom.t_c / geom.roll_max) ** 2))
    prob = cp.Problem(cp.Minimize(cost), C)
    assert prob.is_dcp(dpp=True)
    out = dict(prob=prob, Xs=Xs, Us=Us, nu=nu, A=A, B=B, z=z, x0=x0, Xb=Xb, Ub=Ub, nT=nT)
    _CACHE[key] = out
    return out


class SCvx6(Guidance):
    name = "S"

    def __init__(self, prm: SCvxParams = SCvxParams(), geom: Geometry = Geometry()):
        super().__init__(prm.track)
        self.prm, self.geom = prm, geom
        self.aim_p = np.array([prm.h_aim, 0.0, 0.0])
        self.aim_v = np.array([-prm.v_aim, 0.0, 0.0])
        self.nu_last = np.nan

    # ---- planning ------------------------------------------------------------------
    def _guess(self, est: Est, t0: float):
        K = self.prm.K
        H = self.prm.T_arr - t0
        s = np.linspace(0, 1, K)[:, None]
        # cubic Hermite from (p, v) to (aim_p, aim_v)
        h00, h10, h01, h11 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s, -2 * s**3 + 3 * s**2, s**3 - s**2
        p = h00 * est.p + h10 * H * est.v + h01 * self.aim_p + h11 * H * self.aim_v
        dh00, dh10, dh01, dh11 = 6 * s**2 - 6 * s, 3 * s**2 - 4 * s + 1, -6 * s**2 + 6 * s, 3 * s**2 - 2 * s
        v = (dh00 * est.p + dh01 * self.aim_p) / H + dh10 * est.v + dh11 * self.aim_v
        a = np.gradient(v, H / (K - 1), axis=0)
        X = np.zeros((K, 14)); U = np.zeros((K, 4))
        X[:, 0] = est.m
        X[:, 1:4] = p; X[:, 4:7] = v
        for k in range(K):
            f = a[k] - G_I - est.d
            X[k, 7:11] = attitude_from_thrust(f)
            U[k, 0] = est.m * np.linalg.norm(f)
        X[0, 7:11] = est.q; X[0, 11:14] = est.w
        return X, U

    def _shift(self, t0: float):
        """Previous plan sampled on the new time grid (linear interpolation of states/inputs)."""
        P = self.plan
        K = self.prm.K
        tn = t0 + np.linspace(0, self.prm.T_arr - t0, K)
        X = np.array([np.interp(tn, P["t"], P["X"][:, i]) for i in range(14)]).T
        U = np.array([np.interp(tn, P["t"], P["U"][:, i]) for i in range(4)]).T
        X[:, 7:11] /= np.linalg.norm(X[:, 7:11], axis=1, keepdims=True)
        return X, U

    def _solve(self, est: Est, t0: float, X, U, iters: int):
        prm, ctx = self.prm, self.ctx
        K = prm.K
        dt = (prm.T_arr - t0) / (K - 1)
        acc = G_I + est.d
        args = (ctx["J"], np.linalg.inv(ctx["J"]), ctx["l_gimbal"], ctx["isp"], acc)
        P = build_problem(prm, self.geom, ctx)
        xinit = np.r_[est.m, est.p, est.v, est.q, est.w]
        if self.plan is not None:           # blend with the planned state at t0
            xr = np.array([np.interp(t0, self.plan["t"], self.plan["X"][:, i]) for i in range(14)])
            xinit[1:] = xr[1:] + prm.beta * (xinit[1:] - xr[1:])
            xinit[7:11] /= np.linalg.norm(xinit[7:11])
        X = X.copy(); X[0] = xinit
        tic = time.perf_counter()
        ok_any = False
        for _ in range(iters):
            Phi, Gam, z, _xp = discretize(X, U, dt, args)
            # scaled matrices
            for k in range(K - 1):
                P["A"][k].value = Phi[k] * SX[None, :] / SX[:, None]
                P["B"][k].value = Gam[k] * SU[None, :] / SX[:, None]
            P["z"].value = z / SX[None, :]
            P["x0"].value = xinit / SX
            P["Xb"].value = X / SX[None, :]
            P["Ub"].value = U / SU[None, :]
            nT = U[:, 0:3] / np.maximum(np.linalg.norm(U[:, 0:3], axis=1, keepdims=True), 1.0)
            P["nT"].value = nT
            try:
                P["prob"].solve(solver=cp.CLARABEL)
                ok = P["prob"].status in ("optimal", "optimal_inaccurate")
            except cp.error.SolverError:
                ok = False
            if not ok:
                break
            ok_any = True
            X = P["Xs"].value * SX[None, :]
            U = P["Us"].value * SU[None, :]
            self.nu_last = float(np.abs(P["nu"].value).sum())
        self.solve_times.append(time.perf_counter() - tic)
        self.n_solves += 1
        if not ok_any:
            self.n_fail += 1
            return False
        tn = t0 + dt * np.arange(K)
        acc_k = np.array([self._acc(X[k], U[k], acc) for k in range(K)])
        self.plan = dict(t=tn, X=X, U=U, a=acc_k, dt=dt)
        return True

    @staticmethod
    def _acc(x, u, acc):
        from sim.quaternion import rotation_matrix
        return rotation_matrix(x[7:11]) @ u[:3] / x[0] + acc

    def start(self, ctx, est: Est):
        super().start(ctx, est)
        self.plan = None
        X, U = self._guess(est, 0.0)
        if not self._solve(est, 0.0, X, U, self.prm.iters_first):
            # straight-line fallback; counted as a failure
            acc = np.zeros((self.prm.K, 3))
            self.plan = dict(t=np.linspace(0, self.prm.T_arr, self.prm.K), X=X, U=U, a=acc,
                             dt=self.prm.T_arr / (self.prm.K - 1))
        self.next_plan = self.prm.replan_dt

    def update(self, est: Est):
        prm = self.prm
        if est.t >= self.next_plan and est.t < prm.T_arr - prm.freeze:
            X, U = self._shift(est.t)
            self._solve(est, est.t, X, U, prm.iters)
            self.next_plan = est.t + prm.replan_dt

    def _seg(self, t):
        P = self.plan
        tl = t - P["t"][0]
        k = min(int(tl / P["dt"]), len(P["t"]) - 2)
        return P, k, tl - k * P["dt"]

    def ref(self, t):
        P = self.plan
        if t >= P["t"][-1]:
            tf = t - P["t"][-1]
            return P["X"][-1, 1:4] + self.aim_v * tf, self.aim_v.copy(), np.zeros(3)
        P, k, tau = self._seg(t)
        a = P["a"][k]
        x = P["X"][k]
        return x[1:4] + x[4:7] * tau + 0.5 * a * tau * tau, x[4:7] + a * tau, a

    def att_ref(self, t):
        q = self.att_ff(t, None)
        from sim.quaternion import rotation_matrix
        P = self.plan
        if t >= P["t"][-1]:
            u = P["U"][-1, :3]
        else:
            _, k, _ = self._seg(t)
            u = P["U"][k, :3]
        f = rotation_matrix(q) @ u
        return q, f / np.linalg.norm(f)

    def att_ff(self, t, d_hat):
        P = self.plan
        if t >= P["t"][-1]:
            return P["X"][-1, 7:11] / np.linalg.norm(P["X"][-1, 7:11])
        P, k, tau = self._seg(t)
        s = tau / P["dt"]
        q = (1 - s) * P["X"][k, 7:11] + s * P["X"][k + 1, 7:11]
        return q / np.linalg.norm(q)
