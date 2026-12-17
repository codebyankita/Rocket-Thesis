"""Guidance law B: 3-DoF convex MPC with a terminal position-and-velocity box (Chapter 18).

The design of prior open-source tower-catch work (DionisMuzenitov, starship-catch-sim, ADR-007;
Aidenn8, booster-catch-guidance): a point-mass, lossless-convexification (LCvx) problem,
re-solved from the estimated state, with the catch envelope written as a box on the centre of
mass. Box values (pre-registration Section 1): the one-at-a-time limits of Chapter 17,
x (East) 1.60 m, y (North) 2.00 m, descent 0.93 m/s, sideways 0.53 / 0.67 m/s; the vertical
position box is the Chapter 17 height window at the aim descent speed.

Problem solved at each replan (horizon H = T_arr - t, N intervals of dt = H/N):
  minimise   sum_k Gamma_k dt  +  w_term (|p_N - p_aim|^2 + |v_N - v_aim|^2)  +  w_slack sum(s)
             + w_run mean_k |u_k,side|^2   (without it the sideways path is almost free and plans wander)
  s.t.       p_{k+1} = p_k + v_k dt + (u_k + g + d) dt^2/2,  v_{k+1} = v_k + (u_k + g + d) dt
             |u_k| <= Gamma_k,  Tmin/m <= Gamma_k <= Tmax/m,  u_k,Up >= cos(tilt_max) Gamma_k
             terminal box on p_N, v_N, softened by slack s >= 0 so the problem is always feasible
u is thrust acceleration; d is the disturbance-acceleration estimate (held constant over the
horizon); m is the current mass estimate. Gamma relaxes the non-convex lower thrust bound
(Acikmese and Ploen 2007). The problem is built once with CVXPY parameters (DPP), so each
replan only updates numbers.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import cvxpy as cp
import numpy as np

from capture.envelope import Geometry
from simulator.campaign import G_I, Est, Guidance, TrackGains


@dataclass
class MPC3Params:
    h_aim: float = 1.8
    v_aim: float = 0.2
    T_arr: float = 23.0
    N: int = 20
    replan_dt: float = 1.0
    freeze: float = 8.0         # dev-seed default
    beta: float = 1.0           # replan start = reference + beta (estimate - reference)
    tilt_max_deg: float = 10.0
    w_term: float = 1.0
    w_slack: float = 1e3
    w_run: float = 1.0          # running cost on sideways acceleration (per (1 m/s^2)^2, averaged)
    track: TrackGains = field(default_factory=TrackGains)


class BoxMPC(Guidance):
    name = "B"

    def __init__(self, prm: MPC3Params = MPC3Params(), geom: Geometry = Geometry()):
        super().__init__(prm.track)
        self.prm, self.geom = prm, geom
        self.aim_p = np.array([prm.h_aim, 0.0, 0.0])
        self.aim_v = np.array([-prm.v_aim, 0.0, 0.0])
        self._build()

    def _build(self):
        prm, g = self.prm, self.geom
        N = prm.N
        self.P0 = cp.Parameter(3); self.V0 = cp.Parameter(3)
        self.acc = cp.Parameter(3)                 # g + d
        self.acc_dt = cp.Parameter(3); self.acc_dt2 = cp.Parameter(3)   # (g + d) dt, (g + d) dt^2/2 (DPP)
        self.dt = cp.Parameter(nonneg=True); self.dt2 = cp.Parameter(nonneg=True)
        self.umax = cp.Parameter(nonneg=True); self.umin = cp.Parameter(nonneg=True)
        p = cp.Variable((N + 1, 3)); v = cp.Variable((N + 1, 3)); u = cp.Variable((N, 3)); G = cp.Variable(N)
        s = cp.Variable(9, nonneg=True)
        C = [p[0] == self.P0, v[0] == self.V0]
        for k in range(N):
            C += [p[k + 1] == p[k] + self.dt * v[k] + self.dt2 * u[k] + self.acc_dt2,
                  v[k + 1] == v[k] + self.dt * u[k] + self.acc_dt,
                  cp.norm(u[k]) <= G[k]]
        cth = np.cos(np.radians(prm.tilt_max_deg))
        C += [G <= self.umax, G >= self.umin, u[:, 0] >= cth * G]
        # terminal box (UEN: index 1 = East = tower x, 2 = North = tower y, 0 = Up)
        lo_h = g.h_start_min(prm.v_aim)
        hi_h = g.h_start_max(prm.v_aim)
        X, Y = g.X_rail, g.Y_gap
        vx, vy = g.X_rail / g.t_c, min(g.v_side, g.Y_gap / g.t_c)
        C += [cp.abs(p[N, 1]) <= X + s[0], cp.abs(p[N, 2]) <= Y + s[1],
              p[N, 0] >= lo_h - s[2], p[N, 0] <= hi_h + s[3],
              cp.abs(v[N, 1]) <= vx + s[4], cp.abs(v[N, 2]) <= vy + s[5],
              v[N, 0] >= -g.v_down - s[6], v[N, 0] <= s[7]]
        obj = (self.dt * cp.sum(G) + prm.w_term * (cp.sum_squares(p[N] - self.aim_p) + cp.sum_squares(v[N] - self.aim_v))
               + prm.w_slack * cp.sum(s) + prm.w_run * cp.sum_squares(u[:, 1:3]) / N)
        self.prob = cp.Problem(cp.Minimize(obj), C)
        assert self.prob.is_dcp(dpp=True)
        self.vars = (p, v, u)

    def _solve(self, est: Est, t0: float):
        prm, ctx = self.prm, self.ctx
        H = prm.T_arr - t0
        dt = H / prm.N
        if self.plan is not None:
            p_r, v_r, _ = self.ref(t0)
            b = prm.beta
            self.P0.value = p_r + b * (est.p - p_r); self.V0.value = v_r + b * (est.v - v_r)
        else:
            self.P0.value = est.p; self.V0.value = est.v
        self.acc.value = G_I + est.d
        self.dt.value = dt; self.dt2.value = 0.5 * dt * dt
        self.acc_dt.value = self.acc.value * dt; self.acc_dt2.value = self.acc.value * 0.5 * dt * dt
        Tmax = ctx["n_eng"] * ctx["T_engine"]
        self.umax.value = Tmax / est.m
        self.umin.value = ctx["thr_min"] * Tmax / est.m
        t = time.perf_counter()
        try:
            self.prob.solve(solver=cp.CLARABEL)
            ok = self.prob.status in ("optimal", "optimal_inaccurate")
        except cp.error.SolverError:
            ok = False
        self.solve_times.append(time.perf_counter() - t)
        self.n_solves += 1
        if not ok:
            self.n_fail += 1
            return False
        p, v, u = (x.value for x in self.vars)
        self.plan = dict(t0=t0, dt=dt, p=p.copy(), v=v.copy(), a=u + (G_I + est.d))
        return True

    def start(self, ctx, est: Est):
        super().start(ctx, est)
        self.plan = None
        if not self._solve(est, 0.0):
            # fall back to a straight-line plan (never seen in tuning; counted as a failure)
            self.plan = dict(t0=0.0, dt=self.prm.T_arr, p=np.vstack([est.p, self.aim_p]),
                             v=np.vstack([est.v, self.aim_v]), a=np.zeros((1, 3)))
        self.next_plan = self.prm.replan_dt

    def update(self, est: Est):
        prm = self.prm
        if est.t >= self.next_plan and est.t < prm.T_arr - prm.freeze:
            self._solve(est, est.t)          # keep the previous plan if this solve fails
            self.next_plan = est.t + prm.replan_dt

    def ref(self, t):
        P = self.plan
        tl = t - P["t0"]
        n = len(P["a"])
        if tl >= n * P["dt"]:
            tf = t - (P["t0"] + n * P["dt"])
            return P["p"][-1] + self.aim_v * tf, self.aim_v.copy(), np.zeros(3)
        k = min(int(tl / P["dt"]), n - 1)
        tau = tl - k * P["dt"]
        a = P["a"][k]
        return P["p"][k] + P["v"][k] * tau + 0.5 * a * tau * tau, P["v"][k] + a * tau, a
