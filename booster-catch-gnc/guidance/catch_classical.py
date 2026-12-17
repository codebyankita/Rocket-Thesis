"""Guidance law C: tuned classical baseline (Chapter 18).

A quintic-polynomial reference from the current *estimated* state to the aim state, re-planned
every `replan_dt` seconds (replanning), tracked by the Chapter 16 translation loop with its
disturbance observer (wind estimation). The observer's estimate also enters each new plan as a
known acceleration, so the plan and the tracker agree.

Aim state (all guidance laws use the same convention, simulation frame Up-East-North): centre of
mass at (h_aim, 0, 0), i.e. pins h_aim above the rails when upright, descending at v_aim, reached
at time T_arr. After T_arr the reference keeps descending at v_aim, so the pins pass slowly
through the vertical window of Chapter 17 while the arm-closing trigger looks for a catch state.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from nav.ins_gnss import quintic
from simulator.campaign import G_I, Est, Guidance, TrackGains


@dataclass
class ClassicalParams:
    h_aim: float = 1.8           # m, pin height above rails at T_arr
    v_aim: float = 0.2           # m/s, descent speed at and after T_arr
    T_arr: float = 23.0          # s, arrival time (reference catch time T = 25 s)
    replan_dt: float = 1.0       # s
    freeze: float = 8.0          # s, no replanning in the last `freeze` seconds before T_arr (dev-seed default)
    beta: float = 1.0            # replan start = reference + beta (estimate - reference); 1 = from the estimate
    track: TrackGains = field(default_factory=TrackGains)


class Poly:
    """Quintic segment from t0 to t1, then constant-velocity descent."""

    def __init__(self, t0, p0, v0, a0, t1, p1, v1):
        self.t0, self.t1 = t0, t1
        self.c = quintic(p0, v0, a0, p1, v1, np.zeros(3), max(t1 - t0, 0.5))
        self.p1, self.v1 = p1, v1

    def __call__(self, t):
        if t >= self.t1:
            return self.p1 + self.v1 * (t - self.t1), self.v1.copy(), np.zeros(3)
        s = t - self.t0
        c = self.c
        p = c[0] + s * (c[1] + s * (c[2] + s * (c[3] + s * (c[4] + s * c[5]))))
        v = c[1] + s * (2 * c[2] + s * (3 * c[3] + s * (4 * c[4] + s * 5 * c[5])))
        a = 2 * c[2] + s * (6 * c[3] + s * (12 * c[4] + s * 20 * c[5]))
        return p, v, a


class ClassicalGuidance(Guidance):
    name = "C"

    def __init__(self, prm: ClassicalParams = ClassicalParams()):
        super().__init__(prm.track)
        self.prm = prm
        self.target_p = np.array([prm.h_aim, 0.0, 0.0])
        self.target_v = np.array([-prm.v_aim, 0.0, 0.0])

    def start(self, ctx, est: Est):
        super().start(ctx, est)
        a0 = np.array(ctx["cfg"].a0)
        self.seg = Poly(0.0, est.p, est.v, a0, self.prm.T_arr, self.target_p, self.target_v)
        self.next_plan = self.prm.replan_dt

    def update(self, est: Est):
        prm = self.prm
        if est.t >= self.next_plan and est.t < prm.T_arr - prm.freeze:
            p_r, v_r, a_now = self.seg(est.t)
            b = prm.beta
            self.seg = Poly(est.t, p_r + b * (est.p - p_r), v_r + b * (est.v - v_r), a_now, prm.T_arr,
                            self.target_p, self.target_v)
            self.next_plan = est.t + prm.replan_dt
            self.n_solves += 1

    def ref(self, t):
        return self.seg(t)
