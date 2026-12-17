"""Thrust allocation across many gimballed engines (Chapter 14, Section 14.5).

Body axes: x along the booster (up, towards the nose), y and z across.
Engine i sits at r_i = (-l, y_i, z_i) from the CoM and produces
F_i = (u_i, v_i, w_i): axial thrust u_i and side forces v_i, w_i from gimbal.

Small-angle limits (linear, so the allocation is a convex QP):
    0 or  u_min <= u_i <= u_max          throttle range, engine on
    |v_i| <= u_i tan(delta_max),  |w_i| <= u_i tan(delta_max)   gimbal limit (box)
The total wrench [F; M] = B [u; v; w] is linear in the engine forces.
"""
from __future__ import annotations

import cvxpy as cp
import numpy as np


def inner13(r_center=1.4, r_ring=3.4):
    """Super Heavy inner 13: 3 centre engines + a ring of 10 (positions [A])."""
    a3 = np.radians([90, 210, 330])
    a10 = np.radians(np.arange(10) * 36.0)
    yz = np.vstack([np.c_[r_center * np.cos(a3), r_center * np.sin(a3)],
                    np.c_[r_ring * np.cos(a10), r_ring * np.sin(a10)]])
    return yz


def effectiveness(yz: np.ndarray, l: float) -> np.ndarray:
    """B (6 x 3n): wrench = B @ [u_1..u_n, v_1..v_n, w_1..w_n]."""
    n = len(yz)
    Bm = np.zeros((6, 3 * n))
    for i, (y, z) in enumerate(yz):
        r = np.array([-l, y, z])
        for j, e in enumerate(np.eye(3)):          # unit force along x, y, z
            col = j * n + i
            Bm[0:3, col] = e
            Bm[3:6, col] = np.cross(r, e)
    return Bm


def allocate_qp(Bm, d, u_min, u_max, tan_d, on, W=None, eps=1e-6, l_ref=25.0):
    """Weighted least-squares wrench error with all limits enforced (QP).
    Variables are scaled by u_max (forces) and the wrench by u_max and u_max*l_ref
    (moments), so the solver sees numbers near one."""
    n = Bm.shape[1] // 3
    W = np.eye(6) if W is None else W
    S = np.diag([u_max] * 3 + [u_max * l_ref] * 3)
    Bs = np.linalg.solve(S, Bm) * u_max            # scaled effectiveness
    ds = np.linalg.solve(S, d)
    x = cp.Variable(3 * n)
    u, v, w = x[:n], x[n:2 * n], x[2 * n:]
    on = np.asarray(on, float)
    cons = [u >= (u_min / u_max) * on, u <= on, cp.abs(v) <= tan_d * u, cp.abs(w) <= tan_d * u]
    obj = cp.sum_squares(W @ (Bs @ x - ds)) + eps * cp.sum_squares(x)
    cp.Problem(cp.Minimize(obj), cons).solve(solver="CLARABEL")
    return x.value * u_max


def allocate_pinv_clip(Bm, d, u_min, u_max, tan_d, on, W=None, l_ref=25.0):
    """Weighted minimum-norm solution, then clip each engine to its limits (common simple method)."""
    n = Bm.shape[1] // 3
    W = np.eye(6) if W is None else W
    S = np.diag([u_max] * 3 + [u_max * l_ref] * 3)
    on = np.asarray(on, bool)
    keep = np.r_[on, on, on]
    x = np.zeros(3 * n)
    # The pseudo-inverse meets every demanded axis exactly, so weights cannot trade
    # axes; axes with a low weight (side forces) are therefore left free.
    rows = np.diag(W) >= 0.5
    Sinv = np.linalg.inv(S)[rows][:, rows]
    x[keep] = np.linalg.pinv(Sinv @ Bm[rows][:, keep]) @ (Sinv @ d[rows])
    u = np.clip(x[:n], u_min, u_max) * on
    v = np.clip(x[n:2 * n], -tan_d * u, tan_d * u)
    w = np.clip(x[2 * n:], -tan_d * u, tan_d * u)
    return np.r_[u, v, w]


# Attitude-first weighting: side forces matter 20 times less than axial force and moments [A]
W_ATT = np.diag([1.0, 0.05, 0.05, 1.0, 1.0, 1.0])
