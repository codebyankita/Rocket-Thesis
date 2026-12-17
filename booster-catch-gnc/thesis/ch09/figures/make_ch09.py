"""Chapter 9: control basics on one example, a booster hovering on its three centre engines.

Vertical motion only. States: height error h (m), vertical speed v (m/s), thrust acceleration
a_T (m/s^2, the engines' actual output). Input: commanded thrust acceleration u.
    h' = v,   v' = a_T - g + d,   a_T' = (u - a_T) / tau      (first-order throttle lag)
Thrust limits: three Raptor 3 engines, 40 to 100 % throttle [E], catch mass 320 t [A]:
    a_T in [3 * 0.4 * 2452 kN / m, 3 * 2452 kN / m] = [9.20, 22.99] m/s^2.
So the booster can push up hard but can barely push "down": with g = 9.81 the most it can
accelerate downward is 0.61 m/s^2. The example shows what PID, LQR and MPC do with that.
Run: python -m thesis.ch09.figures.make_ch09
"""
from __future__ import annotations

import json

import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import expm, solve_continuous_are, solve_discrete_are

from sim.constants import G0
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(9)
M, T_ENG, TAU = 320e3, 2452e3, 0.10
U_MIN, U_MAX = 3 * 0.4 * T_ENG / M, 3 * T_ENG / M
DT, T_END = 0.02, 20.0
H0, V0 = 15.0, -3.0            # start 15 m above the target, descending at 3 m/s [A]
D_STEP, T_D = -1.0, 12.0       # downward gust-like disturbance of 1 m/s^2 from t = 12 s [A]

A = np.array([[0, 1, 0], [0, 0, 1], [0, 0, -1 / TAU]])
B = np.array([[0], [0], [1 / TAU]])


def simulate(ctrl, sat=True):
    x = np.array([H0, V0, G0])
    n = int(T_END / DT)
    X, U = [], []
    for k in range(n):
        t = k * DT
        u = ctrl(t, x)
        if sat:
            u = float(np.clip(u, U_MIN, U_MAX))
        d = D_STEP if t >= T_D else 0.0
        # integrate with small RK4 steps, input held
        def f(x):
            return np.array([x[1], x[2] - G0 + d, (u - x[2]) / TAU])
        h = DT / 4
        for _ in range(4):
            k1 = f(x); k2 = f(x + h / 2 * k1); k3 = f(x + h / 2 * k2); k4 = f(x + h * k3)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        X.append(x.copy()); U.append(u)
    return np.arange(1, n + 1) * DT, np.array(X), np.array(U)


def pid(kp, kd, ki, aw=True):
    s = dict(i=0.0)

    def c(t, x):
        e = -x[0]
        u_raw = G0 + kp * e - kd * x[1] + ki * s["i"]
        u = np.clip(u_raw, U_MIN, U_MAX)
        if not aw or u == u_raw:          # conditional integration (anti-windup)
            s["i"] += e * DT
        return u_raw
    return c


def lqr_gain(Q, R):
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.solve(R, B.T @ P)


def lqr(K):
    s = dict(i=0.0)

    def c(t, x):
        return G0 - float((K @ np.array([x[0], x[1], x[2] - G0]))[0])
    return c


def mpc(N=50, dt=0.1, q=(1.0, 1.0), r=0.01):
    """Linear MPC on the discretised model with the true thrust limits, re-solved every 0.1 s."""
    Ad = expm(A * dt)
    # exact ZOH via augmented matrix exponential
    Mx = np.zeros((4, 4)); Mx[:3, :3] = A; Mx[:3, 3:] = B
    E = expm(Mx * dt); Ad, Bd = E[:3, :3], E[:3, 3:]
    Mg = np.zeros((4, 4)); Mg[:3, :3] = A; Mg[1, 3] = 1.0
    Eg = expm(Mg * dt); gd = Eg[:3, 3] * (-G0)
    x0 = cp.Parameter(3); dpar = cp.Parameter(3)
    X = cp.Variable((N + 1, 3)); Uv = cp.Variable(N)
    cons = [X[0] == x0]
    for k in range(N):
        cons += [X[k + 1] == Ad @ X[k] + Bd[:, 0] * Uv[k] + gd + dpar, Uv[k] >= U_MIN, Uv[k] <= U_MAX]
    cost = q[0] * cp.sum_squares(X[1:, 0]) + q[1] * cp.sum_squares(X[1:, 1]) + r * cp.sum_squares(Uv - G0)
    prob = cp.Problem(cp.Minimize(cost), cons)
    s = dict(next=0.0, u=G0, last=None, d=np.zeros(3))
    times = []

    def c(t, x):
        if t >= s["next"] - 1e-9:
            x0.value = x
            dpar.value = s["d"]
            import time
            t0 = time.perf_counter()
            prob.solve(solver=cp.CLARABEL)
            times.append(time.perf_counter() - t0)
            s["u"] = float(Uv.value[0])
            s["next"] = t + dt
        return s["u"]
    c.times = times
    return c


def metrics(t, X, U):
    pre = t < T_D
    under = float(max(0.0, -np.min(X[pre, 0])))           # how far below the target before the gust (m)
    out = np.where(np.abs(X[pre, 0]) > 0.3)[0]
    settle = float(t[pre][out[-1]]) if len(out) else 0.0   # last time outside +-0.3 m before the gust
    sat = float(np.mean((U[pre] <= U_MIN + 1e-9) | (U[pre] >= U_MAX - 1e-9)))
    dist = float(np.max(np.abs(X[~pre, 0])))
    return dict(undershoot=under, settle=settle, sat=sat, dist=dist, final=float(X[-1, 0]))


def main():
    N = {}
    wn, z, wi = 0.8, 0.9, 0.15
    kd = 2 * z * wn + wi
    kp = wn**2 + 2 * z * wn * wi
    ki = wn**2 * wi
    K = lqr_gain(np.diag([1.0, 1.0, 0.0]), np.array([[0.5]]))
    runs = {
        "PID": simulate(pid(kp, kd, ki)),
        "PID, no anti-windup": simulate(pid(kp, kd, ki, aw=False)),
        "LQR": simulate(lqr(K)),
    }
    cm = mpc()
    runs["MPC"] = simulate(cm)
    res = {k: metrics(*v) for k, v in runs.items()}
    # unconstrained (thrust could pull downward) for comparison: what the linear design expects
    t_u, X_u, U_u = simulate(pid(kp, kd, ki), sat=False)
    res["PID, no limits"] = metrics(t_u, X_u, U_u)
    N.update(uMin=U_MIN, uMax=U_MAX, aDown=G0 - U_MIN, kp=kp, kd=kd, ki=ki,
             kLh=K[0, 0], kLv=K[0, 1], kLa=K[0, 2], mpcMed=1e3 * np.median(cm.times), mpcMax=1e3 * np.max(cm.times))
    for k, key in (("PID", "pid"), ("PID, no anti-windup", "nowind"), ("LQR", "lqr"), ("MPC", "mpc"), ("PID, no limits", "free")):
        N[key + "Under"] = res[k]["undershoot"]
        N[key + "Settle"] = res[k]["settle"]
        N[key + "Dist"] = res[k]["dist"]
        N[key + "Sat"] = 100 * res[k]["sat"]
        N[key + "Final"] = res[k]["final"]
    # closed-loop poles of the LQR design (continuous)
    poles = np.linalg.eigvals(A - B @ K)
    N["lqrPoleSlow"] = float(np.max(poles.real))

    fig, ax = plt.subplots(1, 2, figsize=(W, 2.7))
    cols = {"PID": C1, "PID, no anti-windup": C4, "LQR": C2, "MPC": C3}
    for k, (t, X, U) in runs.items():
        ax[0].plot(t, X[:, 0], color=cols[k], lw=1.3, label=k)
        ax[1].plot(t, U, color=cols[k], lw=1.1)
    ax[0].plot(t_u, X_u[:, 0], color=INK2, ls=":", lw=1, label="PID, no thrust limits")
    ax[0].axhline(0, color="k", lw=0.6)
    ax[0].axvline(T_D, color=INK2, lw=0.6, ls="--")
    ax[0].set(xlabel="Time (s)", ylabel="Height above target (m)", title="(a) height", ylim=(-6, 16))
    ax[0].legend(fontsize=6.5)
    ax[1].axhline(U_MIN, color="k", ls="--", lw=0.8); ax[1].axhline(G0, color=INK2, ls=":", lw=0.8)
    ax[1].text(0.3, U_MIN - 0.35, "minimum thrust (40 %)", fontsize=7)
    ax[1].text(0.3, G0 + 0.12, "hover", fontsize=7, color=INK2)
    ax[1].set(xlabel="Time (s)", ylabel="Thrust command (m/s$^2$)", title="(b) thrust command", ylim=(8.5, 12.5))
    fig.tight_layout()
    save(fig, 9, "fig09_hover")
    spec = [(k, k, 1, 2) for k in ("uMin", "uMax", "aDown", "kp", "kd", "ki", "kLh", "kLv", "kLa", "lqrPoleSlow")]
    spec += [("mpcMed", "mpcMed", 1, 1), ("mpcMax", "mpcMax", 1, 0)]
    for key in ("pid", "nowind", "lqr", "mpc", "free"):
        spec += [(key + "Under", key + "Under", 1, 2), (key + "Settle", key + "Settle", 1, 1),
                 (key + "Dist", key + "Dist", 1, 2), (key + "Sat", key + "Sat", 1, 0),
                 (key + "Final", key + "Final", 1, 2)]
    write_macros(9, "Nj", N, spec)
    (OUT / "ch09_results.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1)); print(N)


if __name__ == "__main__":
    main()
