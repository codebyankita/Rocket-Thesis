"""Chapter 12 numbers and figures. Run: python -m thesis.ch12.figures.make_ch12"""
from __future__ import annotations

import platform
import time

import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np

from guidance.lcvx import PDGProblem, solve_fixed_tf
from sim.constants import G0
from sim.report import C1, C2, C3, INK2, W, save, write_macros

N = {}

# ---- Worked example: same landing, three costs -----------------------------
h0, v0, x0, vx0 = 500.0, -50.0, 200.0, -10.0   # m, m/s [A]
tf, K = 20.0, 100
dt = tf / K
a_max = 2.0 * G0


def landing_2d(cost: str):
    """Same 2-D landing (Up, East), three costs:
    LP   minimise the peak per-axis acceleration  (an infinity norm: linear program)
    QP   minimise sum |a|^2 dt                     (control energy: quadratic program)
    SOCP minimise sum |a| dt                       (propellant, i.e. delta-v: second-order cone program)"""
    r = cp.Variable((2, K + 1))
    v = cp.Variable((2, K + 1))
    a = cp.Variable((2, K))
    gv = np.array([-G0, 0.0])
    c = [r[:, 0] == [h0, x0], v[:, 0] == [v0, vx0], r[:, K] == 0, v[:, K] == 0, r[0, :] >= 0]
    for k in range(K):
        c += [v[:, k + 1] == v[:, k] + dt * (a[:, k] + gv),
              r[:, k + 1] == r[:, k] + dt * v[:, k] + 0.5 * dt**2 * (a[:, k] + gv)]
    if cost == "LP":
        tpk = cp.Variable()
        c += [cp.abs(a) <= tpk]
        obj = tpk
    elif cost == "QP":
        obj = cp.sum_squares(a) * dt
    else:
        c += [cp.norm(a, axis=0) <= a_max]
        obj = cp.sum(cp.norm(a, axis=0)) * dt
    prob = cp.Problem(cp.Minimize(obj), c)
    prob.solve(solver="CLARABEL")
    return a.value, prob


aLP, pLP = landing_2d("LP")
aQP, pQP = landing_2d("QP")
aSO, pSO = landing_2d("SOCP")
dv = lambda a: np.linalg.norm(a, axis=0).sum() * dt
N.update(dvLP=dv(aLP), dvQP=dv(aQP), dvSO=dv(aSO),
         peakLP=np.linalg.norm(aLP, axis=0).max() / G0, peakQP=np.linalg.norm(aQP, axis=0).max() / G0,
         peakSO=np.linalg.norm(aSO, axis=0).max() / G0,
         tLP=pLP.solver_stats.solve_time * 1e3, tQP=pQP.solver_stats.solve_time * 1e3,
         tSO=pSO.solver_stats.solve_time * 1e3, aMaxG=a_max / G0)

tt = (np.arange(K) + 0.5) * dt
fig, ax = plt.subplots(1, 3, figsize=(W, 2.3), sharey=True)
ax[0].step(tt, np.linalg.norm(aLP, axis=0) / G0, where="mid", color=C1)
ax[0].set(title="LP: min peak", xlabel="Time (s)", ylabel=r"$\|\mathbf{a}\|$ (g)")
ax[1].step(tt, np.linalg.norm(aQP, axis=0) / G0, where="mid", color=C2)
ax[1].set(title="QP: min energy", xlabel="Time (s)")
ax[2].step(tt, np.linalg.norm(aSO, axis=0) / G0, where="mid", color=C3)
ax[2].set(title="SOCP: min propellant", xlabel="Time (s)")
for a_ in ax:
    a_.axhline(a_max / G0, color=INK2, ls=":", lw=0.8)
    a_.set_ylim(0, 2.2)
fig.tight_layout()
save(fig, 12, "fig12_three_costs")

# ---- Timing: how fast is a powered-descent SOCP? ---------------------------
p = PDGProblem()
Ns = [20, 40, 60, 80, 120, 160]
rows = []
for solver in ("CLARABEL", "ECOS"):
    for n in Ns:
        p.N = n
        ts, tt_total = [], []
        for _ in range(5):
            t0 = time.perf_counter()
            from guidance import lcvx
            sol = lcvx.solve_fixed_tf(p, 45.0, solver=solver)
            tt_total.append(time.perf_counter() - t0)
            ts.append(sol["solve_time"] if sol else np.nan)
        ok = not np.isnan(ts).any()
        rows.append((solver, n, float(np.median(ts)) if ok else np.nan,
                     float(np.median(tt_total)) if ok else np.nan))
p.N = 60
fig, ax = plt.subplots(figsize=(W, 2.6))
for solver, col in (("CLARABEL", C1), ("ECOS", C2)):
    r = [x for x in rows if x[0] == solver]
    ax.plot([x[1] for x in r], [1e3 * x[2] for x in r], "o-", color=col, ms=4, label=f"{solver.title()}: solver only")
    ax.plot([x[1] for x in r], [1e3 * x[3] for x in r], "s--", color=col, ms=3.5, lw=1.0, label=f"{solver.title()}: with CVXPY modelling")
ax.set(xlabel="Number of time steps N", ylabel="Time (ms), log scale", yscale="log",
       title="Powered-descent SOCP solve time (cloud CPU, median of 5 runs)")
ax.legend(fontsize=7.5, ncol=2, loc="lower right")
save(fig, 12, "fig12_solve_time")
r60 = {s: [x for x in rows if x[0] == s and x[1] == 60][0] for s in ("CLARABEL", "ECOS")}
N.update(tClar60=r60["CLARABEL"][2] * 1e3, tEcos60=r60["ECOS"][2] * 1e3,
         tClarTot60=r60["CLARABEL"][3] * 1e3, cpu=platform.processor() or platform.machine())
p60 = PDGProblem()
s60 = solve_fixed_tf(p60, 45.0)
N.update(nVarPDG=60 * 4 + 61 * 7, ecosFail=sum(1 for r in rows if r[0] == "ECOS" and np.isnan(r[2])))

write_macros(12, "Nz", N, [
    ("dvLP", "dvLP", 1, 1), ("dvQP", "dvQP", 1, 1), ("dvSO", "dvSO", 1, 1),
    ("peakLP", "peakLP", 1, 2), ("peakQP", "peakQP", 1, 2), ("peakSO", "peakSO", 1, 2),
    ("tLP", "tLP", 1, 1), ("tQP", "tQP", 1, 1), ("tSO", "tSO", 1, 1), ("aMaxG", "aMaxG", 1, 0),
    ("tClar", "tClar60", 1, 1), ("tEcos", "tEcos60", 1, 1), ("tClarTot", "tClarTot60", 1, 0),
    ("nVarPDG", "nVarPDG", 1, 0), ("ecosFail", "ecosFail", 1, 0),
])

if __name__ == "__main__":
    for k, v in N.items():
        print(f"{k:12s} {v}")
    for r in rows:
        print(r)
