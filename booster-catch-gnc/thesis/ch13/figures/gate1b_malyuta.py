"""Gate 1b: reproduction of the fully specified lossless-convexification example
of Malyuta et al. (2021), "Convex Optimization for Trajectory Generation",
arXiv:2106.09125, Problems 34-35 and Figure 10.

Problem 34:  min int_0^tf u^2 dt
             x1' = x2,  x2' = u - g,  1 <= |u| <= 2,
             x(0) = (0, 0),  x(tf) = (s, 0),  tf = 10 s
Problem 35 (LCvx): replace 1 <= |u| <= 2 by |u| <= sigma, 1 <= sigma <= 2, cost int sigma^2.
Scenarios (Figure 10): (a) g = 0.1, s = 47;  (b) g = 0.6, s = 30.  FOH, N = 50 nodes.
Reported in the tutorial: LCvx matches the analytic (maximum principle) solution;
the cost-optimal free final time is about 13.8 s (a) and 13.3 s (b); LCvx fails
for tf just past that time.

Run: python -m thesis.ch13.figures.gate1b_malyuta
"""
from __future__ import annotations

import json

import cvxpy as cp
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import minimize

from sim.report import C1, C2, INK2, W, outdir, save

SCEN = {"a": dict(g=0.1, s=47.0), "b": dict(g=0.6, s=30.0)}


def lcvx(g, s, tf, N=50):
    dt = tf / (N - 1)
    x1, x2 = cp.Variable(N), cp.Variable(N)
    u, sg = cp.Variable(N), cp.Variable(N)
    c = [x1[0] == 0, x2[0] == 0, x1[-1] == s, x2[-1] == 0, cp.abs(u) <= sg, sg >= 1, sg <= 2]
    for k in range(N - 1):   # exact first-order-hold propagation
        c += [x2[k + 1] == x2[k] + dt * (u[k] + u[k + 1]) / 2 - g * dt,
              x1[k + 1] == x1[k] + dt * x2[k] + dt**2 * (u[k] / 3 + u[k + 1] / 6) - g * dt**2 / 2]
    cost = sum(dt / 3 * (cp.square(sg[k]) + cp.square(sg[k + 1]) + cp.square(sg[k] + sg[k + 1])) / 2
               for k in range(N - 1))
    # note: (a^2 + b^2 + (a+b)^2)/2 = a^2 + ab + b^2, written in DCP-convex form
    prob = cp.Problem(cp.Minimize(cost), c)
    prob.solve(solver="CLARABEL")
    if prob.status not in ("optimal", "optimal_inaccurate"):
        return None
    t = np.linspace(0, tf, N)
    return dict(t=t, x1=x1.value, x2=x2.value, u=u.value, sigma=sg.value, cost=prob.value,
                gap=float(np.max(sg.value - np.abs(u.value))))


def project(phi):
    """Pointwise minimiser of (u - phi)^2 over 1 <= |u| <= 2."""
    a = np.abs(phi)
    sgn = np.where(phi >= 0, 1.0, -1.0)
    return sgn * np.clip(a, 1.0, 2.0)


def analytic(g, s, tf, n=100001):
    """Maximum principle: lambda_2 is linear in t, so u = project(a + b t).
    (a, b) are found by shooting on the two terminal conditions: a coarse grid
    for the start, then Nelder-Mead on the squared residual (the map is only
    piecewise smooth because u jumps from +1 to -1 when a + b t changes sign)."""
    t = np.linspace(0, tf, n)
    dt = t[1] - t[0]

    def shoot(ab):
        u = project(ab[0] + ab[1] * t)
        acc = u - g
        v = np.concatenate(([0.0], np.cumsum((acc[1:] + acc[:-1]) / 2 * dt)))
        x = np.concatenate(([0.0], np.cumsum((v[1:] + v[:-1]) / 2 * dt)))
        return u, v, x

    def f(ab):
        _, v, x = shoot(ab)
        return (x[-1] - s) ** 2 + v[-1] ** 2

    tc = np.linspace(0, tf, 2001)

    def f_coarse(ab):
        u = project(ab[0] + ab[1] * tc)
        d = tc[1] - tc[0]
        acc = u - g
        v = np.concatenate(([0.0], np.cumsum((acc[1:] + acc[:-1]) / 2 * d)))
        x = np.concatenate(([0.0], np.cumsum((v[1:] + v[:-1]) / 2 * d)))
        return (x[-1] - s) ** 2 + v[-1] ** 2
    grid = [(f_coarse((a_, b_)), a_, b_) for a_ in np.linspace(-1, 5, 121) for b_ in np.linspace(-1.2, 0.6, 121)]
    _, a0, b0 = min(grid)
    r = minimize(f, [a0, b0], method="Nelder-Mead",
                 options=dict(xatol=1e-12, fatol=1e-18, maxiter=4000))
    if r.fun > 1e-6:          # residual above 1 mm: report failure
        return None
    u, v, x = shoot(r.x)
    J = float(np.sum((u[1:] ** 2 + u[:-1] ** 2) / 2 * dt))
    return dict(t=t, u=u, x2=v, x1=x, cost=J, ab=r.x, residual=float(np.sqrt(r.fun)))


def main():
    out = {}
    fig, ax = plt.subplots(3, 2, figsize=(W, 5.4), sharex=True)
    for j, (key, sc) in enumerate(SCEN.items()):
        g, s = sc["g"], sc["s"]
        L = lcvx(g, s, 10.0)
        A = analytic(g, s, 10.0)
        # node-wise comparison against the analytic solution
        ia = np.searchsorted(A["t"], L["t"]).clip(0, len(A["t"]) - 1)
        err_x1 = float(np.max(np.abs(L["x1"] - A["x1"][ia])))
        err_x2 = float(np.max(np.abs(L["x2"] - A["x2"][ia])))
        err_u = np.abs(L["u"] - A["u"][ia])
        # free-final-time optimum: sweep tf, analytic cost, and LCvx losslessness
        tfs = np.round(np.arange(10.0, 16.01, 0.05), 2)
        sweep = []
        for tf in tfs:
            l_ = lcvx(g, s, tf)
            sweep.append(dict(tf=float(tf), J_lcvx=l_["cost"] if l_ else None, gap=l_["gap"] if l_ else None,
                              n_gap_nodes=int(np.sum(l_["sigma"] - np.abs(l_["u"]) > 1e-4)) if l_ else None))
        Jl = np.array([r["J_lcvx"] if r["J_lcvx"] is not None else np.nan for r in sweep])
        tf_opt = float(tfs[np.nanargmin(Jl)])
        gaps = np.array([r["gap"] if r["gap"] is not None else np.nan for r in sweep])
        # A single node at the +1 -> -1 switch can sit inside the gap: that is a
        # first-order-hold artifact (the control ramps through zero over one
        # interval). Losslessness has failed when more than two nodes violate it.
        first_fail = next((r["tf"] for r in sweep if r["n_gap_nodes"] is not None and r["n_gap_nodes"] > 2), None)
        gap_nodes = [int(k) for k in np.where(L["sigma"] - np.abs(L["u"]) > 1e-4)[0]]
        out[key] = dict(g=g, s=s, err_x1=err_x1, err_x2=err_x2, err_u_median=float(np.median(err_u)),
                        err_u_max=float(err_u.max()), err_u_max_at_t=float(L["t"][int(np.argmax(err_u))]),
                        gap_tf10=L["gap"], J_lcvx_tf10=L["cost"], J_analytic_tf10=A["cost"],
                        tf_opt=tf_opt, first_lossless_failure_tf=first_fail, gap_nodes_tf10=gap_nodes,
                        gap_node_times=[float(L["t"][k]) for k in gap_nodes], analytic_residual=A["residual"],
                        sweep=sweep)
        for i, (name, la, an) in enumerate((("position (m)", L["x1"], A["x1"]), ("velocity (m/s)", L["x2"], A["x2"]),
                                             ("acceleration u (m/s$^2$)", L["u"], A["u"]))):
            if i == 2:
                for lo, hi in ((1, 2), (-2, -1)):
                    ax[i, j].axhspan(lo, hi, color="#dcdcd8", alpha=0.6, lw=0)
            ax[i, j].plot(A["t"], an, color=C1, lw=1.4)
            ax[i, j].plot(L["t"], la, "o", color=C2, ms=2.6)
            if j == 0:
                ax[i, j].set_ylabel(name)
        ax[0, j].set_title(f"({key}) g = {g}, s = {s:g} m")
        ax[2, j].set_xlabel("Time (s)")
    ax[0, 0].plot([], [], color=C1, label="analytic (maximum principle)")
    ax[0, 0].plot([], [], "o", color=C2, ms=3, label="LCvx, FOH, N = 50")
    ax[0, 0].legend(fontsize=7.5, loc="upper left")
    fig.tight_layout()
    save(fig, 13, "fig13_gate1b_malyuta_fig10")

    fig, ax = plt.subplots(1, 2, figsize=(W, 2.4))
    for key, col in (("a", C1), ("b", C2)):
        sw = out[key]["sweep"]
        tf = [r["tf"] for r in sw]
        ax[0].plot(tf, [r["J_lcvx"] for r in sw], color=col, label=f"({key})")
        ax[0].axvline(out[key]["tf_opt"], color=col, ls=":", lw=0.9)
        ax[1].plot(tf, [r["n_gap_nodes"] for r in sw], color=col, label=f"({key})")
    ax[0].set(xlabel="Final time $t_f$ (s)", ylabel=r"Cost $\int\sigma^2 dt$", title="Cost vs final time")
    ax[1].set(xlabel="Final time $t_f$ (s)", ylabel=r"nodes with $|u|<\sigma$", title="Nodes where the relaxation is lossy")
    ax[0].legend(fontsize=8)
    fig.tight_layout()
    save(fig, 13, "fig13_gate1b_tf_sweep")
    (outdir(13) / "gate1b_malyuta.json").write_text(json.dumps(out, indent=2, default=float))
    return out


if __name__ == "__main__":
    o = main()
    for k, v in o.items():
        print(k, {kk: vv for kk, vv in v.items() if kk != "sweep"})
