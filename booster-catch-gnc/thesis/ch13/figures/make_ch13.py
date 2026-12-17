"""Chapter 13 numbers and figures, including gate 1 (reproduction of
Szmuk and Acikmese 2018, Fig. 1 and Fig. 2, 2-D in-plane case).
Run: python -m thesis.ch13.figures.make_ch13   (about 3 minutes)"""
from __future__ import annotations

import json

import matplotlib.pyplot as plt
import numpy as np

from guidance.lcvx import PDGProblem, solve_fixed_tf, solve_min_fuel
from guidance.scvx import LandingProblem, SCvxSolver, integrate_nonlinear
from sim.quaternion import rotation_matrix, tilt_angle
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

N = {}

# =========================== Part A: LCvx (3-DoF) ============================
p = PDGProblem()
best, _ = solve_min_fuel(p)
tfs = np.arange(33.0, 121.0, 3.0)
sweep = []
for tf in tfs:
    s = solve_fixed_tf(p, tf)
    sweep.append(s["fuel"] if s else np.nan)
sweep = np.array(sweep)
Tm = best["Tmag"]
N.update(lcTf=best["tf"], lcFuel=best["fuel"], lcGap=best["gap"] / best["sigma"].max(),
         lcRhoOne=p.rho1, lcRhoTwo=p.rho2, lcTmin=Tm.min(), lcTmax=Tm.max(),
         lcMinOverRho=100 * (Tm.min() / p.rho1 - 1), lcSolve=best["solve_time"] * 1e3,
         lcTfLo=tfs[~np.isnan(sweep)].min(), lcTfHi=tfs[~np.isnan(sweep)].max(),
         lcN=p.N, lcMwet=p.m_wet, lcIsp=p.isp, lcTbar=p.T_bar)

fig, ax = plt.subplots(2, 2, figsize=(W, 4.6))
r = best["r"]
ax[0, 0].plot(r[1] / 1e3, r[0] / 1e3, color=C1)
xs = np.linspace(0, 2.4, 50)
ax[0, 0].fill_between(xs, 0, xs * np.tan(np.radians(p.gamma_gs_deg)), color="#dcdcd8", alpha=0.6, lw=0)
ax[0, 0].text(1.9, 0.35, "outside\nglide-slope\ncone", fontsize=7.5, color=INK2, ha="center")
for k in range(0, p.N, 4):
    T = best["T"][:, k] / p.rho2 * 0.25
    ax[0, 0].plot([r[1, k] / 1e3, r[1, k] / 1e3 - T[1]], [r[0, k] / 1e3, r[0, k] / 1e3 - T[0]], color=C2, lw=1.0)
ax[0, 0].set(xlabel="East (km)", ylabel="Up (km)", title="(a) Path; red = exhaust direction", xlim=(-0.1, 2.4), ylim=(0, 1.7))
ax[0, 1].step(best["t"][:-1], Tm / 1e3, where="post", color=C1)
for v in (p.rho1, p.rho2):
    ax[0, 1].axhline(v / 1e3, color=INK2, ls=":", lw=0.8)
ax[0, 1].set(xlabel="Time (s)", ylabel="Thrust (kN)", title=r"(b) Max-min-max thrust between $\rho_1$ and $\rho_2$")
ratio = np.linalg.norm(best["u"], axis=0) / best["sigma"]
ax[1, 0].plot(best["t"][:-1], ratio, color=C3)
ax[1, 0].set(xlabel="Time (s)", ylabel=r"$\|\mathbf{u}\| / \sigma$", ylim=(0.98, 1.005),
             title="(c) Lossless: the relaxation is tight")
ax[1, 1].plot(tfs, sweep, "o-", color=C1, ms=3)
ax[1, 1].plot(best["tf"], best["fuel"], "o", color=C2, ms=7, mec="white", mew=1.5)
ax[1, 1].annotate(f"optimum {best['tf']:.1f} s, {best['fuel']:.0f} kg", (best["tf"], best["fuel"]),
                  xytext=(60, 215), fontsize=8, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
ax[1, 1].set(xlabel="Time of flight (s)", ylabel="Propellant used (kg)", title="(d) Outer search over time of flight")
fig.tight_layout()
save(fig, 13, "fig13_lcvx")

# =========================== Part B: gate 1 ==================================
lp = LandingProblem()
solver = SCvxSolver(lp)
runs = []
for guess in np.arange(1.0, 11.0, 1.0):
    res = solver.solve(float(guess))
    runs.append(dict(guess=guess, tf=[h["tf"] for h in res["history"]], converged=res["converged"],
                     delta=[h["delta"] for h in res["history"]], nu=[h["nu"] for h in res["history"]],
                     t_solve=[h["solver_time"] for h in res["history"]],
                     t_iter=[h["t_total"] + h["t_disc"] for h in res["history"]]))
    if guess == 3.0:
        ref = res
final_tfs = np.array([r_["tf"][-1] for r_ in runs])
tf_ref = float(np.median(final_tfs))


def iters_to_settle(tfh, tol=0.01):
    tfh = np.asarray(tfh)
    for i in range(len(tfh)):
        if np.all(np.abs(tfh[i:] - tfh[-1]) <= tol):
            return i + 1
    return len(tfh)


settle = [iters_to_settle(r_["tf"]) for r_ in runs]
X, U, tf = ref["X"], ref["U"], ref["tf"]
K = lp.K
t = np.linspace(0, tf, K)
T = np.linalg.norm(U, axis=0)
tilt = np.degrees([tilt_angle(X[7:11, k]) for k in range(K)])
wmag = np.degrees(np.linalg.norm(X[11:14], axis=0))
half = K // 2
Xn = integrate_nonlinear(solver.model, X[:, 0], U, tf)
crit = {
    "C1 spread of converged t_f over 10 guesses <= 0.01": (np.ptp(final_tfs), np.ptp(final_tfs) <= 0.01),
    "C2 t_f settles (within 0.01) by iteration 6, all runs": (max(settle), max(settle) <= 6),
    "C3 tilt rides 90 deg limit in first half (fraction of nodes)": (np.mean(tilt[:half] >= 89.9), np.mean(tilt[:half] >= 89.9) >= 0.5),
    "C4 rate rides 60 deg/s limit in second half (fraction of nodes)": (np.mean(wmag[half:] >= 59.9), np.mean(wmag[half:] >= 59.9) >= 0.25),
    "C5 both thrust bounds active": ((T.min(), T.max()), abs(T.min() - lp.T_min) < 1e-3 and abs(T.max() - lp.T_max) < 1e-3),
    "C6 dynamically feasible (nonlinear propagation error)": (np.abs(Xn - X).max(), np.abs(Xn - X).max() < 1e-4),
}
formal = [len(r_["tf"]) for r_ in runs if r_["converged"]]

# Sensitivity to the two values the paper does not state
sens = {}
for name, kw in (("alpha 0.005", dict(alpha_m=0.005)), ("alpha 0.02", dict(alpha_m=0.02)),
                 ("v_up0 -1", dict(v0=np.array([-1.0, -4.0, 0.0]))), ("v_up0 +1", dict(v0=np.array([1.0, -4.0, 0.0])))):
    s2 = SCvxSolver(LandingProblem(**kw)).solve(3.0)
    sens[name] = s2["tf"]

# Figure: reproduction of the paper's Figure 1 (2-D in-plane case)
fig, ax = plt.subplots(2, 2, figsize=(W, 4.8))
ax[0, 0].plot(X[2], X[1], color=INK2, lw=1.0)
ax[0, 0].plot(X[2], X[1], "o", color=INK2, ms=2)
for k in range(0, K, 4):
    C = rotation_matrix(X[7:11, k])
    bx = C @ np.array([1.0, 0, 0]) * 0.5
    th = C @ U[:, k] / lp.T_max * 0.8
    ax[0, 0].plot([X[2, k], X[2, k] + bx[1]], [X[1, k], X[1, k] + bx[0]], color=C1, lw=1.2)
    ax[0, 0].plot([X[2, k], X[2, k] - th[1]], [X[1, k], X[1, k] - th[0]], color=C2, lw=1.2)
ax[0, 0].set(xlabel="East", ylabel="Up", title="(a) Trajectory: body axis (blue), thrust (red)", aspect="equal")
ax[0, 1].plot(t, T, color=C1, marker="o", ms=2)
for v in (lp.T_min, lp.T_max):
    ax[0, 1].axhline(v, color=C2, ls="--", lw=0.8)
ax[0, 1].set(xlabel="Time", ylabel="Thrust magnitude", title="(b) Thrust: both bounds active")
ax[1, 0].plot(t, tilt, color=C1, marker="o", ms=2)
ax[1, 0].axhline(lp.theta_max_deg, color=C2, ls="--", lw=0.8)
ax[1, 0].set(xlabel="Time", ylabel="Tilt (deg)", title="(c) Tilt rides the 90° limit, then rights itself")
ax[1, 1].plot(t, np.degrees(X[13]), color=C1, marker="o", ms=2)
for v in (-lp.omega_max_deg, lp.omega_max_deg):
    ax[1, 1].axhline(v, color=C2, ls="--", lw=0.8)
ax[1, 1].set(xlabel="Time", ylabel=r"$\omega_z$ (deg / time unit)", title="(d) Angular rate rides its limit")
fig.tight_layout()
save(fig, 13, "fig13_gate1_fig1")

fig, ax = plt.subplots(figsize=(W, 2.6))
for r_ in runs:
    ax.plot(range(0, len(r_["tf"]) + 1), [r_["guess"]] + r_["tf"], color=C2, lw=1.0, marker="o", ms=2)
ax.set(xlabel="SCvx iteration (0 = initial guess)", ylabel="Time of flight",
       title=f"Ten initial guesses converge to the same time of flight ({tf_ref:.3f})")
save(fig, 13, "fig13_gate1_fig2")

N.update(scTf=tf_ref, scSpread=np.ptp(final_tfs), scSettleMax=max(settle), scSettleMin=min(settle),
         scFormal=len(formal), scTiltFrac=100 * np.mean(tilt[:half] >= 89.9),
         scRateFrac=100 * np.mean(wmag[half:] >= 59.9), scTmin=T.min(), scTmax=T.max(),
         scFeas=np.abs(Xn - X).max(), scNu=ref["history"][-1]["nu"], scMf=X[0, -1],
         scIterMs=1e3 * np.median([x for r_ in runs for x in r_["t_iter"]]),
         scSolveMs=1e3 * np.median([x for r_ in runs for x in r_["t_solve"]]),
         scSensAlo=sens["alpha 0.005"], scSensAhi=sens["alpha 0.02"],
         scSensVdn=sens["v_up0 -1"], scSensVup=sens["v_up0 +1"])
N["scFeasS"] = "{:.0e}".format(N["scFeas"]).replace("e-0", r"\times10^{-") + "}"
N["gatePass"] = "passed" if all(v[1] for v in crit.values()) else "partly passed"
(outdir(13) / "gate1_report.json").write_text(json.dumps(
    {k: dict(value=str(v[0]), pass_=bool(v[1])) for k, v in crit.items()} |
    {"runs": [{k: (list(map(float, v)) if isinstance(v, list) else float(v) if not isinstance(v, bool) else v)
               for k, v in r_.items()} for r_ in runs], "sensitivity": sens}, indent=2))

write_macros(13, "Ng", N, [
    ("lcTf", "lcTf", 1, 1), ("lcFuel", "lcFuel", 1, 0), ("lcGap", "lcGap", 1e6, 0),
    ("lcRhoOne", "lcRhoOne", 1e-3, 2), ("lcRhoTwo", "lcRhoTwo", 1e-3, 2),
    ("lcTmin", "lcTmin", 1e-3, 2), ("lcTmax", "lcTmax", 1e-3, 2), ("lcMinOverRho", "lcMinOverRho", 1, 1),
    ("lcSolve", "lcSolve", 1, 0), ("lcTfLo", "lcTfLo", 1, 0), ("lcTfHi", "lcTfHi", 1, 0),
    ("lcN", "lcN", 1, 0), ("lcTbar", "lcTbar", 1e-3, 2),
    ("scTf", "scTf", 1, 3), ("scSpread", "scSpread", 1, 4), ("scSettleMax", "scSettleMax", 1, 0),
    ("scSettleMin", "scSettleMin", 1, 0), ("scFormal", "scFormal", 1, 0),
    ("scTiltFrac", "scTiltFrac", 1, 0), ("scRateFrac", "scRateFrac", 1, 0),
    ("scTmin", "scTmin", 1, 2), ("scTmax", "scTmax", 1, 2), ("scFeas", "scFeasS", 1, 0),
    ("scMf", "scMf", 1, 3), ("scIterMs", "scIterMs", 1, 0), ("scSolveMs", "scSolveMs", 1, 0),
    ("scSensAlo", "scSensAlo", 1, 3), ("scSensAhi", "scSensAhi", 1, 3),
    ("scSensVdn", "scSensVdn", 1, 3), ("scSensVup", "scSensVup", 1, 3), ("gatePass", "gatePass", 1, 0),
])

if __name__ == "__main__":
    for k, v in N.items():
        print(f"{k:14s} {v}")
    for k, v in crit.items():
        print(("PASS " if v[1] else "FAIL ") + k, v[0])
    print("settle per run", settle, "formal converged runs", len(formal))
    print("final tfs", final_tfs)
