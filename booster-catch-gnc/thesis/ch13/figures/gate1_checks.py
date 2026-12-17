"""Gate 1 follow-up checks (Chapter 13, Section 13.7).

1. Solver check: rerun the ten initial guesses with three interior-point
   solvers (Clarabel, ECOS, CVXOPT) to separate solver effects from model effects.
2. Unstated-input sweep: initial vertical velocity x alpha_mdot, recording
   which pre-stated features of the paper's 2-D example appear.

Run: python -m thesis.ch13.figures.gate1_checks   (about 10 minutes)
Writes thesis/ch13/figures/out/gate1_checks.json
"""
from __future__ import annotations

import json
import sys
import time
import warnings

import numpy as np

from guidance.scvx import LandingProblem, SCvxSolver
from sim.quaternion import tilt_angle
from sim.report import outdir

warnings.filterwarnings("ignore")


def settle(tfh, tol):
    tfh = np.asarray(tfh)
    for i in range(len(tfh)):
        if np.all(np.abs(tfh[i:] - tfh[-1]) <= tol):
            return i + 1
    return len(tfh)


def features(p, res):
    X, U = res["X"], res["U"]
    K, h = p.K, p.K // 2
    tilt = np.degrees([tilt_angle(X[7:11, k]) for k in range(K)])
    w = np.degrees(np.linalg.norm(X[11:14], axis=0))
    T = np.linalg.norm(U, axis=0)
    return dict(tf=res["tf"], tilt_first_half=float(np.mean(tilt[:h] >= p.theta_max_deg - 0.1)),
                rate_second_half=float(np.mean(w[h:] >= p.omega_max_deg - 0.1)),
                tmin_active=bool(abs(T.min() - p.T_min) < 1e-3), tmax_active=bool(abs(T.max() - p.T_max) < 1e-3))


MODE = sys.argv[1] if len(sys.argv) > 1 else "all"
out = {"solvers": {}, "sweep": []}

# 1. Solver check (CVXOPT is much slower here, so it gets three guesses)
for solver in (("CLARABEL", "ECOS", "CVXOPT") if MODE in ("all", "solvers") else ()):
    p = LandingProblem()
    s = SCvxSolver(p, solver=solver)
    rows = []
    t0 = time.perf_counter()
    for g in (np.arange(1.0, 11.0) if solver != "CVXOPT" else (1.0, 5.0, 10.0)):
        try:
            r = s.solve(float(g))
            tfh = [h["tf"] for h in r["history"]]
            rows.append(dict(guess=g, tf=tfh[-1], settle_001=settle(tfh, 0.01), settle_005=settle(tfh, 0.05),
                             formal=r["converged"], iters=len(tfh)))
        except Exception as e:  # solver failure is a result, not a crash
            rows.append(dict(guess=g, error=str(e)[:80]))
    out["solvers"][solver] = dict(rows=rows, seconds=time.perf_counter() - t0)
    ok = [r for r in rows if "tf" in r]
    print(solver, "ok", len(ok), "tf", [round(r["tf"], 4) for r in ok],
          "settle0.01", [r["settle_001"] for r in ok], "settle0.05", [r["settle_005"] for r in ok], flush=True)

# 2. Sweep of the two unstated inputs
for vup in ((-0.5, -0.25, 0.0, 0.25, 0.5, 0.75) if MODE in ("all", "sweep") else ()):
    for am in (0.005, 0.01, 0.02, 0.05):
        p = LandingProblem(v0=np.array([vup, -4.0, 0.0]), alpha_m=am)
        try:
            r = SCvxSolver(p).solve(3.0)
            f = features(p, r)
        except Exception as e:
            f = dict(error=str(e)[:80])
        f.update(v_up0=vup, alpha_m=am)
        out["sweep"].append(f)
        print(f, flush=True)

# 3. Best-matching unstated inputs from the sweep (exploratory, chosen after
#    seeing the sweep): rerun all ten guesses with both fast solvers.
if MODE in ("all", "bestmatch"):
    out["bestmatch"] = {}
    for solver in ("CLARABEL", "ECOS"):
        p = LandingProblem(v0=np.array([-0.25, -4.0, 0.0]), alpha_m=0.05)
        s = SCvxSolver(p, solver=solver)
        rows = []
        for g in np.arange(1.0, 11.0):
            try:
                r = s.solve(float(g))
                tfh = [h["tf"] for h in r["history"]]
                f = features(p, r)
                f.update(guess=g, settle_001=settle(tfh, 0.01), settle_005=settle(tfh, 0.05))
                rows.append(f)
            except Exception as e:
                rows.append(dict(guess=g, error=str(e)[:80]))
        out["bestmatch"][solver] = rows
        ok = [r for r in rows if "tf" in r]
        print("bestmatch", solver, "ok", len(ok), "tf", [round(r["tf"], 4) for r in ok],
              "settle0.01", [r["settle_001"] for r in ok], "settle0.05", [r["settle_005"] for r in ok],
              "tilt", [r["tilt_first_half"] for r in ok][:3], "rate", [r["rate_second_half"] for r in ok][:3], flush=True)

name = "gate1_checks.json" if MODE == "all" else f"gate1_checks_{MODE}.json"
(outdir(13) / name).write_text(json.dumps(out, indent=2, default=float))
