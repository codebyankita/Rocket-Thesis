"""Chapter 19, exploratory: why does S's solver fail in strong wind? On development seeds with a fixed
15 m/s wind, record for every failed re-plan the solver status and whether the start state of the plan
already breaks a hard state limit of the planning problem (tilt or angular rate at node 0).
Run: python -m thesis.ch19.diag_wind
"""
from __future__ import annotations

import json
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

import guidance.catch_scvx6 as S6
from simulator.campaign import run_catch
from thesis.ch19.campaign import build, campaign_config

OUT = Path(__file__).resolve().parent / "runs" / "diag_wind.json"


def fly(seed):
    warnings.filterwarnings("ignore")
    g = build("S", {})
    log = []
    orig = g._solve

    def solve(est, t0, X, U, iters):
        prm = g.prm
        xinit = np.r_[est.m, est.p, est.v, est.q, est.w]
        if g.plan is not None:
            xr = np.array([np.interp(t0, g.plan["t"], g.plan["X"][:, i]) for i in range(14)])
            xinit[1:] = xr[1:] + prm.beta * (xinit[1:] - xr[1:])
            xinit[7:11] /= np.linalg.norm(xinit[7:11])
        s_tilt = np.sqrt((1 - np.cos(np.radians(prm.tilt_max_deg))) / 2)
        tilt_r = float(np.linalg.norm(xinit[9:11]) / s_tilt)
        rate_r = float(np.linalg.norm(xinit[11:14]) / np.radians(prm.rate_max_deg))
        n0 = g.n_fail
        ok = orig(est, t0, X, U, iters)
        P = S6.build_problem(prm, g.geom, g.ctx)
        log.append(dict(t=float(t0), fail=g.n_fail > n0, status=P["prob"].status, tilt_ratio=tilt_r, rate_ratio=rate_r))
        return ok
    g._solve = solve
    r = run_catch(campaign_config({"wind": 15.0}), g, seed)
    return dict(seed=seed, caught=r["caught"], log=log)


def main():
    with Pool(2) as pool:
        res = pool.map(fly, range(300000, 300030))
    calls = [c for r in res for c in r["log"]]
    fails = [c for c in calls if c["fail"]]
    oks = [c for c in calls if not c["fail"]]
    summ = dict(n_flights=len(res), caught=int(sum(r["caught"] for r in res)), n_calls=len(calls), n_fail=len(fails),
                fail_status={s: sum(1 for c in fails if c["status"] == s) for s in {c["status"] for c in fails}},
                fail_start_over_limit=sum(1 for c in fails if c["tilt_ratio"] > 1 or c["rate_ratio"] > 1),
                ok_start_over_limit=sum(1 for c in oks if c["tilt_ratio"] > 1 or c["rate_ratio"] > 1),
                fail_rate_over=sum(1 for c in fails if c["rate_ratio"] > 1),
                fail_tilt_over=sum(1 for c in fails if c["tilt_ratio"] > 1),
                fail_rate_ratio_med=float(np.median([c["rate_ratio"] for c in fails])) if fails else 0,
                ok_rate_ratio_med=float(np.median([c["rate_ratio"] for c in oks])))
    OUT.write_text(json.dumps(dict(summary=summ, flights=res), indent=1))
    print(json.dumps(summ, indent=1))


if __name__ == "__main__":
    main()
