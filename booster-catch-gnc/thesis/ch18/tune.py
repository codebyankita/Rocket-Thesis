"""Tuning of the three guidance laws (Chapter 18), as fixed in docs/preregistration.md Section 5:
tuning seeds 100000 to 100199 only; at most 50 configurations per method; selection by catch rate
on the tuning set, ties broken by lower median propellant. Every evaluation is logged.

Procedure (identical for C, B and S; recorded as amendment 1 of the pre-registration):
  1. 30 configurations per method: the hand-set default first, then 29 drawn at random (numpy
     default_rng(18)) from the ranges in SPACE below.
  2. Stage 1: every configuration flies tuning seeds 100000 to 100049.
  3. Stage 2: the 8 best (catch rate, then median propellant) fly the remaining seeds 100050 to
     100199, so they are scored on all 200 tuning seeds.
  4. The selected configuration is the stage-2 configuration with the highest catch rate on the
     200 tuning seeds (ties: lower median propellant).

Run: python -m thesis.ch18.tune C   (or B, S). Logs: thesis/ch18/tuning/<method>_log.jsonl
"""
from __future__ import annotations

import json
import sys
import time
import warnings
from dataclasses import asdict
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from guidance.catch_classical import ClassicalGuidance, ClassicalParams
from guidance.catch_mpc3 import BoxMPC, MPC3Params
from guidance.catch_scvx6 import SCvx6, SCvxParams
from simulator.campaign import CampaignConfig, TrackGains, run_catch

OUT = Path(__file__).resolve().parent / "tuning"
TUNE_SEEDS = list(range(100000, 100200))
STAGE1 = TUNE_SEEDS[:50]
N_CONFIGS = 30
N_STAGE2 = 8
RNG_SEED = 18

# (low, high, kind): kind = "lin", "log", or a tuple of choices
COMMON = dict(h_aim=(1.2, 2.4, "lin"), v_aim=(0.05, 0.40, "lin"), T_arr=(19.0, 24.0, "lin"),
              replan_dt=(None, None, (0.5, 1.0, 2.0)), freeze=(1.0, 10.0, "lin"), beta=(0.0, 1.0, "lin"))
TRACK = dict(wn_pos=(0.05, 0.15, "lin"), wi_frac=(0.0, 0.3, "lin"), dob_tau=(0.5, 3.0, "lin"),
             wn_vert=(0.3, 1.0, "lin"), fb_scale=(0.0, 1.0, "lin"))
SPACE = {
    "C": dict(COMMON),
    "B": dict(COMMON, w_term=(0.1, 10.0, "log"), w_run=(0.1, 100.0, "log"), N=(None, None, (15, 20, 25)),
              tilt_max_deg=(6.0, 10.0, "lin")),
    "S": dict(COMMON, w_term=(0.1, 10.0, "log"), w_att=(0.1, 10.0, "log"), w_run=(0.1, 100.0, "log"),
              w_tr=(1e-3, 1.0, "log"), K=(None, None, (10, 12, 15)), iters=(None, None, (2, 3, 4)),
              gimbal_plan_deg=(0.5, 2.0, "lin"), rate_max_deg=(2.0, 6.0, "lin"), tilt_max_deg=(6.0, 10.0, "lin")),
}
PARAMS = {"C": ClassicalParams, "B": MPC3Params, "S": SCvxParams}
LAW = {"C": ClassicalGuidance, "B": BoxMPC, "S": SCvx6}


def draw(rng, spec):
    lo, hi, kind = spec
    if isinstance(kind, tuple):
        return kind[int(rng.integers(len(kind)))]
    if kind == "log":
        return float(np.exp(rng.uniform(np.log(lo), np.log(hi))))
    return float(rng.uniform(lo, hi))


def configs(method: str):
    rng = np.random.default_rng([RNG_SEED, ord(method)])
    out = [dict(params={}, track={})]                       # hand-set defaults first
    track_space = dict(TRACK)
    if method == "C":
        track_space.pop("fb_scale")                         # C is a feedback tracker: fb_scale = 1
    for _ in range(N_CONFIGS - 1):
        p = {k: draw(rng, s) for k, s in SPACE[method].items()}
        t = {k: draw(rng, s) for k, s in track_space.items()}
        out.append(dict(params=p, track=t))
    return out


def make(method, cfg):
    prm = PARAMS[method](**cfg["params"], track=TrackGains(**cfg["track"]))
    return LAW[method](prm)


def fly(args):
    method, cfg, seed = args
    warnings.filterwarnings("ignore")
    t = time.time()
    r = run_catch(CampaignConfig(), make(method, cfg), seed)
    return dict(seed=seed, caught=r["caught"], aborted=r["aborted"], t_trigger=r["t_trigger"],
                prop=r["prop_used"], best=r["best_true_margin"], n_fail=r["n_fail"],
                solve_med=r["solve_med"], solve_p99=r["solve_p99"], wall=time.time() - t,
                margins=r.get("margins_true"))


def score(rows):
    c = np.mean([r["caught"] for r in rows])
    p = np.median([r["prop"] for r in rows])
    return float(c), float(p)


def main(method: str):
    OUT.mkdir(exist_ok=True)
    log = OUT / f"{method}_log.jsonl"
    done = {}
    if log.exists():                                         # resume
        for line in log.read_text().splitlines():
            e = json.loads(line)
            done.setdefault(e["config"], {})[e["seed"]] = e
    cfgs = configs(method)
    (OUT / f"{method}_configs.json").write_text(json.dumps(cfgs, indent=1))

    def run(idx, seeds, pool):
        todo = [s for s in seeds if s not in done.get(idx, {})]
        res = pool.map(fly, [(method, cfgs[idx], s) for s in todo])
        with log.open("a") as f:
            for r in res:
                r["config"] = idx
                f.write(json.dumps(r, default=float) + "\n")
                done.setdefault(idx, {})[r["seed"]] = r
        return [done[idx][s] for s in seeds]

    with Pool(2) as pool:
        s1 = []
        for i in range(len(cfgs)):
            rows = run(i, STAGE1, pool)
            c, p = score(rows)
            s1.append((i, c, p))
            print(f"{method} stage1 cfg {i:2d}: caught {c:.2f}  prop {p / 1e3:.1f} t", flush=True)
        top = sorted(s1, key=lambda x: (-x[1], x[2]))[:N_STAGE2]
        s2 = []
        for i, _, _ in top:
            rows = run(i, TUNE_SEEDS, pool)
            c, p = score(rows)
            s2.append((i, c, p))
            print(f"{method} stage2 cfg {i:2d}: caught {c:.3f}  prop {p / 1e3:.1f} t", flush=True)
    best = sorted(s2, key=lambda x: (-x[1], x[2]))[0]
    summary = dict(method=method, selected=best[0], tune_catch=best[1], tune_prop=best[2],
                   config=cfgs[best[0]], stage1=s1, stage2=s2, n_configs=len(cfgs))
    (OUT / f"{method}_selected.json").write_text(json.dumps(summary, indent=1, default=float))
    print("SELECTED", json.dumps(summary["config"]), best, flush=True)


if __name__ == "__main__":
    main(sys.argv[1])
