"""Chapter 19, EXPLORATORY (not pre-registered, amendment A10): S in strong wind.
Diagnosis (diag_wind.py): most failed S solves at 15 m/s are infeasible because the start state of the
plan is already beyond the planner's hard tilt (or rate) limit. Fix tried: make the tilt and rate limits
soft (L1 slack with a large weight, SCvxParams.soft_state). Everything else is the selected S.
Run: python -m thesis.ch19.explore_wind dev | test
"""
from __future__ import annotations

import json
import sys
import time
import warnings
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

from simulator.campaign import run_catch
from thesis.ch18.tune import LAW, PARAMS, TrackGains
from thesis.ch19.campaign import campaign_config, selected

RUNS = Path(__file__).resolve().parent / "runs"


def build_s(soft):
    cfg = selected("S")
    prm = PARAMS["S"](**cfg["params"], track=TrackGains(**cfg["track"]))
    return LAW["S"](replace(prm, soft_state=soft))


def fly(args):
    soft, cond, seed = args
    warnings.filterwarnings("ignore")
    g = build_s(soft)
    c = {"wind": cond} if cond is not None else {}
    t = time.time()
    r = run_catch(campaign_config(c), g, seed)
    return dict(soft=soft, wind=cond, seed=seed, caught=r["caught"], aborted=r["aborted"], prop=r["prop_used"],
                n_fail=r["n_fail"], n_solves=r["n_solves"], best=r["best_true_margin"], wall=time.time() - t)


def run(todo, out):
    done = set()
    if out.exists():
        done = {(e["soft"], e["wind"], e["seed"]) for e in map(json.loads, out.read_text().splitlines())}
    todo = [t for t in todo if t not in done]
    with Pool(2) as pool, out.open("a") as f:
        for i, r in enumerate(pool.imap(fly, todo, chunksize=1)):
            f.write(json.dumps(r, default=float) + "\n"); f.flush()
            if (i + 1) % 20 == 0:
                print(f"{i + 1}/{len(todo)}", flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "dev":   # 15 m/s and nominal (random 0-10 m/s), selected vs soft
        todo = [(soft, w, s) for s in range(300000, 300040) for w in (15.0, None) for soft in (False, True)]
        run(todo, RUNS / "explore_wind_dev.jsonl")
    else:                      # soft S on the test seeds: 15 m/s and nominal
        todo = [(True, w, s) for w in (15.0, None) for s in range(200)]
        run(todo, RUNS / "explore_wind_test.jsonl")
