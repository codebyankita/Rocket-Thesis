"""Chapter 19, EXPLORATORY (not pre-registered, amendment A9): a faster S.
Step 1 (development seeds 300000-300049, no delay): compare the selected S with variants that do fewer
SCvx iterations per re-plan, and record their solve times. Step 2 (test seeds 0-199): fly the chosen fast
variant with each plan delayed by its own measured 99th-percentile solve time, and compare with C.
Run: python -m thesis.ch19.explore_fast dev | test <variant> <delay> [n_seeds]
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
from thesis.ch19.explore_delay import delayed

RUNS = Path(__file__).resolve().parent / "runs"
VARIANTS = {"sel": {}, "it2": dict(iters=2), "it1": dict(iters=1)}


def build_s(variant):
    cfg = selected("S")
    prm = PARAMS["S"](**cfg["params"], track=TrackGains(**cfg["track"]))
    return LAW["S"](replace(prm, **VARIANTS[variant]))


def fly(args):
    variant, seed, delay = args
    warnings.filterwarnings("ignore")
    g = build_s(variant)
    if delay > 0:
        g = delayed(g, delay)
    t = time.time()
    r = run_catch(campaign_config({}), g, seed)
    return dict(variant=variant, seed=seed, delay=delay, caught=r["caught"], aborted=r["aborted"],
                prop=r["prop_used"], n_fail=r["n_fail"], solve_med=r["solve_med"], solve_p99=r["solve_p99"],
                best=r["best_true_margin"], wall=time.time() - t,
                replan_times=[float(x) for x in g.solve_times[1:]])   # in-flight re-plans (first plan excluded)


def run(todo, out):
    done = set()
    if out.exists():
        done = {(e["variant"], e["seed"], e["delay"]) for e in map(json.loads, out.read_text().splitlines())}
    todo = [t for t in todo if t not in done]
    with Pool(2) as pool, out.open("a") as f:
        for i, r in enumerate(pool.imap(fly, todo, chunksize=1)):
            f.write(json.dumps(r, default=float) + "\n"); f.flush()
            if (i + 1) % 20 == 0:
                print(f"{i + 1}/{len(todo)}", flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "dev":
        run([(v, s, 0.0) for s in range(300000, 300050) for v in VARIANTS], RUNS / "explore_fast_dev.jsonl")
    else:
        v, delay = sys.argv[2], float(sys.argv[3])
        hi = int(sys.argv[4]) if len(sys.argv) > 4 else 200      # final review: extended to all 1000 test seeds
        run([(v, s, delay) for s in range(hi)], RUNS / "explore_fast_test.jsonl")
