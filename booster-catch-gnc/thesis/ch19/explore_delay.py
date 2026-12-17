"""Chapter 19, EXPLORATORY (not pre-registered): effect of computation delay.
The campaign simulator applies a new guidance plan at the instant it is requested. Here each new plan of
B and S is held back for a fixed delay close to its measured 99th-percentile solve time on the cloud
machine (B 0.17 s, S 0.6 s); until then the previous plan is flown. Seeds 0-199, nominal conditions,
compared with the same seeds of the main campaign.
Run: python -m thesis.ch19.explore_delay [p99|s02]
"""
from __future__ import annotations

import json
import time
import warnings
from multiprocessing import Pool
from pathlib import Path

from simulator.campaign import run_catch
from thesis.ch19.campaign import build, campaign_config

import sys

RUNS = Path(__file__).resolve().parent / "runs"
# default run: B 0.17 s and S 0.6 s (about their p99 solve times); "s02": S only, 0.2 s (about its median)
DELAYS = {"p99": {"B": 0.17, "S": 0.6}, "s02": {"S": 0.2}}
VARIANT = sys.argv[1] if __name__ == "__main__" and len(sys.argv) > 1 else "p99"
DELAY = DELAYS[VARIANT]
OUT = RUNS / ("explore_delay.jsonl" if VARIANT == "p99" else f"explore_delay_{VARIANT}.jsonl")


def delayed(g, delay):
    """Wrap a guidance object so that each plan made in update() takes effect `delay` seconds later."""
    orig = g.update
    state = dict(pending=None, ready=None)

    def update(est):
        if state["pending"] is not None and est.t >= state["ready"]:
            g.plan, state["pending"] = state["pending"], None
        old = g.plan
        n0 = g.n_solves
        orig(est)
        if g.n_solves > n0 and g.plan is not old:          # a new plan was made now
            state["pending"], state["ready"] = g.plan, est.t + delay
            g.plan = old
    g.update = update
    return g


def fly(args):
    m, seed = args
    warnings.filterwarnings("ignore")
    cond = {}
    t = time.time()
    r = run_catch(campaign_config(cond), delayed(build(m, cond), DELAY[m]), seed)
    return dict(method=m, seed=seed, caught=r["caught"], aborted=r["aborted"], prop=r["prop_used"],
                n_fail=r["n_fail"], wall=time.time() - t)


def main():
    done = set()
    if OUT.exists():
        done = {(e["method"], e["seed"]) for e in map(json.loads, OUT.read_text().splitlines())}
    todo = [(m, s) for s in range(200) for m in DELAY if (m, s) not in done]
    with Pool(2) as pool, OUT.open("a") as f:
        for i, r in enumerate(pool.imap(fly, todo, chunksize=1)):
            f.write(json.dumps(r, default=float) + "\n"); f.flush()
            if (i + 1) % 40 == 0:
                print(f"{i + 1}/{len(todo)}", flush=True)


if __name__ == "__main__":
    main()
