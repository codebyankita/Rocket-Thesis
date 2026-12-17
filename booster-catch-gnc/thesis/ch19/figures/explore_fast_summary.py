"""Chapter 19, exploratory (A9): summarise the faster-S runs.
Writes thesis/ch19/ch19_fast_numbers.tex (macros \\Nqf...). Run: python -m thesis.ch19.figures.explore_fast_summary
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from sim.report import write_macros
from thesis.ch19.figures.make_ch19 import B_SEED, interval, paired_bootstrap

RUNS = Path(__file__).resolve().parents[1] / "runs"
NAME = {("sel", 0.15): "SelLate", ("it1", 0.05): "OneLate", ("it1", 0.0): "OneNow"}


def main():
    main_ = {(e["method"], e["seed"]): e for e in map(json.loads, (RUNS / "main.jsonl").read_text().splitlines())}
    N = {}
    dev = [json.loads(l) for l in (RUNS / "explore_fast_dev.jsonl").read_text().splitlines()]
    for v, key in (("sel", "Sel"), ("it2", "Two"), ("it1", "One")):
        r = [e for e in dev if e["variant"] == v]
        t = np.concatenate([e["replan_times"] for e in r])
        N[f"dev{key}Caught"] = 100 * np.mean([e["caught"] for e in r])
        N[f"dev{key}Med"], N[f"dev{key}P"], N[f"dev{key}Max"] = (1e3 * x for x in np.percentile(t, [50, 99, 100]))
    N["devN"] = len([e for e in dev if e["variant"] == "sel"])
    test = [json.loads(l) for l in (RUNS / "explore_fast_test.jsonl").read_text().splitlines()]
    for (v, d), key in NAME.items():
        r = sorted([e for e in test if e["variant"] == v and abs(e["delay"] - d) < 1e-9 and e["seed"] < 200],
                   key=lambda e: e["seed"])
        s = np.array([e["caught"] for e in r], float)
        c = np.array([main_[("C", e["seed"])]["caught"] for e in r], float)
        bs = paired_bootstrap(s, c, lambda a, b: a.mean() - b.mean(), np.random.default_rng(B_SEED))
        t = np.concatenate([e["replan_times"] for e in r])
        N[f"{key}Caught"] = 100 * s.mean()
        N[f"{key}dSC"] = 100 * (s.mean() - c.mean())
        N[f"{key}dSClo"], N[f"{key}dSChi"] = (100 * x for x in interval(bs))
        N[f"{key}Med"], N[f"{key}P"], N[f"{key}Max"] = (1e3 * x for x in np.percentile(t, [50, 99, 100]))
        N[f"{key}Fails"] = int(sum(e["n_fail"] for e in r))
        N[f"{key}N"] = len(r)
    # final review: selected S with 0.15 s delay on all 1000 test seeds, against the main campaign
    r = sorted([e for e in test if e["variant"] == "sel" and abs(e["delay"] - 0.15) < 1e-9], key=lambda e: e["seed"])
    s_ = np.array([e["caught"] for e in r], float)
    c_ = np.array([main_[("C", e["seed"])]["caught"] for e in r], float)
    s0 = np.array([main_[("S", e["seed"])]["caught"] for e in r], float)
    for key, ref in (("AllSC", c_), ("AllSS", s0)):
        bs = paired_bootstrap(s_, ref, lambda a, b: a.mean() - b.mean(), np.random.default_rng(B_SEED))
        N[f"{key}d"] = 100 * (s_.mean() - ref.mean())
        N[f"{key}dlo"], N[f"{key}dhi"] = (100 * x for x in interval(bs))
    N["AllN"], N["AllCaught"], N["AllC"], N["AllS"] = len(r), 100 * s_.mean(), 100 * c_.mean(), 100 * s0.mean()
    N["CCaught"] = 100 * np.mean([main_[("C", s)]["caught"] for s in range(200)])
    N["SCaught"] = 100 * np.mean([main_[("S", s)]["caught"] for s in range(200)])
    spec = [(k, k, 1, 0 if k.endswith(("Med", "P", "Max", "Fails", "N")) else 1) for k in N]
    write_macros(19, "Nqf", N, spec, stem="ch19_fast_numbers")
    print(json.dumps({k: round(float(v), 2) for k, v in N.items()}, indent=0))


if __name__ == "__main__":
    main()
