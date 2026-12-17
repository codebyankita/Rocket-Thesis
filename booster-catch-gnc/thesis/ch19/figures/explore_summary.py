"""Chapter 19, exploratory: summarise explore_delay.jsonl against the same seeds of the main campaign.
Writes thesis/ch19/ch19_explore_numbers.tex (macros \\Nqx...). Run: python -m thesis.ch19.figures.explore_summary
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from sim.report import write_macros

RUNS = Path(__file__).resolve().parents[1] / "runs"


def main():
    main_ = {(e["method"], e["seed"]): e for e in map(json.loads, (RUNS / "main.jsonl").read_text().splitlines())}
    ex = [json.loads(l) for l in (RUNS / "explore_delay.jsonl").read_text().splitlines()]
    N = {}
    for m in "BS":
        rows = [e for e in ex if e["method"] == m]
        seeds = [e["seed"] for e in rows]
        d = np.array([e["caught"] for e in rows], float)
        u = np.array([main_[(m, s)]["caught"] for s in seeds], float)
        c = np.array([main_[("C", s)]["caught"] for s in seeds], float)
        N[f"n{m}"] = len(rows)
        N[f"delay{m}"] = 100 * d.mean()
        N[f"nodelay{m}"] = 100 * u.mean()
        N[f"C{m}"] = 100 * c.mean()
        N[f"fails{m}"] = int(sum(e["n_fail"] for e in rows))
        if m == "S":
            from thesis.ch19.figures.make_ch19 import B_SEED, interval, paired_bootstrap
            bs = paired_bootstrap(d, c, lambda a, b: a.mean() - b.mean(), np.random.default_rng(B_SEED))
            N["dSC"] = 100 * (d.mean() - c.mean())
            N["dSClo"], N["dSChi"] = (100 * x for x in interval(bs))
    f2 = RUNS / "explore_delay_s02.jsonl"
    if f2.exists():
        rows = [json.loads(l) for l in f2.read_text().splitlines()]
        N["nSfast"] = len(rows)
        N["delaySfast"] = 100 * np.mean([e["caught"] for e in rows])
        N["nodelaySfast"] = 100 * np.mean([main_[("S", e["seed"])]["caught"] for e in rows])
        N["CSfast"] = 100 * np.mean([main_[("C", e["seed"])]["caught"] for e in rows])
        from thesis.ch19.figures.make_ch19 import B_SEED, interval, paired_bootstrap
        d2 = np.array([e["caught"] for e in rows], float)
        c2 = np.array([main_[("C", e["seed"])]["caught"] for e in rows], float)
        bs = paired_bootstrap(d2, c2, lambda a, b: a.mean() - b.mean(), np.random.default_rng(B_SEED))
        N["dSCfast"] = 100 * (d2.mean() - c2.mean())
        N["dSCfastlo"], N["dSCfasthi"] = (100 * x for x in interval(bs))
    write_macros(19, "Nqx", N, [(k, k, 1, 0 if (k.startswith(("nB", "nS", "fails"))) else 1) for k in N],
                 stem="ch19_explore_numbers")
    print(N)


if __name__ == "__main__":
    main()
