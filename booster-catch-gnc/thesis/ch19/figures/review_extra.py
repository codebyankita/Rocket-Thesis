"""Chapter 19, additional analyses requested by the final review (exploratory, from the saved main campaign):
(1) propellant ratio S/C on the flights that both laws caught (removes the effect of aborted flights, which
    burn until the end of the window); (2) how often the roll limit was close to binding; (3) the observed
    share of disagreeing flights and the half-width of the d(S,C) interval, against the planning assumption.
Writes thesis/ch19/ch19_review_numbers.tex (macros \\Nqr...). Run: python -m thesis.ch19.figures.review_extra
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from sim.report import write_macros
from thesis.ch19.figures.make_ch19 import B_SEED, interval

RUNS = Path(__file__).resolve().parents[1] / "runs"


def main():
    R = [json.loads(l) for l in (RUNS / "main.jsonl").read_text().splitlines()]
    by = {(r["method"], r["seed"]): r for r in R}
    seeds = sorted({r["seed"] for r in R})
    N = {}
    both = [s for s in seeds if by[("S", s)]["caught"] and by[("C", s)]["caught"]]
    rat = np.array([by[("S", s)]["prop"] / by[("C", s)]["prop"] for s in both])
    rng = np.random.default_rng(B_SEED)
    bs = np.array([np.median(rat[rng.integers(0, len(rat), len(rat))]) for _ in range(10_000)])
    N["bothN"] = len(both)
    N["bothRatio"] = float(np.median(rat))
    N["bothRatioLo"], N["bothRatioHi"] = interval(bs)
    ro = np.array([r["margins"]["roll"] for r in R if r.get("margins")])
    N["rollMed"] = 100 * float(np.median(ro))
    N["rollBinding"] = 100 * float(np.mean(ro < 0.05))
    c = {m: np.array([by[(m, s)]["caught"] for s in seeds], float) for m in "CBS"}
    N["discSC"] = 100 * float(np.mean(c["S"] != c["C"]))
    N["discSB"] = 100 * float(np.mean(c["S"] != c["B"]))
    res = json.loads((Path(__file__).resolve().parent / "out" / "ch19_results.json").read_text())
    N["halfSC"] = 100 * (res["dSC"][2] - res["dSC"][1]) / 2
    spec = [(k, k, 1, 3 if k.startswith("bothRatio") else (0 if k == "bothN" else 1)) for k in N]
    write_macros(19, "Nqr", N, spec, stem="ch19_review_numbers")
    print(json.dumps(N, indent=0, default=float))


if __name__ == "__main__":
    main()
