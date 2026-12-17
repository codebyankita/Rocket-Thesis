"""Chapter 19, exploratory (A10): summarise the strong-wind diagnosis and the soft-limit fix.
Writes thesis/ch19/ch19_wind_numbers.tex (macros \\Nqw...). Run: python -m thesis.ch19.figures.explore_wind_summary
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from sim.report import write_macros
from thesis.ch19.figures.make_ch19 import B_SEED, interval, paired_bootstrap

RUNS = Path(__file__).resolve().parents[1] / "runs"


def main():
    N = {}
    d = json.loads((RUNS / "diag_wind.json").read_text())["summary"]
    N.update(diagFlights=d["n_flights"], diagCalls=d["n_calls"], diagFails=d["n_fail"],
             diagInfeasible=d["fail_status"].get("infeasible", 0), diagOver=d["fail_start_over_limit"],
             diagTiltOver=d["fail_tilt_over"], diagOkOver=d["ok_start_over_limit"])
    dev = [json.loads(l) for l in (RUNS / "explore_wind_dev.jsonl").read_text().splitlines()]
    for w, wk in ((15.0, "Strong"), (None, "Nom")):
        for soft, sk in ((False, "Sel"), (True, "Soft")):
            r = [e for e in dev if e["soft"] == soft and e["wind"] == w]
            N[f"dev{wk}{sk}Caught"] = 100 * np.mean([e["caught"] for e in r])
            N[f"dev{wk}{sk}Fails"] = int(sum(e["n_fail"] for e in r))
    N["devN"] = len([e for e in dev if not e["soft"] and e["wind"] == 15.0])
    fb = json.loads((RUNS / "diag_wind_fb.json").read_text())["summary"]
    N["fbOneCaught"], N["freezeTwoCaught"] = 100 * fb["fb1"]["caught"], 100 * fb["freeze2"]["caught"]
    # test seeds: soft S vs selected S and C from the pre-registered runs on the same seeds
    test = [json.loads(l) for l in (RUNS / "explore_wind_test.jsonl").read_text().splitlines()]
    for w, src, wk in ((15.0, "wind_15.jsonl", "Strong"), (None, "main.jsonl", "Nom")):
        ref = {(e["method"], e["seed"]): e for e in map(json.loads, (RUNS / src).read_text().splitlines())}
        r = sorted([e for e in test if e["wind"] == w], key=lambda e: e["seed"])
        s = np.array([e["caught"] for e in r], float)
        s0 = np.array([ref[("S", e["seed"])]["caught"] for e in r], float)
        c = np.array([ref[("C", e["seed"])]["caught"] for e in r], float)
        bs = paired_bootstrap(s, s0, lambda a, b: a.mean() - b.mean(), np.random.default_rng(B_SEED))
        N[f"test{wk}Soft"], N[f"test{wk}Sel"], N[f"test{wk}C"] = 100 * s.mean(), 100 * s0.mean(), 100 * c.mean()
        N[f"test{wk}d"] = 100 * (s.mean() - s0.mean())
        N[f"test{wk}dlo"], N[f"test{wk}dhi"] = (100 * x for x in interval(bs))
        N[f"test{wk}SoftFails"] = int(sum(e["n_fail"] for e in r))
        N[f"test{wk}SelFails"] = int(sum(ref[("S", e["seed"])]["n_fail"] for e in r))
        N[f"test{wk}N"] = len(r)
    ints = ("diag", "Fails", "devN", "N")
    spec = [(k, k, 1, 0 if (k.startswith("diag") or k.endswith(("Fails", "N"))) else 1) for k in N]
    write_macros(19, "Nqw", N, spec, stem="ch19_wind_numbers")
    print(json.dumps({k: round(float(v), 2) for k, v in N.items()}, indent=0))


if __name__ == "__main__":
    main()
