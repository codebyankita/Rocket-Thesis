"""Chapter 19, exploratory diagnosis (A10): is S's strong-wind weakness its weak position feedback near the
end? Development seeds 300000-300039, steady wind 15 m/s: selected S vs S with full tracker feedback
(fb_scale = 1) vs S with a short freeze (2 s). Diagnosis only; not tuned, not run on test seeds.
Run: python -m thesis.ch19.diag_wind_fb
"""
from __future__ import annotations

import json
import warnings
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from simulator.campaign import run_catch
from thesis.ch18.tune import LAW, PARAMS, TrackGains
from thesis.ch19.campaign import campaign_config, selected

OUT = Path(__file__).resolve().parent / "runs" / "diag_wind_fb.json"
VAR = {"fb1": lambda p, t: (p, replace(t, fb_scale=1.0)), "freeze2": lambda p, t: (replace(p, freeze=2.0), t)}


def fly(args):
    v, seed = args
    warnings.filterwarnings("ignore")
    cfg = selected("S")
    tr = TrackGains(**cfg["track"])
    prm = PARAMS["S"](**cfg["params"], track=tr)
    prm, tr = VAR[v](prm, tr)
    prm = replace(prm, track=tr)
    r = run_catch(campaign_config({"wind": 15.0}), LAW["S"](prm), seed)
    return dict(v=v, seed=seed, caught=bool(r["caught"]), fails=r["n_fail"], best=float(r["best_true_margin"]))


if __name__ == "__main__":
    with Pool(2) as pool:
        res = pool.map(fly, [(v, s) for v in VAR for s in range(300000, 300040)])
    summ = {v: dict(caught=float(np.mean([r["caught"] for r in res if r["v"] == v])),
                    best_med=float(np.median([r["best"] for r in res if r["v"] == v])),
                    fails=int(sum(r["fails"] for r in res if r["v"] == v))) for v in VAR}
    OUT.write_text(json.dumps(dict(summary=summ, flights=res), indent=1))
    print(json.dumps(summ, indent=1))
