"""Chapter 19: the pre-registered test campaign (docs/preregistration.md, v1.0 + amendments).

Conditions:
  main          seeds 0 to 999, nominal everything                    (primary analysis, H1 and H2)
  geom_<k>_<lh> seeds 0 to 199, one Chapter 17 dimension at its low or high end
                (e_stab 0.05/0.3 m, stroke 0.5/2 m, t_c 1.5/5 s). S plans with the matching geometry;
                C and B keep their tuned (nominal) guidance; trigger and scoring use the new geometry.
  sps           seeds 0 to 199, standard GPS instead of RTK
  wind_<v>      seeds 0 to 199, steady wind fixed at v = 0, 5, 10, 15 m/s, random direction

The selected (tuned) configuration of each method is read from thesis/ch18/tuning/<m>_selected.json
and frozen here; this script never changes it. Every flight is appended to runs/<condition>.jsonl;
the script resumes if interrupted.

Run: python -m thesis.ch19.campaign main     (or: secondary, or a single condition name)
"""
from __future__ import annotations

import json
import platform
import sys
import time
import warnings
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from capture.envelope import Geometry
from simulator.campaign import CampaignConfig, Dispersions, run_catch
from simulator.config import GNSSModel, SimConfig
from thesis.ch18.tune import LAW, PARAMS, TrackGains

ROOT = Path(__file__).resolve().parent
RUNS = ROOT / "runs"
TUN = ROOT.parent / "ch18" / "tuning"
METHODS = "CBS"

GEOM_CORNERS = {"e_stab": (0.05, 0.3), "stroke": (0.5, 2.0), "t_c": (1.5, 5.0)}


def conditions():
    c = {"main": dict(seeds=list(range(1000)))}
    for k, (lo, hi) in GEOM_CORNERS.items():
        c[f"geom_{k}_lo"] = dict(seeds=list(range(200)), geom={k: lo})
        c[f"geom_{k}_hi"] = dict(seeds=list(range(200)), geom={k: hi})
    c["sps"] = dict(seeds=list(range(200)), sps=True)
    for v in (0, 5, 10, 15):
        c[f"wind_{v}"] = dict(seeds=list(range(200)), wind=float(v))
    return c


def selected(m):
    return json.loads((TUN / f"{m}_selected.json").read_text())["config"]


def build(m, cond):
    cfg = selected(m)
    prm = PARAMS[m](**cfg["params"], track=TrackGains(**cfg["track"]))
    geom = Geometry().with_(**cond.get("geom", {}))
    if m == "S":
        return LAW[m](prm, geom=geom)      # S plans with the geometry of the condition
    return LAW[m](prm)                      # C and B: tuned guidance unchanged


def campaign_config(cond):
    sim = SimConfig(gnss=GNSSModel.sps()) if cond.get("sps") else SimConfig()
    disp = Dispersions(wind_fixed=cond["wind"]) if "wind" in cond else Dispersions()
    geom = Geometry().with_(**cond.get("geom", {}))
    return CampaignConfig(sim=sim, disp=disp, geom=geom)


def fly(args):
    name, m, seed = args
    warnings.filterwarnings("ignore")
    cond = conditions()[name]
    t = time.time()
    r = run_catch(campaign_config(cond), build(m, cond), seed)
    return dict(cond=name, method=m, seed=seed, caught=r["caught"], aborted=r["aborted"],
                t_trigger=r["t_trigger"], prop=r["prop_used"], wind=r["wind"], best=r["best_true_margin"],
                n_solves=r["n_solves"], n_fail=r["n_fail"], solve_med=r["solve_med"], solve_p99=r["solve_p99"],
                margins=r.get("margins_true"), final_p=r["final_p"], final_v=r["final_v"],
                tilt=r["tilt_deg"], error=r.get("error"), wall=time.time() - t)


def run_condition(name, pool):
    RUNS.mkdir(exist_ok=True)
    f = RUNS / f"{name}.jsonl"
    done = set()
    if f.exists():
        for line in f.read_text().splitlines():
            e = json.loads(line)
            done.add((e["method"], e["seed"]))
    seeds = conditions()[name]["seeds"]
    # interleave methods so that a stopped run leaves balanced, paired data
    todo = [(name, m, s) for s in seeds for m in METHODS if (m, s) not in done]
    t0 = time.time()
    with f.open("a") as out:
        for i, r in enumerate(pool.imap(fly, todo, chunksize=1)):
            out.write(json.dumps(r, default=float) + "\n")
            out.flush()
            if (i + 1) % 60 == 0:
                print(f"{name}: {i + 1}/{len(todo)} flights, {time.time() - t0:.0f} s", flush=True)
    print(f"{name}: done", flush=True)


def main(which):
    names = list(conditions())
    if which == "main":
        names = ["main"]
    elif which == "secondary":
        names = [n for n in names if n != "main"]
    else:
        names = [which]
    (RUNS).mkdir(exist_ok=True)
    meta = RUNS / "meta.json"
    if not meta.exists():
        meta.write_text(json.dumps(dict(
            started=time.strftime("%Y-%m-%d %H:%M:%S %Z"), python=platform.python_version(),
            machine=platform.machine(), processor=platform.processor(), platform=platform.platform(),
            selected={m: selected(m) for m in METHODS}), indent=1))
    with Pool(2) as pool:
        for n in names:
            run_condition(n, pool)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "main")
