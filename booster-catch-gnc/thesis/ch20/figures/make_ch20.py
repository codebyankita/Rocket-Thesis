"""Chapter 20: C++ guidance core (cpp/catch_core.hpp) checked against the Python reference, and
timing of one 100 Hz cycle of guidance law C in Python and in C++ on this cloud machine.
Solver times for B and S come from the Chapter 15 measurements (Chapter 18 tuning logs).
Run: python -m thesis.ch20.figures.make_ch20
"""
from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from control.allocation import W_ATT, allocate_pinv_clip, effectiveness
from guidance.catch_classical import Poly
from simulator.campaign import Tracker, TrackGains
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(20)
ROOT = Path(__file__).resolve().parents[3]
CPP = ROOT / "cpp"
YZ = np.c_[1.4 * np.cos(np.radians([90, 210, 330])), 1.4 * np.sin(np.radians([90, 210, 330]))]


def build():
    exe = CPP / "bench"
    subprocess.run(["g++", "-O2", "-std=c++17", "-Wall", "-Wextra", str(CPP / "bench.cpp"), "-o", str(exe)], check=True)
    return exe


def vectors(n=300, seed=20):
    rng = np.random.default_rng(seed)
    lines, ref = [], []
    f = lambda a: " ".join(repr(float(x)) for x in np.ravel(a))
    for _ in range(n):
        # quintic
        t0, t1 = rng.uniform(0, 10), rng.uniform(12, 24)
        p0, v0, a0 = rng.normal(0, [500, 50, 50]), rng.normal(0, [40, 5, 5]), rng.normal(0, 2, 3)
        pf, vf = np.array([1.8, 0, 0]), np.array([-0.2, 0, 0])
        te = rng.uniform(t0, t1 + 3)
        P = Poly(t0, p0, v0, a0, t1, pf, vf)
        lines.append(f"Q {f(t0)} {f(p0)} {f(v0)} {f(a0)} {f(t1)} {f(pf)} {f(vf)} {f(te)}")
        ref.append(np.concatenate(P(te)))
        # tracker
        g = TrackGains(fb_scale=float(rng.choice([0.0, 1.0])))
        T = Tracker(g)
        T.integ, T.d_hat = rng.normal(0, 3, 3), rng.normal(0, 0.5, 3)
        integ0 = T.integ.copy()
        pr, vr, ar, ph, vh = (rng.normal(0, s, 3) for s in (20, 5, 1, 20, 5))
        m, dt = rng.uniform(1.5e5, 3e5), 0.01
        lines.append(f"T {f(T.kp)} {f(T.kd)} {f(T.ki)} {f(g.fb_scale)} {f(T.tan_tilt)} {f(integ0)} {f(T.d_hat)} "
                     f"{f(pr)} {f(vr)} {f(ar)} {f(ph)} {f(vh)} {f(m)} {f(dt)}")
        F = T.command(pr, vr, ar, ph, vh, m, dt)
        ref.append(np.concatenate([F, T.integ]))
        # allocation
        d = np.r_[rng.uniform(2e6, 6e6), rng.normal(0, 1e5, 2), rng.normal(0, 3e5, 3)]
        x = allocate_pinv_clip(effectiveness(YZ, 25.0), d, 0.4 * 2452e3, 2452e3, np.tan(np.radians(15)), np.ones(3), W=W_ATT)
        lines.append(f"A {f(YZ)} 25.0 2452000.0 25.0 {f(d)} {f(0.4 * 2452e3)} {f(np.tan(np.radians(15)))}")
        ref.append(x)
    return "\n".join(lines) + "\n", ref


def py_cycle():
    """The same 100 Hz cycle as bench.cpp time_mode, in Python."""
    P = Poly(0.0, np.array([1200.0, 30, -20]), np.array([-60.0, 1, 0.5]), np.array([2.0, 0, 0]), 23.0,
             np.array([1.8, 0, 0]), np.array([-0.2, 0, 0]))
    T = Tracker(TrackGains())
    Bm = effectiveness(YZ, 25.0)
    p, v = np.array([1200.0, 30, -20]), np.array([-60.0, 1, 0.5])
    ts = []
    for k in range(20000):
        t = 0.01 * (k % 2500)
        a = time.perf_counter()
        if k % 100 == 0:
            pr, vr, ar = P(t)
            P = Poly(t, pr, vr, ar, 23.0, np.array([1.8, 0, 0]), np.array([-0.2, 0, 0]))
        pr, vr, ar = P(t)
        T.update_dob(ar, ar, 0.01)
        F = T.command(pr, vr, ar, p, v, 2.0e5, 0.01)
        d = np.r_[np.linalg.norm(F), 0, 0, 1e5, 2e5, -1e5]
        allocate_pinv_clip(Bm, d, 0.4 * 2452e3, 2452e3, np.tan(np.radians(15)), np.ones(3), W=W_ATT)
        ts.append(time.perf_counter() - a)
    ts = np.array(ts) * 1e6
    return dict(median_us=float(np.median(ts)), p99_us=float(np.percentile(ts, 99)), max_us=float(ts.max()))


def main():
    exe = build()
    txt, ref = vectors()
    out1 = subprocess.run([str(exe)], input=txt, capture_output=True, text=True, check=True).stdout
    out2 = subprocess.run([str(exe)], input=txt, capture_output=True, text=True, check=True).stdout
    rows = [np.array(l.split()[1:], float) for l in out1.strip().splitlines()]
    err = max(float(np.max(np.abs(r - q) / (np.abs(q) + 1.0))) for r, q in zip(rows, ref))
    N = dict(nCases=len(ref), maxRelErr=err, deterministic="yes" if out1 == out2 else "no")
    cpp = json.loads(subprocess.run([str(exe), "time", "1000000"], capture_output=True, text=True, check=True).stdout)
    py = py_cycle()
    N.update(cppMed=cpp["median_us"], cppP=cpp["p99_us"], cppPf=cpp["p9999_us"], cppMax=cpp["max_us"],
             pyMed=py["median_us"], pyP=py["p99_us"], pyMax=py["max_us"], speedup=py["median_us"] / cpp["median_us"],
             binKB=exe.stat().st_size / 1024)
    N["errExp"] = float(np.floor(np.log10(err))) if err > 0 else -16.0
    # guidance solves (Chapter 15 measurements)
    f15 = ROOT / "thesis/ch15/figures/out/ch15_numbers_full.json"
    g = json.loads(f15.read_text())["timings"]["guidance"] if f15.exists() else {}
    for m in "BS":
        if m in g:
            N[f"solve{m}Med"], N[f"solve{m}P"] = 1e3 * g[m]["med"], 1e3 * g[m]["p99"]
            N[f"solve{m}Worst"], N[f"period{m}"] = 1e3 * g[m]["worst"], g[m]["period"]
        else:
            N[f"solve{m}Med"] = N[f"solve{m}P"] = N[f"solve{m}Worst"] = "pending"; N[f"period{m}"] = "--"
    fig, ax = plt.subplots(figsize=(W * 0.62, 2.5))
    labels, vals, cols = ["C cycle\nC++", "C cycle\nPython"], [cpp["median_us"], py["median_us"]], [C1, C2]
    for m, col in (("B", C3), ("S", C4)):
        if m in g:
            labels.append(f"{m} solve\nPython+Clarabel"); vals.append(1e6 * g[m]["med"]); cols.append(col)
    ax.bar(range(len(vals)), vals, color=cols)
    ax.axhline(1e4, color=INK2, ls="--", lw=0.8); ax.text(len(vals) - 0.5, 1.15e4, "10 ms (100 Hz)", fontsize=7, ha="right")
    ax.set_yscale("log"); ax.set_xticks(range(len(vals))); ax.set_xticklabels(labels, fontsize=6.5)
    ax.set(ylabel="Median time ($\\mu$s)", title="Computation time on the cloud machine")
    fig.tight_layout()
    save(fig, 20, "fig20_timing")
    spec = []
    for k, v in N.items():
        nd = 2 if k in ("cppMed", "cppP") else (0 if k in ("nCases", "errExp", "binKB", "cppMax", "pyMax", "cppPf", "pyMed", "pyP", "speedup") else 1)
        spec.append((k, k, 1, nd))
    write_macros(20, "Nrt", N, spec)
    (OUT / "ch20_full.json").write_text(json.dumps(dict(N=N, cpp=cpp, py=py), indent=1, default=str))
    print(json.dumps(N, indent=1, default=str))


if __name__ == "__main__":
    main()
