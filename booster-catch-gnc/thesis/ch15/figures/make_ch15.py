"""Chapter 15 figures and numbers:
(1) triple-redundant sensor voting with fault detection and isolation;
(2) a rate-monotonic schedulability check using measured execution times of this thesis's own
    flight-software pieces (Python, cloud machine; orders of magnitude only).
Run: python -m thesis.ch15.figures.make_ch15
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(15)
ROOT = Path(__file__).resolve().parents[3]


# ---------------------------------------------------------------- (1) voting and FDIR ------
def voting(seed=15, T=20.0, dt=0.01):
    """Three rate sensors; channel 2 sticks at 5 s, channel 3 drifts from 12 s.
    Schemes: average; median; median + FDIR (naive: with two channels left it compares each with
    their mean, so it cannot tell which one is wrong); median + FDIR + analytic redundancy (with two
    channels left, a noisier model-based estimate of the rate is the third opinion)."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, T, dt)
    truth = 0.05 * np.sin(0.4 * t)
    noise = 1e-3
    ch = truth[None, :] + rng.normal(0, noise, (3, len(t)))
    ch[1, t >= 5.0] = ch[1, np.searchsorted(t, 5.0)]
    ch[2] += np.where(t >= 12.0, 0.004 * (t - 12.0), 0.0)
    model = truth + rng.normal(0, 5 * noise, len(t))                 # independent, noisier estimate [A]
    thr, n_conf = 6 * noise, 20

    def fdir(use_model):
        ok = np.ones(3, bool); cnt = np.zeros(3, int); out = np.empty(len(t)); t_iso = [np.nan] * 3
        for k in range(len(t)):
            good = ch[ok, k]
            if ok.sum() >= 3:
                ref, tol = np.median(good), thr
            elif use_model:
                ref, tol = model[k], thr + 3 * 5 * noise           # wider band: the model is noisier
            else:
                ref, tol = good.mean(), thr / 2
            for i in range(3):
                if ok[i]:
                    cnt[i] = cnt[i] + 1 if abs(ch[i, k] - ref) > tol else 0
                    if cnt[i] >= n_conf and ok.sum() > 1:
                        ok[i] = False; t_iso[i] = t[k]
            good = ch[ok, k]
            out[k] = np.median(good) if len(good) >= 3 else good.mean()
        return out, t_iso

    naive, iso_n = fdir(False)
    ar, iso_a = fdir(True)
    err = {"average": ch.mean(0) - truth, "median": np.median(ch, 0) - truth,
           "median + FDIR (naive)": naive - truth, "median + FDIR + model": ar - truth}
    return t, err, (iso_n, iso_a), thr


# ---------------------------------------------------------------- (2) timing ---------------
def bench(fn, n=2000):
    for _ in range(50):
        fn()
    ts = []
    for _ in range(n):
        a = time.perf_counter(); fn(); ts.append(time.perf_counter() - a)
    return float(np.median(ts)), float(np.percentile(ts, 99))


def timings():
    from capture.envelope import Geometry
    from control.allocation import W_ATT, allocate_pinv_clip, effectiveness
    from nav.eskf_gnss_bias import ESKF
    from nav.imu import HG1700
    from simulator.campaign import envelope_margins
    f = ESKF(HG1700, np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), gnss_bias=(0.02, 30.0))
    fm, wm = np.array([9.8, 0.01, 0.0]), np.array([0.001, 0.0, 0.002])
    nav = bench(lambda: f.propagate(fm, wm, 0.01))
    upd = bench(lambda: f.gnss_pos(np.array([0.01, 0.0, 0.0]), 0.005), n=500)
    ang = np.radians([90.0, 210.0, 330.0])
    yz = np.c_[1.4 * np.cos(ang), 1.4 * np.sin(ang)]
    Bm = effectiveness(yz, 25.0)
    d = np.array([3.2e6, 0, 0, 1e5, 2e5, -1e5])
    alloc = bench(lambda: allocate_pinv_clip(Bm, d, 0.4 * 2452e3, 2452e3, np.tan(np.radians(15)), np.ones(3), W=W_ATT))
    g = Geometry()
    trig = bench(lambda: envelope_margins(np.array([1.8, 0.1, 0.0]), np.array([-0.2, 0, 0]), np.array([1.0, 0, 0, 0]),
                                          np.zeros(3), g), n=1000)
    # guidance solves from the Chapter 18 tuning logs (selected configurations, 200 tuning flights)
    sol = {}
    for m in "BS":
        f_sel = ROOT / f"thesis/ch18/tuning/{m}_selected.json"
        if not f_sel.exists():
            continue
        s = json.loads(f_sel.read_text())
        rows = [json.loads(l) for l in (ROOT / f"thesis/ch18/tuning/{m}_log.jsonl").read_text().splitlines()]
        rows = [r for r in rows if r["config"] == s["selected"]]
        period = s["config"]["params"].get("replan_dt", 1.0 if m == "B" else 2.0)
        sol[m] = dict(med=float(np.median([r["solve_med"] for r in rows])),
                      p99=float(np.median([r["solve_p99"] for r in rows])),
                      worst=float(max(r["solve_p99"] for r in rows)), period=float(period))
    return dict(nav=nav, gnss=upd, alloc=alloc, trigger=trig, guidance=sol)


def main():
    N = {}
    t, err, t_iso, thr = voting()
    for k, key in (("average", "Avg"), ("median", "Med"), ("median + FDIR (naive)", "Fdir"), ("median + FDIR + model", "Ar")):
        e = err[k]
        N[f"err{key}Max"] = 1e3 * float(np.max(np.abs(e)))
        N[f"err{key}End"] = 1e3 * float(np.abs(e[-1]))
    (iso_n, iso_a) = t_iso
    N["isoTwo"] = iso_a[1]
    N["isoThreeAr"] = iso_a[2]
    N["isoOneNaive"] = iso_n[0] if not np.isnan(iso_n[0]) else -1.0
    N["isoThreeNaive"] = iso_n[2] if not np.isnan(iso_n[2]) else -1.0
    fig, ax = plt.subplots(figsize=(W * 0.62, 2.6))
    for (k, e), col in zip(err.items(), (C2, C1, C4, C3)):
        ax.plot(t, 1e3 * e, color=col, lw=0.9, label=k)
    for x in (5.0, 12.0):
        ax.axvline(x, color=INK2, ls=":", lw=0.8)
    ax.text(5.1, 18, "ch. 2 sticks", fontsize=7); ax.text(12.1, 18, "ch. 3 drifts", fontsize=7)
    ax.set(xlabel="Time (s)", ylabel="Rate error (mrad/s)", ylim=(-25, 25), title="Voting three rate sensors")
    ax.legend(fontsize=7, loc="lower left")
    fig.tight_layout()
    save(fig, 15, "fig15_voting")

    tm = timings()
    N.update(navMed=1e6 * tm["nav"][0], navP=1e6 * tm["nav"][1], gnssMed=1e6 * tm["gnss"][0],
             allocMed=1e6 * tm["alloc"][0], allocP=1e6 * tm["alloc"][1], trigMed=1e6 * tm["trigger"][0],
             trigP=1e6 * tm["trigger"][1])
    # utilisation of a 100 Hz core loop (nav + allocation + trigger), with p99 times
    c100 = tm["nav"][1] + tm["alloc"][1] + tm["trigger"][1]
    U_core = c100 / 0.01
    N["Ucore"] = 100 * U_core
    tasks = [("100 Hz loop", c100, 0.01)]
    for m, v in tm["guidance"].items():
        N[f"solve{m}Med"] = 1e3 * v["med"]
        N[f"solve{m}P"] = 1e3 * v["p99"]
        N[f"solve{m}Worst"] = 1e3 * v["worst"]
        N[f"period{m}"] = v["period"]
        N[f"U{m}"] = 100 * v["p99"] / v["period"]
        N[f"Uw{m}"] = 100 * v["worst"] / v["period"]
        tasks.append((f"guidance {m}", v["p99"], v["period"]))
    for m in "BS":                       # guidance not tuned yet: placeholders, regenerated later
        if m not in tm["guidance"]:
            for k in ("Med", "P", "Worst"):
                N[f"solve{m}{k}"] = "pending"
            N[f"period{m}"] = "--"
            N[f"U{m}"] = N[f"Uw{m}"] = "--"
    n = 2
    N["llBound"] = 100 * n * (2 ** (1 / n) - 1)
    for m in "BS":
        N[f"Utot{m}"] = N["Ucore"] + N[f"U{m}"] if m in tm["guidance"] else "--"
    write_macros(15, "Ni", N, [(k, k, 1, 1) for k in N])
    (OUT / "ch15_numbers_full.json").write_text(json.dumps(dict(N=N, timings=tm), indent=1, default=float))
    print(json.dumps(N, indent=1, default=float))


if __name__ == "__main__":
    main()
