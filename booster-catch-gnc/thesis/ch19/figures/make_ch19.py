"""Chapter 19: analysis of the pre-registered campaign, exactly as in docs/preregistration.md Section 6.

Primary analysis (condition "main", seeds 0 to 999):
  d(S, C) and d(S, B): paired difference in catch rate, 97.5 % two-sided percentile intervals from a
  paired bootstrap over seeds (10,000 resamples, bootstrap seed 2027).
  Propellant: median over seeds of m(S) / m(C), same bootstrap.
  H1 supported if lower(d(S,C)) >= 0.10 and upper(ratio) <= 1.05; refuted if upper(d(S,C)) < 0.10 or
  lower(ratio) > 1.05; otherwise inconclusive. Ceiling rule: p(C) > 0.90 -> not testable.
  H2 supported if lower(d(S,B)) >= 0.05; refuted if upper(d(S,B)) < 0.05; otherwise inconclusive.
  Ceiling rule: p(B) > 0.95 -> not testable.
Run: python -m thesis.ch19.figures.make_ch19
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from capture.envelope import CONSTRAINTS, NICE
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

RUNS = Path(__file__).resolve().parents[1] / "runs"
OUT = outdir(19)
COL = {"C": C1, "B": C2, "S": C3}
X, Y, Z = 0.10, 0.05, 0.05
B_RESAMPLES, B_SEED, LEVEL = 10_000, 2027, 0.975


def load(name):
    f = RUNS / f"{name}.jsonl"
    if not f.exists():
        return None
    rows = [json.loads(l) for l in f.read_text().splitlines()]
    by = {m: {} for m in "CBS"}
    for r in rows:
        by[r["method"]][r["seed"]] = r
    seeds = sorted(set(by["C"]) & set(by["B"]) & set(by["S"]))
    return by, seeds


def wilson(k, n, z=1.96):
    if n == 0:
        return np.nan, np.nan
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return c - h, c + h


def paired_bootstrap(a, b, stat, rng):
    n = len(a)
    idx = rng.integers(0, n, size=(B_RESAMPLES, n))
    return np.array([stat(a[i], b[i]) for i in idx])


def interval(samples):
    lo = (1 - LEVEL) / 2
    return float(np.quantile(samples, lo)), float(np.quantile(samples, 1 - lo))


def verdicts(pC, pB, dSC, dSB, ratio):
    if pC > 0.90:
        h1 = "not testable (ceiling)"
    elif dSC[0] >= X and ratio[1] <= 1 + Y:
        h1 = "supported"
    elif dSC[1] < X or ratio[0] > 1 + Y:
        h1 = "refuted"
    else:
        h1 = "inconclusive"
    if pB > 0.95:
        h2 = "not testable (ceiling)"
    elif dSB[0] >= Z:
        h2 = "supported"
    elif dSB[1] < Z:
        h2 = "refuted"
    else:
        h2 = "inconclusive"
    return h1, h2


def failure_modes(by, seeds, m):
    """Each miss: aborted (trigger never fired) or false trigger (estimate inside, truth outside);
    and the limit with the smallest true margin at the end (aborts) or at the trigger."""
    abort = false_trig = 0
    worst = {k: 0 for k in CONSTRAINTS}
    for s in seeds:
        r = by[m][s]
        if r["caught"]:
            continue
        if r["aborted"]:
            abort += 1
        else:
            false_trig += 1
        if r.get("margins"):
            worst[min(r["margins"], key=r["margins"].get)] += 1
    return abort, false_trig, worst


def main():
    N = {}
    rng = np.random.default_rng(B_SEED)
    by, seeds = load("main")
    n = len(seeds)
    N["n"] = n
    c = {m: np.array([by[m][s]["caught"] for s in seeds], float) for m in "CBS"}
    prop = {m: np.array([by[m][s]["prop"] for s in seeds]) for m in "CBS"}
    p = {m: float(c[m].mean()) for m in "CBS"}
    dSC_s = paired_bootstrap(c["S"], c["C"], lambda a, b: a.mean() - b.mean(), rng)
    dSB_s = paired_bootstrap(c["S"], c["B"], lambda a, b: a.mean() - b.mean(), rng)
    rat_s = paired_bootstrap(prop["S"], prop["C"], lambda a, b: np.median(a / b), rng)
    dSC, dSB, rat = interval(dSC_s), interval(dSB_s), interval(rat_s)
    h1, h2 = verdicts(p["C"], p["B"], dSC, dSB, rat)
    res = dict(n=n, p=p, dSC=[p["S"] - p["C"], *dSC], dSB=[p["S"] - p["B"], *dSB],
               ratio=[float(np.median(prop["S"] / prop["C"])), *rat], H1=h1, H2=h2)
    # discordant pairs (how often the methods disagree), McNemar-style counts
    for a, b in (("S", "C"), ("S", "B"), ("C", "B")):
        res[f"disc_{a}{b}"] = [int(np.sum((c[a] == 1) & (c[b] == 0))), int(np.sum((c[a] == 0) & (c[b] == 1)))]
    for m in "CBS":
        lo, hi = wilson(c[m].sum(), n)
        ab, ft, worst = failure_modes(by, seeds, m)
        sm = [by[m][s]["solve_med"] for s in seeds if by[m][s]["solve_med"] > 0]
        sp = [by[m][s]["solve_p99"] for s in seeds if by[m][s]["solve_p99"] > 0]
        fails = int(sum(by[m][s]["n_fail"] for s in seeds))
        solves = int(sum(by[m][s]["n_solves"] for s in seeds))
        errs = sum(1 for s in seeds if by[m][s].get("error"))
        res[m] = dict(p=p[m], ci=[lo, hi], prop_med=float(np.median(prop[m])), abort=ab, false_trigger=ft,
                      worst=worst, solve_med=float(np.median(sm)) if sm else 0.0,
                      solve_p99=float(np.percentile(sp, 99)) if sp else 0.0, fails=fails, solves=solves, errors=errs)
        N.update({f"p{m}": 100 * p[m], f"lo{m}": 100 * lo, f"hi{m}": 100 * hi, f"prop{m}": np.median(prop[m]) / 1e3,
                  f"abort{m}": ab, f"false{m}": ft, f"solveMed{m}": 1e3 * res[m]["solve_med"],
                  f"solveP{m}": 1e3 * res[m]["solve_p99"], f"fails{m}": fails, f"solves{m}": solves})
        top = max(worst, key=worst.get)
        N[f"worst{m}"] = NICE[top]
        N[f"worstN{m}"] = worst[top]
    N.update(dSC=100 * res["dSC"][0], dSClo=100 * dSC[0], dSChi=100 * dSC[1],
             dSB=100 * res["dSB"][0], dSBlo=100 * dSB[0], dSBhi=100 * dSB[1],
             ratio=res["ratio"][0], ratioLo=rat[0], ratioHi=rat[1], Hone=h1, Htwo=h2)
    for k, (x, y) in [(k, res[k]) for k in ("disc_SC", "disc_SB", "disc_CB")]:
        kk = k.replace("disc_", "")
        N[f"disc{kk}a"], N[f"disc{kk}b"] = x, y

    # ---- secondary conditions --------------------------------------------------------------
    sec = {}
    for name in ["geom_e_stab_lo", "geom_e_stab_hi", "geom_stroke_lo", "geom_stroke_hi", "geom_t_c_lo",
                 "geom_t_c_hi", "sps", "wind_0", "wind_5", "wind_10", "wind_15"]:
        d = load(name)
        if d is None:
            continue
        b2, s2 = d
        sec[name] = {m: dict(p=float(np.mean([b2[m][s]["caught"] for s in s2])), n=len(s2),
                             fails=int(sum(b2[m][s]["n_fail"] for s in s2)),
                             ci=wilson(sum(b2[m][s]["caught"] for s in s2), len(s2))) for m in "CBS"}
    res["secondary"] = sec
    nominal200 = {m: float(np.mean([by[m][s]["caught"] for s in seeds if s < 200])) for m in "CBS"}
    res["main_first200"] = nominal200

    # ---- figures ------------------------------------------------------------------------------
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.7))
    for i, m in enumerate("CBS"):
        lo, hi = res[m]["ci"]
        ax[0].bar(i, 100 * p[m], color=COL[m], width=0.6)
        ax[0].errorbar(i, 100 * p[m], yerr=[[100 * (p[m] - lo)], [100 * (hi - p[m])]], color="k", capsize=3)
    ax[0].set_xticks(range(3), ["C", "B", "S"])
    ax[0].set(ylabel="Caught (%)", title=f"(a) catch rate, {n} test seeds")
    for s_, lab, col, thr in ((dSC_s, "S - C", C1, X), (dSB_s, "S - B", C2, Z)):
        ax[1].hist(100 * s_, bins=50, color=col, alpha=0.6, label=lab, density=True)
        ax[1].axvline(100 * thr, color=col, ls="--", lw=1)
    ax[1].axvline(0, color="k", lw=0.8)
    ax[1].set(xlabel="Difference (percentage points)", ylabel="Bootstrap density",
              title="(b) paired differences; dashed: X, Z")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    save(fig, 19, "fig19_main")

    fig, ax = plt.subplots(1, 2, figsize=(W, 2.9), gridspec_kw=dict(width_ratios=[1.2, 1]))
    ks = [k for k in CONSTRAINTS if any(res[m]["worst"][k] for m in "CBS")]
    for j, m in enumerate("CBS"):
        tot = max(1, sum(res[m]["worst"].values()))
        ax[0].barh(np.arange(len(ks)) + 0.27 * (j - 1), [100 * res[m]["worst"][k] / tot for k in ks],
                   height=0.27, color=COL[m], label=m)
    ax[0].set_yticks(range(len(ks)), [NICE[k] for k in ks], fontsize=6.5)
    ax[0].invert_yaxis()
    ax[0].set(xlabel="Share of misses (%)", title="(a) limit with the smallest margin")
    ax[0].legend(fontsize=7, loc="lower right")
    wnames = [w for w in ("wind_0", "wind_5", "wind_10", "wind_15") if w in sec]
    for m in "CBS":
        if wnames:
            ax[1].plot([int(w.split("_")[1]) for w in wnames], [100 * sec[w][m]["p"] for w in wnames], "o-",
                       color=COL[m], label=m)
    ax[1].set(xlabel="Steady wind (m/s)", ylabel="Caught (%)", title="(b) wind sweep, 200 seeds each")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    save(fig, 19, "fig19_failures")

    # secondary table rows
    lab = dict(geom_e_stab_lo="Stabilizer-pin range 0.05 m", geom_e_stab_hi="Stabilizer-pin range 0.3 m",
               geom_stroke_lo="Shock stroke 0.5 m", geom_stroke_hi="Shock stroke 2 m",
               geom_t_c_lo="Arm closing time 1.5 s", geom_t_c_hi="Arm closing time 5 s",
               sps="Standard GPS (SPS)", wind_0="Wind 0 m/s", wind_5="Wind 5 m/s", wind_10="Wind 10 m/s",
               wind_15="Wind 15 m/s")
    rows = ["% AUTO-GENERATED by make_ch19.py. Do not edit by hand.",
            f"Nominal (test seeds 0--199) & {100 * nominal200['C']:.1f} & {100 * nominal200['B']:.1f} & {100 * nominal200['S']:.1f} \\\\",
            "\\midrule"]
    for k, v in sec.items():
        rows.append(f"{lab[k]} & {100 * v['C']['p']:.1f} & {100 * v['B']['p']:.1f} & {100 * v['S']['p']:.1f} \\\\")
    (Path(__file__).resolve().parents[1] / "ch19_secondary_rows.tex").write_text("\n".join(rows) + "\n")

    SECKEY = dict(geom_e_stab_lo="EstabLo", geom_e_stab_hi="EstabHi", geom_stroke_lo="StrokeLo", geom_stroke_hi="StrokeHi",
                  geom_t_c_lo="TcLo", geom_t_c_hi="TcHi", sps="Sps", wind_0="WindZero", wind_5="WindFive",
                  wind_10="WindTen", wind_15="WindFifteen")
    for k, v in sec.items():
        for m in "CBS":
            N[f"sec{SECKEY[k]}{m}"] = 100 * v[m]["p"]
    for m in "CBS":
        N[f"secNom{m}"] = 100 * nominal200[m]
    for k, v in sec.items():
        N[f"secFails{SECKEY[k]}S"] = v["S"]["fails"]
    N["secFailsNomS"] = int(sum(by["S"][s]["n_fail"] for s in seeds if s < 200))
    spec = [("n", "n", 1, 0)]
    spec += [(k, k, 1, 0 if k.startswith("secFails") else 1) for k in N if k.startswith("sec")]
    for m in "CBS":
        spec += [(f"p{m}", f"p{m}", 1, 1), (f"lo{m}", f"lo{m}", 1, 1), (f"hi{m}", f"hi{m}", 1, 1),
                 (f"prop{m}", f"prop{m}", 1, 2), (f"abort{m}", f"abort{m}", 1, 0), (f"false{m}", f"false{m}", 1, 0),
                 (f"solveMed{m}", f"solveMed{m}", 1, 0), (f"solveP{m}", f"solveP{m}", 1, 0),
                 (f"fails{m}", f"fails{m}", 1, 0), (f"solves{m}", f"solves{m}", 1, 0),
                 (f"worst{m}", f"worst{m}", 1, 0), (f"worstN{m}", f"worstN{m}", 1, 0)]
    spec += [(k, k, 1, 1) for k in ("dSC", "dSClo", "dSChi", "dSB", "dSBlo", "dSBhi")]
    spec += [(k, k, 1, 3) for k in ("ratio", "ratioLo", "ratioHi")]
    spec += [("Hone", "Hone", 1, 0), ("Htwo", "Htwo", 1, 0)]
    for kk in ("SC", "SB", "CB"):
        spec += [(f"disc{kk}a", f"disc{kk}a", 1, 0), (f"disc{kk}b", f"disc{kk}b", 1, 0)]
    write_macros(19, "Nq", N, spec)
    (OUT / "ch19_results.json").write_text(json.dumps(res, indent=1, default=float))
    print(json.dumps({k: v for k, v in res.items() if k != "secondary"}, indent=1, default=float))
    print(json.dumps(sec, indent=1, default=float))


if __name__ == "__main__":
    main()
