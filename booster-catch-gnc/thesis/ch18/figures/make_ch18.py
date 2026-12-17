"""Chapter 18 figures and numbers, from the tuning logs (thesis/ch18/tuning/) and a few example
flights on one *tuning* seed. No test seed (0 to 999) is used here.
Run after thesis/ch18/run_all_tuning.sh:  python -m thesis.ch18.figures.make_ch18
"""
from __future__ import annotations

import json
import warnings
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from capture.envelope import CONSTRAINTS, NICE
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros
from simulator.campaign import CampaignConfig, run_catch
from thesis.ch18.tune import LAW, PARAMS, TUNE_SEEDS, make

TUN = Path(__file__).resolve().parents[1] / "tuning"
OUT = outdir(18)
COL = {"C": C1, "B": C2, "S": C3}
NAME = {"C": "C: classical", "B": "B: 3-DoF box MPC", "S": "S: 6-DoF SCvx"}
EXAMPLE_SEED = 100007


def load(m):
    sel = json.loads((TUN / f"{m}_selected.json").read_text())
    rows = [json.loads(l) for l in (TUN / f"{m}_log.jsonl").read_text().splitlines()]
    return sel, rows


def rows_of(rows, cfg, seeds=None):
    out = [r for r in rows if r["config"] == cfg]
    if seeds is not None:
        out = [r for r in out if r["seed"] in seeds]
    return out


def binding(rows):
    """For misses that were aborted, which limit was worst at the end; for triggered misses, which failed."""
    cnt = {k: 0 for k in CONSTRAINTS}
    n = 0
    for r in rows:
        if r["caught"] or not r.get("margins"):
            continue
        k = min(r["margins"], key=r["margins"].get)
        cnt[k] += 1
        n += 1
    return {k: v / max(n, 1) for k, v in cnt.items()}, n


def main():
    warnings.filterwarnings("ignore")
    N = {}
    S1, S2, SEL, ROWS = {}, {}, {}, {}
    for m in "CBS":
        sel, rows = load(m)
        SEL[m], ROWS[m] = sel, rows
        S1[m] = sorted([c for _, c, _ in sel["stage1"]], reverse=True)
        S2[m] = sel["stage2"]
        best = rows_of(rows, sel["selected"], set(TUNE_SEEDS))
        assert len(best) == len(TUNE_SEEDS)
        c = np.mean([r["caught"] for r in best])
        ab = np.mean([r["aborted"] for r in best])
        prop = np.median([r["prop"] for r in best])
        sm = [r["solve_med"] for r in best if r["solve_med"] > 0]
        sp = [r["solve_p99"] for r in best if r["solve_p99"] > 0]
        wall = np.median([r["wall"] for r in best])
        fails = int(np.sum([r["n_fail"] for r in best]))
        bshare, nmiss = binding(best)
        # configs that saw tuning seeds in this procedure
        nconf = len({r["config"] for r in rows})
        K = {"C": "C", "B": "B", "S": "S"}[m]
        N.update({f"tune{K}": 100 * c, f"abort{K}": 100 * ab, f"prop{K}": prop / 1e3,
                  f"solveMed{K}": 1e3 * np.median(sm) if sm else 0.0, f"solveP{K}": 1e3 * np.max(sp) if sp else 0.0,
                  f"wall{K}": wall, f"fails{K}": fails, f"nconf{K}": nconf, f"sel{K}": sel["selected"],
                  f"stOneMax{K}": 100 * S1[m][0], f"stOneMed{K}": 100 * np.median(S1[m])})
        top = max(bshare, key=bshare.get)
        N[f"bind{K}"] = NICE[top]
        N[f"bindShare{K}"] = 100 * bshare[top]
        # 95% CI (Wilson) for the tuning catch rate, for orientation only
        n = len(best); z = 1.96
        centre = (c + z * z / (2 * n)) / (1 + z * z / n)
        half = z * np.sqrt(c * (1 - c) / n + z * z / (4 * n * n)) / (1 + z * z / n)
        N[f"ciLo{K}"], N[f"ciHi{K}"] = 100 * (centre - half), 100 * (centre + half)

    # ---- figure: tuning ------------------------------------------------------------------
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.7))
    for m in "CBS":
        ax[0].plot(np.arange(1, len(S1[m]) + 1), 100 * np.array(S1[m]), "o-", ms=3, color=COL[m], label=NAME[m])
        s2 = sorted(S2[m], key=lambda x: -x[1])
        ax[1].plot(np.arange(1, len(s2) + 1), [100 * x[1] for x in s2], "s-", ms=3, color=COL[m])
    ax[0].set(xlabel="Configuration (sorted)", ylabel="Caught (%)", title="(a) stage 1: 50 tuning seeds")
    ax[1].set(xlabel="Configuration (sorted)", ylabel="Caught (%)", title="(b) stage 2: 200 tuning seeds")
    ax[0].legend(fontsize=7)
    fig.tight_layout()
    save(fig, 18, "fig18_tuning")

    # ---- figure: example flights (one tuning seed) ------------------------------------
    fig, ax = plt.subplots(1, 3, figsize=(W, 2.6))
    ex = {}
    for m in "CBS":
        r = run_catch(CampaignConfig(), make(m, SEL[m]["config"]), EXAMPLE_SEED, log_every=5)
        ex[m] = dict(caught=r["caught"], t=r["t_trigger"])
        L = r["log"]
        t, p = L["t"], L["p"]
        ax[0].plot(p[:, 1], p[:, 2], color=COL[m], lw=1.2, label=NAME[m])
        sel = t > 15
        ax[1].plot(t[sel], p[sel, 1], color=COL[m], lw=1.2)
        ax[2].plot(t[sel], p[sel, 2], color=COL[m], lw=1.2)
        if r["caught"]:
            for a in ax[1:]:
                a.axvline(r["t_trigger"], color=COL[m], ls=":", lw=1)
    ax[0].plot([0], [0], "k+", ms=8)
    ax[0].set(xlabel="East (m)", ylabel="North (m)", title="(a) ground track")
    for a, lab in ((ax[1], "East (m)"), (ax[2], "North (m)")):
        a.axhspan(-1.6 if lab.startswith("East") else -2.0, 1.6 if lab.startswith("East") else 2.0, color=INK2, alpha=0.12, lw=0)
        a.set(xlabel="Time (s)", ylabel=lab)
        a.set_ylim(-8, 8)
    ax[1].set_title("(b) along the arms"); ax[2].set_title("(c) across the arms")
    ax[0].legend(fontsize=6)
    fig.tight_layout()
    save(fig, 18, "fig18_example")
    for m in "CBS":
        N[f"ex{m}"] = "caught" if ex[m]["caught"] else "missed"

    # ---- selected configurations table --------------------------------------------------
    rows = ["% AUTO-GENERATED by make_ch18.py. Do not edit by hand."]
    def fmt(v):
        return f"{v:.3g}" if isinstance(v, float) else str(v)
    for m in "CBS":
        cfg = SEL[m]["config"]
        items = [f"{k}={fmt(v)}" for k, v in cfg["params"].items()] + [f"{k}={fmt(v)}" for k, v in cfg["track"].items()]
        txt = ", ".join(items) if items else "defaults"
        rows.append(f"{m} & {SEL[m]['selected']} & \\texttt{{\\footnotesize {txt.replace('_', chr(92) + '_')}}} \\\\")
    (Path(__file__).resolve().parents[1] / "ch18_selected.tex").write_text("\n".join(rows) + "\n")

    spec = []
    for K in "CBS":
        spec += [(f"tune{K}", f"tune{K}", 1, 1), (f"abort{K}", f"abort{K}", 1, 0), (f"prop{K}", f"prop{K}", 1, 1),
                 (f"solveMed{K}", f"solveMed{K}", 1, 0), (f"solveP{K}", f"solveP{K}", 1, 0), (f"wall{K}", f"wall{K}", 1, 1),
                 (f"fails{K}", f"fails{K}", 1, 0), (f"nconf{K}", f"nconf{K}", 1, 0), (f"sel{K}", f"sel{K}", 1, 0),
                 (f"stOneMax{K}", f"stOneMax{K}", 1, 0), (f"stOneMed{K}", f"stOneMed{K}", 1, 0),
                 (f"bind{K}", f"bind{K}", 1, 0), (f"bindShare{K}", f"bindShare{K}", 1, 0),
                 (f"ciLo{K}", f"ciLo{K}", 1, 0), (f"ciHi{K}", f"ciHi{K}", 1, 0), (f"ex{K}", f"ex{K}", 1, 0)]
    write_macros(18, "Nu", N, spec)
    (OUT / "ch18_numbers_full.json").write_text(json.dumps(N, indent=1, default=str))
    print(json.dumps(N, indent=1, default=str))


if __name__ == "__main__":
    main()
