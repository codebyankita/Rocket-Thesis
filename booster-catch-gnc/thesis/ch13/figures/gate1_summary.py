"""Summarise the gate 1 follow-up checks into LaTeX macros and one figure.
Reads gate1_checks_solvers.json, gate1_checks_sweep.json,
gate1_checks_bestmatch.json and gate1b_malyuta.json (all in figures/out).
Run after: gate1_checks (solvers, sweep, bestmatch) and gate1b_malyuta.
Run: python -m thesis.ch13.figures.gate1_summary
"""
from __future__ import annotations

import json

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

from sim.report import INK, W, outdir, save, write_macros

D = outdir(13)
sol = json.loads((D / "gate1_checks_solvers.json").read_text())["solvers"]
sweep = json.loads((D / "gate1_checks_sweep.json").read_text())["sweep"]
best = json.loads((D / "gate1_checks_bestmatch.json").read_text())["bestmatch"]
mal = json.loads((D / "gate1b_malyuta.json").read_text())

N = {}
for name in ("CLARABEL", "ECOS", "CVXOPT"):
    rows = sol[name]["rows"]
    ok = [r for r in rows if "tf" in r]
    key = name.title().replace("Cvxopt", "Cvxopt")
    N[f"{key}Ok"] = len(ok)
    N[f"{key}Runs"] = len(rows)
    if ok:
        N[f"{key}SettleMax"] = max(r["settle_001"] for r in ok)
        N[f"{key}SettleMaxLoose"] = max(r["settle_005"] for r in ok)
        N[f"{key}TfSpread"] = float(np.ptp([r["tf"] for r in ok]))
for name in ("CLARABEL", "ECOS"):
    ok = [r for r in best[name] if "tf" in r]
    key = name.title()
    N[f"bm{key}Ok"] = len(ok)
    N[f"bm{key}SettleMax"] = max(r["settle_001"] for r in ok)
    N[f"bm{key}Tilt"] = 100 * float(np.median([r["tilt_first_half"] for r in ok]))
    N[f"bm{key}Rate"] = 100 * float(np.median([r["rate_second_half"] for r in ok]))
    N[f"bm{key}Tf"] = float(np.median([r["tf"] for r in ok]))
    N[f"bm{key}SettleMin"] = min(r["settle_001"] for r in ok)
    N[f"bm{key}BySix"] = sum(r["settle_001"] <= 6 for r in ok)
    N[f"bm{key}Runs"] = len(best[name])
both = [r for r in sweep if "tf" in r and r["tilt_first_half"] >= 0.5 and r["rate_second_half"] >= 0.5]
N["sweepRuns"] = len(sweep)
N["sweepBoth"] = len(both)
N["sweepBothList"] = ", ".join(f"({r['v_up0']:g}, {r['alpha_m']:g})" for r in both)
tfs = [r["tf"] for r in sweep if "tf" in r]
N["sweepTfLo"], N["sweepTfHi"] = min(tfs), max(tfs)
for k in ("a", "b"):
    m = mal[k]
    K = k.upper()
    N[f"mal{K}TfOpt"] = m["tf_opt"]
    N[f"mal{K}Fail"] = m["first_lossless_failure_tf"]
    N[f"mal{K}ErrX"] = m["err_x1"]
    N[f"mal{K}ErrUmed"] = m["err_u_median"]
    N[f"mal{K}CostDiff"] = 100 * abs(m["J_lcvx_tf10"] - m["J_analytic_tf10"]) / m["J_analytic_tf10"]
N["malBGapT"] = mal["b"]["gap_node_times"][0] if mal["b"]["gap_node_times"] else float("nan")

write_macros(13, "Nh", N, [
    ("ClarSettle", "ClarabelSettleMax", 1, 0), ("EcosSettle", "EcosSettleMax", 1, 0),
    ("ClarSettleLoose", "ClarabelSettleMaxLoose", 1, 0), ("EcosSettleLoose", "EcosSettleMaxLoose", 1, 0),
    ("EcosOk", "EcosOk", 1, 0), ("EcosRuns", "EcosRuns", 1, 0), ("CvxoptOk", "CvxoptOk", 1, 0),
    ("CvxoptRuns", "CvxoptRuns", 1, 0), ("ClarSpread", "ClarabelTfSpread", 1, 4), ("EcosSpread", "EcosTfSpread", 1, 4),
    ("bmClarSettle", "bmClarabelSettleMax", 1, 0), ("bmEcosSettle", "bmEcosSettleMax", 1, 0),
    ("bmEcosOk", "bmEcosOk", 1, 0), ("bmTilt", "bmClarabelTilt", 1, 0), ("bmRate", "bmClarabelRate", 1, 0),
    ("bmTf", "bmClarabelTf", 1, 3), ("bmClarSettleMin", "bmClarabelSettleMin", 1, 0),
    ("bmEcosSettleMin", "bmEcosSettleMin", 1, 0), ("bmClarBySix", "bmClarabelBySix", 1, 0),
    ("bmEcosBySix", "bmEcosBySix", 1, 0), ("bmEcosRuns", "bmEcosRuns", 1, 0),
    ("sweepRuns", "sweepRuns", 1, 0), ("sweepBoth", "sweepBoth", 1, 0), ("sweepBothList", "sweepBothList", 1, 0),
    ("sweepTfLo", "sweepTfLo", 1, 2), ("sweepTfHi", "sweepTfHi", 1, 2),
    ("malATfOpt", "malATfOpt", 1, 2), ("malBTfOpt", "malBTfOpt", 1, 2),
    ("malAFail", "malAFail", 1, 2), ("malBFail", "malBFail", 1, 2),
    ("malAErrX", "malAErrX", 1, 3), ("malBErrX", "malBErrX", 1, 3),
    ("malACost", "malACostDiff", 1, 2), ("malBCost", "malBCostDiff", 1, 2), ("malBGapT", "malBGapT", 1, 2),
], stem="ch13_gate1_numbers")

# Figure: which unstated inputs reproduce the paper's two attitude features?
vs = sorted({r["v_up0"] for r in sweep})
al = sorted({r["alpha_m"] for r in sweep})
tilt = np.full((len(vs), len(al)), np.nan)
rate = np.full_like(tilt, np.nan)
tf = np.full_like(tilt, np.nan)
for r in sweep:
    if "tf" in r:
        i, j = vs.index(r["v_up0"]), al.index(r["alpha_m"])
        tilt[i, j], rate[i, j], tf[i, j] = 100 * r["tilt_first_half"], 100 * r["rate_second_half"], r["tf"]
cmap = LinearSegmentedColormap.from_list("seq", ["#f0efec", "#86b6ef", "#2a78d6", "#184f95"])
fig, ax = plt.subplots(1, 2, figsize=(W, 2.9))
for a, M, title in ((ax[0], tilt, "Tilt at 90° limit, first half (% of nodes)"),
                    (ax[1], rate, "Rate at 60°/T limit, second half (% of nodes)")):
    im = a.imshow(M, cmap=cmap, vmin=0, vmax=100, aspect="auto", origin="lower")
    for i in range(len(vs)):
        for j in range(len(al)):
            if not np.isnan(M[i, j]):
                hit = M[i, j] >= 50
                a.text(j, i, f"{M[i, j]:.0f}", ha="center", va="center", fontsize=7.5,
                       color="white" if M[i, j] > 60 else INK, fontweight="bold" if hit else "normal")
    a.set_xticks(range(len(al)), [f"{x:g}" for x in al])
    a.set_yticks(range(len(vs)), [f"{x:g}" for x in vs])
    a.set_xlabel(r"$\alpha_{\dot m}$ (not stated in paper)")
    a.set_title(title, fontsize=8.5)
    a.grid(False)
ax[0].set_ylabel("initial vertical velocity\n(not stated in paper)")
fig.tight_layout()
save(fig, 13, "fig13_gate1_sweep")

if __name__ == "__main__":
    for k, v in N.items():
        print(k, v)
