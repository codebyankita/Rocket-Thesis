"""Chapter 7: sourced, dated comparison of the SpaceX fleet (table + figure).
Every value below is copied from the cited Wikipedia articles, accessed 2026-11-04 [E].
Where the article gives two different values, both are noted in the table.
Run: python -m thesis.ch07.figures.make_ch07
"""
from __future__ import annotations

import matplotlib.pyplot as plt

from sim.report import C1, C2, C3, C4, W, outdir, save, write_macros

OUT = outdir(7)
# name, height m, diameter m, liftoff mass t, liftoff thrust MN, LEO payload t (reuse mode), engines (first stage), recovery, cite
FLEET = [
    ("Falcon 9 (Block 5)", 69.8, 3.7, 549, 7.6, "17.5 (drone ship); 22.8 expended", "9 Merlin 1D", "legs, ship or land", "wiki_falcon9"),
    ("Falcon Heavy", 70.0, 12.2, 1420, 22.82, "57 (side boosters back); 63.8 expended", "27 Merlin 1D", "side boosters land; centre core expended", "wiki_falconheavy"),
    ("Starship (Block 3)", 124.4, 9.0, 5000, 80.8, "100 (version-dependent)", "33 Raptor", "booster caught; ship catch not yet", "wiki_starship"),
]
PAYLOAD_LEO = {"Falcon 9 (Block 5)": 17.5, "Falcon Heavy": 57.0, "Starship (Block 3)": 100.0}


def main():
    rows = []
    for n, h, d, m, f, p, e, r, c in FLEET:
        rows.append(f"{n} & {h:g} & {d:g} & {m:,}".replace(",", "{,}") + f" & {f:g} & {p} & {e} & {r} \\cite{{{c}}} \\\\")
    (OUT.parent.parent / "ch07_fleet_rows.tex").write_text("\n".join(rows) + "\n")
    N = dict(fNineThrustW=7.6e3 / 549 / 9.81, fhThrustW=22.82e3 / 1420 / 9.81, ssThrustW=80.8e3 / 5000 / 9.81,
             fNinePayFrac=100 * 17.5 / 549, fhPayFrac=100 * 57 / 1420, ssPayFrac=100 * 100 / 5000,
             fNineReuseLoss=100 * (1 - 17.5 / 22.8), fhReuseLoss=100 * (1 - 57 / 63.8))
    write_macros(7, "Nk", N, [(k, k, 1, 1 if "Frac" in k or "Loss" in k else 2) for k in N])
    fig, ax = plt.subplots(1, 3, figsize=(W, 2.3))
    names = ["Falcon 9", "Falcon\nHeavy", "Starship\nBlock 3"]
    cols = [C1, C2, C3]
    for a, vals, lab in ((ax[0], [x[1] for x in FLEET], "Height (m)"), (ax[1], [x[4] for x in FLEET], "Liftoff thrust (MN)"),
                         (ax[2], [PAYLOAD_LEO[x[0]] for x in FLEET], "LEO payload, reused (t)")):
        a.bar(range(3), vals, color=cols)
        a.set_xticks(range(3)); a.set_xticklabels(names, fontsize=6)
        a.set_title(lab, fontsize=8)
    fig.tight_layout()
    save(fig, 7, "fig07_fleet")
    print(N)


if __name__ == "__main__":
    main()
