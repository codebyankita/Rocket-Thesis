"""Chapter 23: (1) engine-out reliability of many-engine vehicles (binomial model, with a share of
failures that are uncontained); (2) what a flight record says about reliability (Beta posterior,
uniform prior). Records [E] from Wikipedia (Chapter 7). Run: python -m thesis.ch23.figures.make_ch23
"""
from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import beta, binom

from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(23)


def p_loss(n, k, p, c):
    """Probability of losing the vehicle: more than k engines fail, or any failure is uncontained.
    Each engine fails with probability p per flight, independently [A]; a fraction c of failures
    destroys neighbours or the vehicle (uncontained) [A]."""
    p_benign, p_bad = p * (1 - c), p * c
    p_no_bad = (1 - p_bad) ** n
    # given no uncontained failure, each engine has benign failure prob p_benign / (1 - p_bad)
    q = p_benign / (1 - p_bad)
    return 1 - p_no_bad * binom.cdf(k, n, q)


def main():
    N = {}
    ps = np.logspace(-4, -1, 200)
    cases = [("1 engine", 1, 0, C4), ("9 engines, 1 out", 9, 1, C1), ("33 engines, 1 out", 33, 1, C2), ("33 engines, 3 out", 33, 3, C3)]
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
    for c, ls in ((0.0, "-"), (0.2, "--")):
        for lab, n, k, col in cases:
            ax[0].loglog(ps, [p_loss(n, k, p, c) for p in ps], color=col, ls=ls, lw=1.2, label=lab if c == 0 else None)
    ax[0].set(xlabel="Failure probability of one engine per flight", ylabel="Probability of losing the vehicle",
              title="(a) engine-out (solid: all contained;\ndashed: 20 % uncontained)")
    ax[0].title.set_fontsize(8)
    ax[0].legend(fontsize=6)
    p0 = 1e-3
    for lab, n, k, key in (("one", 1, 0, "One"), ("nine", 9, 1, "Nine"), ("tt1", 33, 1, "TtOne"), ("tt3", 33, 3, "TtThree")):
        N[f"loss{key}"] = 1e6 * p_loss(n, k, p0, 0.0)
        N[f"loss{key}Unc"] = 1e6 * p_loss(n, k, p0, 0.2)
    # flight records [E]
    rec = {"Ss": (9, 14), "Fn": (672, 675)}
    xs = np.linspace(0, 1, 1001)
    for key, (s, n), col, lab in (("Ss", rec["Ss"], C2, "Starship, 9 of 14"), ("Fn", rec["Fn"], C1, "Falcon 9, 672 of 675")):
        d = beta(s + 1, n - s + 1)
        N[f"mean{key}"] = 100 * d.mean()
        N[f"lo{key}"], N[f"hi{key}"] = 100 * d.ppf(0.05), 100 * d.ppf(0.95)
        ax[1].plot(xs, d.pdf(xs) / d.pdf(xs).max(), color=col, lw=1.4, label=lab)
    # flights with zero failures needed for a 95 % lower bound of 99 % reliability (uniform prior)
    n = 1
    while beta(n + 1, 1).ppf(0.05) < 0.99:
        n += 1
    N["nForNinetyNine"] = n
    ax[1].set(xlabel="Success probability per flight", ylabel="Belief (scaled)", title="(b) what a record tells us")
    ax[1].title.set_fontsize(8)
    ax[1].legend(fontsize=6, loc="upper left")
    fig.tight_layout()
    save(fig, 23, "fig23_reliability")
    write_macros(23, "Nrel", N, [(k, k, 1, 0 if k == "nForNinetyNine" else (1 if k.startswith(("mean", "lo", "hi")) and not k.startswith("loss") else 0)) for k in N])
    print({k: round(float(v), 3) for k, v in N.items()})


if __name__ == "__main__":
    main()
