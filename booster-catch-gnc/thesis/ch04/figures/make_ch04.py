"""Chapter 4: membrane stresses in a thin pressurised tank wall, Super Heavy-class booster.

Thin cylinder of radius r and wall t under internal pressure p and an axial compressive load F:
    hoop stress      sigma_h = p r / t
    axial stress     sigma_a = p r / (2 t) - F / (2 pi r t)
Inputs: r = 4.5 m and t = 3.97 mm reported for Starship rings [E]; loads [A].
Run: python -m thesis.ch04.figures.make_ch04
"""
from __future__ import annotations

import json

import matplotlib.pyplot as plt
import numpy as np

from sim.constants import G0
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(4)
R_T, T_W = 4.5, 3.97e-3


def stresses(p, F):
    sh = p * R_T / T_W
    sa = p * R_T / (2 * T_W) - F / (2 * np.pi * R_T * T_W)
    return sh, sa


def main():
    N = {}
    # Load at the base of the booster's LOX tank near liftoff [A]: the mass above it (ship + booster
    # upper parts + methane), accelerated at 1.5 g including gravity.
    m_above = 2500e3          # kg [A]
    n = 1.5                   # load factor [A]
    F = m_above * G0 * n
    sigma_c = F / (2 * np.pi * R_T * T_W)
    p0 = 2 * T_W * sigma_c / R_T                   # pressure that cancels the axial compression
    N.update(F=F / 1e6, sigmaC=sigma_c / 1e6, pZero=p0 / 1e5)
    for p_bar in (2, 4, 6):
        sh, sa = stresses(p_bar * 1e5, F)
        N[f"hoop{p_bar}"] = sh / 1e6
        N[f"ax{p_bar}"] = sa / 1e6
    p = np.linspace(0, 8e5, 200)
    sh, sa = stresses(p, F)
    fig, ax = plt.subplots(figsize=(W * 0.6, 2.7))
    ax.plot(p / 1e5, sh / 1e6, color=C1, lw=1.5, label="hoop stress")
    ax.plot(p / 1e5, sa / 1e6, color=C2, lw=1.5, label="axial stress (with load)")
    ax.plot(p / 1e5, stresses(p, 0.0)[1] / 1e6, color=C2, lw=1, ls=":", label="axial stress (no load)")
    ax.axhline(0, color="k", lw=0.6)
    ax.axvline(p0 / 1e5, color=INK2, ls="--", lw=0.8)
    ax.text(p0 / 1e5 + 0.1, -500, "compression\ncancelled", fontsize=7, color=INK2)
    ax.set(xlabel="Tank pressure (bar)", ylabel="Wall stress (MPa)", title="4 mm wall, 9 m diameter")
    ax.legend(fontsize=7)
    fig.tight_layout()
    save(fig, 4, "fig04_stress")
    spec = [("F", "F", 1, 0), ("sigmaC", "sigmaC", 1, 0), ("pZero", "pZero", 1, 1)]
    for p_bar in (2, 4, 6):
        spec += [(f"hoop{'abc'[p_bar // 2 - 1]}", f"hoop{p_bar}", 1, 0), (f"ax{'abc'[p_bar // 2 - 1]}", f"ax{p_bar}", 1, 0)]
    write_macros(4, "No", N, spec)
    print(json.dumps(N, indent=1))


if __name__ == "__main__":
    main()
