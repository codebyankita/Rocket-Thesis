"""Chapter 21: why moving mass from the booster to the ground pays.
(1) Payload sensitivity of a Falcon-9-class two-stage rocket (sim.vehicles, Chapter 2 values) to extra
    first-stage dry mass (landing legs, for example) and to extra second-stage dry mass, at fixed ideal delta-v.
(2) Turnaround intervals computed from published dates [E].
Run: python -m thesis.ch21.figures.make_ch21
"""
from __future__ import annotations

from datetime import date

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import brentq

from sim.report import C1, C2, C3, INK2, W, outdir, save, write_macros
from sim.rocket import multistage_delta_v
from sim.vehicles import falcon9_class

OUT = outdir(21)
P_REF = 22_800.0          # kg, expendable LEO payload [E] (Wikipedia Falcon 9) used to fix the ideal delta-v


def stages(dm1=0.0, dm2=0.0):
    s1, s2 = falcon9_class()
    return [dict(c=s1.c_vac, m_dry=s1.m_dry + dm1, m_prop=s1.m_prop),
            dict(c=s2.c_vac, m_dry=s2.m_dry + dm2, m_prop=s2.m_prop)]


DV = sum(multistage_delta_v(stages(), P_REF))


def payload(dm1=0.0, dm2=0.0):
    return brentq(lambda p: sum(multistage_delta_v(stages(dm1, dm2), p)) - DV, 0.0, 60_000.0)


def main():
    N = {"dvIdeal": DV / 1e3}
    dms = np.linspace(0, 5000, 51)
    p1 = np.array([payload(dm1=d) for d in dms])
    p2 = np.array([payload(dm2=d) for d in dms])
    k1 = (P_REF - payload(dm1=1000.0)) / 1000.0           # kg payload lost per kg of stage-1 dry mass
    k2 = (P_REF - payload(dm2=1000.0)) / 1000.0
    N.update(lossOne=1000 * k1, lossTwo=1000 * k2, ratio=k2 / k1, perTonneOne=1 / k1)
    # turnaround intervals from published dates [E]
    N["bFourteenDays"] = (date(2025, 5, 27) - date(2025, 1, 16)).days      # caught Flight 7, reflown Flight 9
    N["catchFiveToSeven"] = (date(2025, 1, 16) - date(2024, 10, 13)).days  # first to second catch
    fig, ax = plt.subplots(figsize=(W * 0.6, 2.5))
    ax.plot(dms / 1e3, (P_REF - p1) / 1e3, color=C1, lw=1.5, label="extra booster (stage 1) dry mass")
    ax.plot(dms / 1e3, (P_REF - p2) / 1e3, color=C3, lw=1.5, label="extra upper-stage dry mass")
    ax.set(xlabel="Extra dry mass (t)", ylabel="Payload lost (t)", title="Falcon-9-class rocket, fixed ideal $\\Delta v$")
    ax.legend(fontsize=7)
    fig.tight_layout()
    save(fig, 21, "fig21_mass")
    spec = [(k, k, 1, 0 if k in ("lossOne", "lossTwo", "bFourteenDays", "catchFiveToSeven") else 2) for k in N]
    write_macros(21, "Nga", N, spec)
    print(N)


if __name__ == "__main__":
    main()
