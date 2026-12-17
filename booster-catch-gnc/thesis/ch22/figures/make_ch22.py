"""Chapter 22: point-to-point rocket flights between city pairs (our computation).
Minimum-energy ballistic arcs over a spherical, non-rotating Earth with no air [A]; time and apogee from
Kepler's equation; peak entry deceleration from the Allen-Eggers ballistic-entry result
a_max = V^2 sin(gamma) / (2 e H) [P: Allen and Eggers 1958], H = 7.2 km [A]; launch at 3 g [A].
City coordinates are standard values [E]. Run: python -m thesis.ch22.figures.make_ch22
"""
from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np

from sim.constants import G0
from sim.report import C1, C2, C3, INK2, W, outdir, save, write_macros

OUT = outdir(22)
MU, R = 398600.435507e9, 6371.0e3            # m^3/s^2 [P JPL]; mean Earth radius [E]
H = 7.2e3                                     # m, density scale height [A]
CITY = {"Los Angeles": (34.05, -118.24), "New York": (40.71, -74.01), "Paris": (48.86, 2.35),
        "Hong Kong": (22.32, 114.17), "Singapore": (1.35, 103.82), "Toronto": (43.65, -79.38),
        "London": (51.51, -0.13), "Sydney": (-33.87, 151.21)}
PAIRS = [("Hong Kong", "Singapore"), ("Los Angeles", "Toronto"), ("Los Angeles", "New York"),
         ("New York", "Paris"), ("London", "Sydney")]
SPACEX_MIN = {("Hong Kong", "Singapore"): 22, ("Los Angeles", "Toronto"): 24, ("Los Angeles", "New York"): 25,
              ("New York", "Paris"): 30}    # minutes shown by SpaceX in Sept 2017 [E] (TechCrunch)


def central_angle(a, b):
    (la1, lo1), (la2, lo2) = np.radians(CITY[a]), np.radians(CITY[b])
    return np.arccos(np.clip(np.sin(la1) * np.sin(la2) + np.cos(la1) * np.cos(la2) * np.cos(lo2 - lo1), -1, 1))


def min_energy(psi):
    """Minimum-energy ballistic arc between two points on the surface, central angle psi."""
    s = np.sin(psi / 2)
    v = np.sqrt(MU / R * 2 * s / (1 + s))
    gam = np.pi / 4 - psi / 4
    h = R * v * np.cos(gam)
    eps = v**2 / 2 - MU / R
    a = -MU / (2 * eps)
    e = np.sqrt(max(0.0, 1 - h**2 / (MU * a)))
    th = np.arccos((h**2 / (MU * R) - 1) / e)          # true anomaly at the surface (descending side)
    E = 2 * np.arctan(np.sqrt((1 - e) / (1 + e)) * np.tan(th / 2))
    M = E - e * np.sin(E)
    t = 2 * (np.pi - M) * np.sqrt(a**3 / MU)            # from -th to +th through apoapsis
    apo = a * (1 + e) - R
    acc = v**2 * np.sin(gam) / (2 * np.e * H)           # Allen-Eggers peak deceleration
    burn = v / (3 * G0 - G0)                            # crude: 3 g thrust, 1 g lost to gravity [A]
    return v, np.degrees(gam), t, apo, acc, burn


def main():
    N, rows = {}, []
    for k, (a, b) in enumerate(PAIRS):
        psi = central_angle(a, b)
        v, gam, t, apo, acc, burn = min_energy(psi)
        key = "ABCDE"[k]
        N.update({f"dist{key}": psi * R / 1e3, f"v{key}": v / 1e3, f"t{key}": t / 60, f"apo{key}": apo / 1e3,
                  f"g{key}": acc / G0, f"burn{key}": burn / 60})
        sx = SPACEX_MIN.get((a, b), "--")
        rows.append(f"{a}--{b} & {psi * R / 1e3:,.0f} & {v / 1e3:.2f} & {gam:.0f} & {apo / 1e3:,.0f} & "
                    f"{t / 60:.0f} & {acc / G0:.0f} & {sx} \\\\".replace(",", "{,}"))
    (OUT.parent.parent / "ch22_pairs_rows.tex").write_text("\n".join(rows) + "\n")
    psis = np.linspace(0.02, np.radians(179), 300)
    res = np.array([min_energy(p) for p in psis])
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.5))
    ax[0].plot(psis * R / 1e3, res[:, 2] / 60, color=C1, lw=1.5)
    ax[0].set(xlabel="Great-circle distance (km)", ylabel="Ballistic flight time (min)", title="(a) time in the arc")
    ax[1].plot(psis * R / 1e3, res[:, 4] / G0, color=C3, lw=1.5)
    ax[1].set(xlabel="Great-circle distance (km)", ylabel="Peak entry deceleration ($g$)", title="(b) ballistic entry")
    for k, (a, b) in enumerate(PAIRS):
        key = "ABCDE"[k]
        ax[0].plot(N[f"dist{key}"], N[f"t{key}"], "o", color=C2, ms=4)
        ax[1].plot(N[f"dist{key}"], N[f"g{key}"], "o", color=C2, ms=4)
    fig.tight_layout()
    save(fig, 22, "fig22_p2p")
    N["vOrbit"] = np.sqrt(MU / R) / 1e3
    # thrust per base area, Falcon 9 vs Starship Block 3 (values of Chapter 7) [E -> M]
    N["tpaF"] = 7.6 / (np.pi * 1.85**2)
    N["tpaS"] = 80.8 / (np.pi * 4.5**2)
    N["massRatioLen"] = 5000 / 549                      # liftoff mass ratio
    N["areaRatio"] = (4.5 / 1.85) ** 2
    write_macros(22, "Npp", N, [(k, k, 1, 0 if (not k.startswith("tpa")) and (k[0] in "dt" or k[0] == "g" or k.startswith("apo")) else (1 if k in ("massRatioLen", "areaRatio") else 2)) for k in N])
    print({k: round(float(v), 2) for k, v in N.items()})


if __name__ == "__main__":
    main()
