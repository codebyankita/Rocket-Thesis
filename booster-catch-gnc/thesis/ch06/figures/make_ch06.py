"""Chapter 6: orbital mechanics numbers (vis-viva, Hohmann, plane change, patched conics) and the
propellant-transfer example. GM values: JPL Solar System Dynamics, astrodynamic parameters (DE440) [P].
Run: python -m thesis.ch06.figures.make_ch06
"""
from __future__ import annotations

import json

import matplotlib.pyplot as plt
import numpy as np

from sim.constants import G0
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(6)
MU_E, MU_M, MU_MARS, MU_S = 398600.435507e9, 4902.800118e9, 42828.375816e9, 1.32712440041279419e20   # m^3/s^2 [P]
AU = 149597870700.0                                     # m [P]
R_E = 6378137.0                                         # m, WGS84 [P]
R_MOON, R_MARS = 1737.4e3, 3389.5e3                      # m, mean radii [E]
D_MOON = 384400e3                                       # m, mean Earth-Moon distance [E]
A_MARS = 1.523679 * AU                                  # m, Mars semi-major axis [E]
R_GEO = 42164e3                                         # m, geostationary radius [E]


def vis_viva(mu, r, a):
    return np.sqrt(mu * (2 / r - 1 / a))


def hohmann(mu, r1, r2):
    a = (r1 + r2) / 2
    dv1 = vis_viva(mu, r1, a) - np.sqrt(mu / r1)
    dv2 = np.sqrt(mu / r2) - vis_viva(mu, r2, a)
    return dv1, dv2, np.pi * np.sqrt(a**3 / mu)


def main():
    N = {}
    r_leo = R_E + 400e3
    N["vLeo"] = np.sqrt(MU_E / r_leo) / 1e3
    N["periodLeo"] = 2 * np.pi * np.sqrt(r_leo**3 / MU_E) / 60
    # LEO -> GEO
    d1, d2, tt = hohmann(MU_E, r_leo, R_GEO)
    N.update(geoOne=d1 / 1e3, geoTwo=d2 / 1e3, geoTot=(d1 + d2) / 1e3, geoTime=tt / 3600)
    # plane change of 28.5 deg combined with circularisation at GEO (law of cosines)
    i = np.radians(28.5)
    va = vis_viva(MU_E, R_GEO, (r_leo + R_GEO) / 2)
    vc = np.sqrt(MU_E / R_GEO)
    d2c = np.sqrt(va**2 + vc**2 - 2 * va * vc * np.cos(i))
    N.update(geoTwoPlane=d2c / 1e3, geoTotPlane=(d1 + d2c) / 1e3, leoPlane=2 * N["vLeo"] * np.sin(i / 2))
    # Moon: Hohmann-like LEO -> lunar distance, ignoring the Moon's gravity for the departure
    t1, _, tm = hohmann(MU_E, r_leo, D_MOON)
    N.update(tli=t1 / 1e3, tliDays=tm / 86400)
    # arrival: v_inf at the Moon (Moon moves at its circular speed), capture into 100 km circular orbit
    v_ap = vis_viva(MU_E, D_MOON, (r_leo + D_MOON) / 2)
    v_moon = np.sqrt(MU_E / D_MOON)
    vinf_m = v_moon - v_ap
    r_llo = R_MOON + 100e3
    loi = np.sqrt(vinf_m**2 + 2 * MU_M / r_llo) - np.sqrt(MU_M / r_llo)
    land = np.sqrt(MU_M / r_llo)                         # ideal: cancel orbital speed (no gravity loss)
    N.update(loi=loi / 1e3, lunarLand=land / 1e3)
    # Mars: patched-conic Hohmann, departure from 400 km LEO
    a_t = (AU + A_MARS) / 2
    vinf_e = vis_viva(MU_S, AU, a_t) - np.sqrt(MU_S / AU)
    vinf_mars = np.sqrt(MU_S / A_MARS) - vis_viva(MU_S, A_MARS, a_t)
    tmi = np.sqrt(vinf_e**2 + 2 * MU_E / r_leo) - np.sqrt(MU_E / r_leo)
    N.update(vinfE=vinf_e / 1e3, cThree=(vinf_e / 1e3) ** 2, tmi=tmi / 1e3, marsDays=np.pi * np.sqrt(a_t**3 / MU_S) / 86400,
             vinfMars=vinf_mars / 1e3, marsEntry=np.sqrt(vinf_mars**2 + 2 * MU_MARS / (R_MARS + 125e3)) / 1e3)

    # deorbit: lower the perigee of the 400 km circular orbit to 50 km (one burn at apogee)
    rp = R_E + 50e3
    N["deorbit"] = (np.sqrt(MU_E / r_leo) - vis_viva(MU_E, r_leo, (r_leo + rp) / 2))   # m/s
    N["entrySpeed"] = vis_viva(MU_E, R_E + 120e3, (r_leo + rp) / 2) / 1e3          # at 120 km, km/s
    N["deorbitFrac"] = 100 * N["deorbit"] / (1e3 * N["vLeo"])

    # ---- propellant transfer example [A] -----------------------------------------------------
    m_dry, m_pay, isp, m_prop_full = 120e3, 100e3, 380.0, 1500e3   # dry [A], payload [A], Isp [E target], prop [E]
    m_left = 50e3                                                 # propellant left on arrival in LEO [A]
    m_tanker = 100e3                                              # propellant delivered per tanker flight [A]
    mp = np.linspace(0, m_prop_full, 300)
    dv = isp * G0 * np.log((m_dry + m_pay + mp) / (m_dry + m_pay)) / 1e3
    N.update(dvLeft=isp * G0 * np.log((m_dry + m_pay + m_left) / (m_dry + m_pay)) / 1e3,
             dvFull=dv[-1], tankers=np.ceil((m_prop_full - m_left) / m_tanker))
    need_mars = tmi / 1e3
    mp_mars = (m_dry + m_pay) * (np.exp(need_mars * 1e3 / (isp * G0)) - 1)
    N.update(propMars=mp_mars / 1e3, tankersMars=np.ceil(max(0, mp_mars - m_left) / m_tanker))
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.7))
    budgets = [("LEO to GEO\n(+28.5° plane)", N["geoTotPlane"]), ("TLI", N["tli"]), ("Lunar orbit\ninsertion", N["loi"]),
               ("Lunar landing\n(ideal)", N["lunarLand"]), ("Trans-Mars\ninjection", N["tmi"])]
    ax[0].barh([b[0] for b in budgets], [b[1] for b in budgets], color=[C1, C2, C2, C2, C3])
    ax[0].invert_yaxis()
    ax[0].set(xlabel="$\\Delta v$ (km/s)", title="(a) manoeuvres from a 400 km orbit")
    ax[0].tick_params(axis="y", labelsize=7)
    ax[1].plot(mp / 1e3, dv, color=C1, lw=1.5)
    ax[1].axhline(need_mars, color=C3, ls="--", lw=1); ax[1].text(700, need_mars - 0.5, "trans-Mars injection", fontsize=7, color=C3)
    ax[1].axvline(m_left / 1e3, color=INK2, ls=":", lw=1); ax[1].text(m_left / 1e3 + 20, 0.4, "left after launch", fontsize=7, color=INK2)
    ax[1].set(xlabel="Propellant in the ship (t)", ylabel="$\\Delta v$ available (km/s)", title="(b) why refill in orbit")
    fig.tight_layout()
    save(fig, 6, "fig06_budgets")
    N["synodicMonths"] = 12 / (1 - (AU / A_MARS) ** 1.5)          # Earth-Mars synodic period, months
    dig = dict(tankers=0, tankersMars=0, propMars=0, deorbit=0, marsDays=0, periodLeo=1, synodicMonths=0, tliDays=1, geoTime=1, deorbitFrac=1)
    write_macros(6, "Na", N, [(k, k, 1, dig.get(k, 2)) for k in N])
    print(json.dumps(N, indent=1, default=float))


if __name__ == "__main__":
    main()
