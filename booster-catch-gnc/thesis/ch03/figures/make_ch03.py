"""Chapter 3 figures and numbers: nozzle physics and propellant comparison.

Thermochemistry: NASA CEA (Gordon and McBride 1994, NASA RP-1311) through the RocketCEA wrapper,
shifting equilibrium, ideal (no losses). Liquid densities: CoolProp reference equations of state
(Bell et al. 2014) at the normal boiling point; RP-1 density from its specification range [E].
Run: python -m thesis.ch03.figures.make_ch03
"""
from __future__ import annotations

import json
import warnings

import matplotlib.pyplot as plt
import numpy as np

from sim.constants import G0
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

warnings.filterwarnings("ignore")
OUT = outdir(3)
P_SL = 1.01325  # bar


def cea(ox, fuel):
    from rocketcea.cea_obj_w_units import CEA_Obj
    return CEA_Obj(oxName=ox, fuelName=fuel, pressure_units="Bar", cstar_units="m/s",
                   temperature_units="K", isp_units="sec")


def isp_amb(c, pc, mr, eps, pamb):
    return float(c.estimate_Ambient_Isp(Pc=pc, MR=mr, eps=eps, Pamb=pamb)[0])


def main():
    N = {}
    ch4 = cea("LOX", "CH4")
    # ---- Raptor-like engine (reported numbers [E], model [M]) ----------------------------
    pc, mr, eps_sl, eps_vac = 330.0, 3.6, 34.34, 80.0
    T_sl = 2452e3                                   # N, Raptor 3 sea-level thrust [E]
    isp_vac = ch4.get_Isp(Pc=pc, MR=mr, eps=eps_sl)
    isp_sl = isp_amb(ch4, pc, mr, eps_sl, P_SL)
    cstar = ch4.get_Cstar(Pc=pc, MR=mr)
    Tc = ch4.get_Tcomb(Pc=pc, MR=mr)
    pe = pc / ch4.get_PcOvPe(Pc=pc, MR=mr, eps=eps_sl)
    mdot = T_sl / (isp_sl * G0)
    At = mdot * cstar / (pc * 1e5)
    dt = 2 * np.sqrt(At / np.pi)
    de = dt * np.sqrt(eps_sl)
    isp_rvac = ch4.get_Isp(Pc=pc, MR=mr, eps=eps_vac)
    eps_matched = ch4.get_eps_at_PcOvPe(Pc=pc, MR=mr, PcOvPe=pc / P_SL)
    N.update(ispVac=isp_vac, ispSL=isp_sl, cstar=cstar, Tc=Tc, pe=pe, mdot=mdot, dthroat=100 * dt, dexit=de,
             ispRvac=isp_rvac, epsMatched=eps_matched, ispSLmax=max(isp_amb(ch4, p, m, eps_sl, P_SL)
                                                                      for p in (300, 330, 350) for m in (3.2, 3.4, 3.6, 3.8)))
    # MR scan
    mrs = np.linspace(2.6, 4.4, 19)
    best_mr = mrs[int(np.argmax([ch4.get_Isp(Pc=pc, MR=m, eps=eps_sl) for m in mrs]))]
    N["mrBest"] = best_mr

    # ---- nozzle figure ------------------------------------------------------------------
    eps = np.geomspace(2, 200, 80)
    vac = [ch4.get_Isp(Pc=pc, MR=mr, eps=e) for e in eps]
    sl = [isp_amb(ch4, pc, mr, e, P_SL) for e in eps]
    pex = np.array([pc / ch4.get_PcOvPe(Pc=pc, MR=mr, eps=e) for e in eps])
    sep = pex < 0.4 * P_SL                            # Summerfield-type separation estimate [A]
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.7))
    ax[0].semilogx(eps, vac, color=C1, lw=1.5, label="vacuum")
    ax[0].semilogx(eps, sl, color=C2, lw=1.5, label="sea level (ideal)")
    ax[0].semilogx(eps[sep], np.array(sl)[sep], color=C2, lw=3, alpha=0.35, label="sea level: flow may separate")
    for e, lab in ((eps_sl, "Raptor"), (eps_vac, "RVac")):
        ax[0].axvline(e, color=INK2, ls=":", lw=1)
        ax[0].text(e * 1.05, 300, lab, fontsize=7, rotation=90, color=INK2)
    ax[0].set(xlabel="Expansion ratio $A_e/A_t$", ylabel="Ideal $I_{sp}$ (s)", title="(a) CH$_4$/O$_2$, 330 bar, MR 3.6",
              ylim=(280, 390))
    ax[0].legend(fontsize=6.5, loc="lower left")
    ax[1].loglog(eps, pex, color=C3, lw=1.5)
    ax[1].axhline(P_SL, color=INK2, ls="--", lw=1)
    ax[1].text(2.2, P_SL * 1.15, "sea-level air pressure", fontsize=7, color=INK2)
    ax[1].axvline(eps_matched, color=C4, ls=":", lw=1)
    ax[1].set(xlabel="Expansion ratio $A_e/A_t$", ylabel="Exit pressure (bar)", title="(b) exit pressure")
    fig.tight_layout()
    save(fig, 3, "fig03_nozzle")

    # ---- propellant comparison ----------------------------------------------------------
    import CoolProp.CoolProp as CP
    rho = {k: CP.PropsSI("D", "P", 101325, "Q", 0, k) for k in ("Oxygen", "Methane", "Hydrogen")}
    rho_rp1 = 810.0                                    # kg/m^3, RP-1 typical [E]
    props = [("RP-1", "RP-1", 2.36, rho_rp1), ("CH$_4$", "CH4", 3.6, rho["Methane"]), ("H$_2$", "LH2", 6.0, rho["Hydrogen"])]
    pc2, eps2 = 100.0, 40.0                            # common comparison point [A]
    rows = []
    for lab, f, m_r, rf in props:
        c = cea("LOX", f)
        # mixture ratio for best vacuum Isp near the typical value
        ms = np.linspace(0.6 * m_r, 1.4 * m_r, 25)
        isps = [c.get_Isp(Pc=pc2, MR=m, eps=eps2) for m in ms]
        isp_typ = c.get_Isp(Pc=pc2, MR=m_r, eps=eps2)
        bulk = (1 + m_r) / (m_r / rho["Oxygen"] + 1 / rf)
        rows.append(dict(label=lab, fuel=f, mr=m_r, isp=isp_typ, isp_best=max(isps), mr_best=float(ms[int(np.argmax(isps))]),
                         rho_fuel=rf, bulk=bulk, Tc=c.get_Tcomb(Pc=pc2, MR=m_r)))
    N.update(rhoLOX=rho["Oxygen"], rhoCH=rho["Methane"], rhoH=rho["Hydrogen"], tbCH=CP.PropsSI("T", "P", 101325, "Q", 0, "Methane"),
             tbOX=CP.PropsSI("T", "P", 101325, "Q", 0, "Oxygen"), tbH=CP.PropsSI("T", "P", 101325, "Q", 0, "Hydrogen"))
    for r, k in zip(rows, ("RP", "CH", "H")):
        N[f"isp{k}"], N[f"bulk{k}"], N[f"mr{k}"] = r["isp"], r["bulk"], r["mr"]
        # delta-v from a fixed tank volume V with dry mass fraction: illustrate density effect
    # volume-limited example: same tank volume 1000 m^3, dry mass 100 t [A]
    V, md = 1000.0, 100e3
    for r, k in zip(rows, ("RP", "CH", "H")):
        mp = r["bulk"] * V
        N[f"dv{k}"] = r["isp"] * G0 * np.log((md + mp) / md) / 1e3
    fig, ax = plt.subplots(1, 3, figsize=(W, 2.4))
    labs = [r["label"] for r in rows]
    cols = [C2, C1, C3]
    ax[0].bar(labs, [r["isp"] for r in rows], color=cols); ax[0].set(ylabel="Ideal vacuum $I_{sp}$ (s)", ylim=(300, 470), title="(a) efficiency")
    ax[1].bar(labs, [r["bulk"] for r in rows], color=cols); ax[1].set(ylabel="Bulk density (kg/m$^3$)", title="(b) density with LOX")
    ax[2].bar(labs, [N["dvRP"], N["dvCH"], N["dvH"]], color=cols); ax[2].set(ylabel="$\\Delta v$ (km/s)", title="(c) same tank volume")
    fig.tight_layout()
    save(fig, 3, "fig03_propellants")

    # ---- throttle: minimum thrust vs landing weight -------------------------------------
    N["rapMinT"] = 0.40 * 2452.0                        # kN, one Raptor at 40 % [E]
    N["merMinT"] = 0.40 * 845.0                         # kN, one Merlin at 40 % [E]
    spec = [("ispVac", "ispVac", 1, 0), ("ispSL", "ispSL", 1, 0), ("ispSLmax", "ispSLmax", 1, 0), ("cstar", "cstar", 1, 0),
            ("Tc", "Tc", 1, 0), ("pe", "pe", 1, 2), ("mdot", "mdot", 1, 0), ("dthroat", "dthroat", 1, 0),
            ("dexit", "dexit", 1, 2), ("ispRvac", "ispRvac", 1, 0), ("epsMatched", "epsMatched", 1, 0), ("mrBest", "mrBest", 1, 1),
            ("rhoLOX", "rhoLOX", 1, 0), ("rhoCH", "rhoCH", 1, 0), ("rhoH", "rhoH", 1, 0),
            ("tbCH", "tbCH", 1, 0), ("tbOX", "tbOX", 1, 0), ("tbH", "tbH", 1, 0), ("rapMinT", "rapMinT", 1, 0), ("merMinT", "merMinT", 1, 0)]
    for k in ("RP", "CH", "H"):
        spec += [(f"isp{k}", f"isp{k}", 1, 0), (f"bulk{k}", f"bulk{k}", 1, 0), (f"mr{k}", f"mr{k}", 1, 1), (f"dv{k}", f"dv{k}", 1, 1)]
    write_macros(3, "Nf", N, spec)
    (OUT / "ch03_props.json").write_text(json.dumps(rows, indent=1, default=float))
    print(json.dumps(N, indent=1, default=float))
    print(json.dumps(rows, indent=1, default=float))


if __name__ == "__main__":
    main()
