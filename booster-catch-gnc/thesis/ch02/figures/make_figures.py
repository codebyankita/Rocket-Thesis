"""Generate every Matplotlib figure of Chapter 2.

Run from the repo root:  python -m thesis.ch02.figures.make_figures
(or `make figures`). Requires sim/ch02_results.py to have been run first,
because the figures read its JSON so that plotted values match the text.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from sim.atmosphere import atmosphere
from sim.constants import G0, LAT_LC39A_DEG, LAT_STARBASE_DEG, OMEGA_EARTH, R_EARTH
from sim.rocket import earth_rotation_speed, payload_fraction_equal_stages, stopping_distance
from sim.vehicles import falcon9_class

OUT = Path(__file__).resolve().parent / "out"
N = json.loads((OUT / "ch02_numbers.json").read_text())

# Palette: categorical slots 1-4 of the reference palette, fixed order.
C1, C2, C3, C4 = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"
INK, INK2, GRID = "#0b0b0b", "#52514e", "#dcdcd8"

plt.rcParams.update({
    "font.family": "serif", "font.size": 9, "axes.titlesize": 9.5,
    "axes.labelsize": 9, "xtick.labelsize": 8, "ytick.labelsize": 8,
    "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6,
    "axes.spines.top": False, "axes.spines.right": False,
    "lines.linewidth": 1.6, "axes.axisbelow": True, "legend.frameon": False, "savefig.bbox": "tight",
})
W = 6.0  # inches, matches \textwidth of the thesis layout

S1, S2 = falcon9_class()


def save(fig, name):
    fig.savefig(OUT / f"{name}.pdf")
    fig.savefig(OUT / f"{name}.png", dpi=160)
    plt.close(fig)


def fig_thrust_altitude():
    z = np.linspace(0, 80e3, 400)
    p = np.array([atmosphere(zi)[1] for zi in z])
    T = S1.thrust_vac_engine - p * S1.A_e_engine
    isp = T / (S1.mdot_engine * G0)
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.4))
    ax[0].plot(z / 1e3, T / 1e3, color=C1)
    ax[0].set(xlabel="Altitude (km)", ylabel="Thrust per engine (kN)", title="Thrust rises as air pressure falls")
    ax[1].plot(z / 1e3, isp, color=C1)
    ax[1].set(xlabel="Altitude (km)", ylabel="Specific impulse (s)", title="Same curve, as specific impulse")
    for a in ax:
        a.axvline(10, color=INK2, lw=0.6, ls=":")
    ax[0].annotate(f"sea level {S1.thrust_sl_engine/1e3:.0f} kN", (0, S1.thrust_sl_engine / 1e3),
                   xytext=(12, S1.thrust_sl_engine / 1e3 + 2), color=INK2, fontsize=8)
    ax[0].annotate(f"vacuum {S1.thrust_vac_engine/1e3:.0f} kN", (80, S1.thrust_vac_engine / 1e3),
                   xytext=(40, S1.thrust_vac_engine / 1e3 - 18), color=INK2, fontsize=8)
    fig.tight_layout()
    save(fig, "fig02_03_thrust_altitude")


def fig_rocket_equation():
    mr = np.linspace(1, 25, 400)
    fig, ax = plt.subplots(figsize=(W, 3.0))
    for isp, col, lab in ((282, C1, "282 s (kerosene engine, sea level)"),
                          (348, C2, "348 s (kerosene engine, vacuum nozzle)"),
                          (450, C3, "450 s (hydrogen engine, vacuum)")):
        dv = isp * G0 * np.log(mr) / 1e3
        ax.plot(mr, dv, color=col)
        ax.text(25.3, dv[-1], lab, va="center", fontsize=8, color=INK)
    ax.axhline(N["dvIdealTotal"] / 1e3, color=INK2, lw=0.9, ls="--")
    ax.text(24.5, N["dvIdealTotal"] / 1e3 - 0.75,
            f"ideal $\\Delta v$ to a 200 km orbit in this chapter's model: {N['dvIdealTotal']/1e3:.2f} km/s",
            fontsize=8, color=INK2, ha="right", bbox=dict(fc="white", ec="none", pad=1.5))
    ax.set(xlabel="Mass ratio $m_0/m_f$", ylabel="Ideal $\\Delta v$ (km/s)", xlim=(1, 25), ylim=(0, 15),
           title="The rocket equation: each extra km/s costs exponentially more mass")
    save(fig, "fig02_04_rocket_equation")


def fig_gravity_loss_tw():
    n = np.linspace(1.0, 4.0, 300)
    fig, ax = plt.subplots(figsize=(W, 2.7))
    for mr, col in ((19.5, C1), (5.0, C2)):
        loss = S1.c_vac * (1 - 1 / mr) / n
        ax.plot(n, loss / 1e3, color=col)
        ax.text(4.05, loss[-1] / 1e3 + (0.07 if mr > 10 else -0.07), f"mass ratio {mr:g}", va="center", fontsize=8)
    ax.axvspan(0.8, 1.0, color=GRID, alpha=0.6)
    ax.text(0.83, 0.3, "cannot\nlift off", fontsize=8, color=INK2)
    ax.set(xlim=(0.8, 4.0), ylim=(0, 3.2), xlabel="Initial thrust-to-weight ratio $n = T/(m_0 g)$",
           ylabel="Gravity loss (km/s)",
           title="Vertical climb: a weaker engine loses more $\\Delta v$ to gravity")
    save(fig, "fig02_07_gravity_loss_tw")


def fig_staging():
    dv, c = N["dvIdealTotal"], 3250.0
    ns = np.arange(1, 6)
    fig, ax = plt.subplots(figsize=(W, 2.7))
    for eps, col in ((0.06, C1), (0.10, C2)):
        pf = [100 * payload_fraction_equal_stages(dv, c, eps, int(k)) for k in ns]
        ax.plot(ns, pf, color=col, marker="o", ms=5)
        ax.text(5.1, pf[-1], f"$\\varepsilon$ = {eps:.2f}", va="center", fontsize=8)
    ax.set(xticks=ns, xlim=(0.8, 5.6), xlabel="Number of identical stages", ylabel="Payload fraction (%)",
           title=f"Staging: big gain from 1 to 2 stages, small gain after 3 ($\\Delta v$ = {dv/1e3:.2f} km/s, c = 3.25 km/s)")
    save(fig, "fig02_08_staging")


def fig_earth_rotation():
    lat = np.linspace(0, 90, 300)
    fig, ax = plt.subplots(figsize=(W, 2.6))
    ax.plot(lat, earth_rotation_speed(lat), color=C1)
    for la, name, dx, dy, ha in ((LAT_STARBASE_DEG, "Starbase", -4, -95, "right"),
                                 (LAT_LC39A_DEG, "LC-39A", 8, 30, "left")):
        v = earth_rotation_speed(la)
        ax.plot(la, v, "o", color=C1, ms=6, mec="white", mew=1.5)
        ax.annotate(f"{name}: {v:.0f} m/s", (la, v), xytext=(la + dx, v + dy), fontsize=8, ha=ha,
                    arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    ax.set(xlabel="Launch-site latitude (degrees)", ylabel="Free eastward speed (m/s)", xlim=(0, 90), ylim=(0, 500),
           title="Earth's rotation gives an eastward launch a head start")
    save(fig, "fig02_10_earth_rotation")


def _trajectory():
    from sim.point_mass_2d import fly_two_stage
    from sim.ch02_results import KICK
    kick = dict(KICK, alpha_kick_deg=N["kickDeg"])
    return fly_two_stage(S1, S2, N["payloadExp"], N["ltA"], N["ltB"], kick=kick)


def fig_ascent():
    b1, b2 = _trajectory()
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
    ax[0].plot(b1.y[3] / 1e3, b1.y[2] / 1e3, color=C1, label="stage 1")
    ax[0].plot(b2.y[3] / 1e3, b2.y[2] / 1e3, color=C2, label="stage 2")
    ax[0].plot(b1.y[3, -1] / 1e3, b1.y[2, -1] / 1e3, "o", color=INK, ms=4)
    ax[0].annotate("MECO and separation", (b1.y[3, -1] / 1e3, b1.y[2, -1] / 1e3), xytext=(250, 40), fontsize=8,
                   arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    ax[0].set(xlabel="Downrange (km)", ylabel="Altitude (km)", title="Path over the ground")
    ax[0].legend(loc="lower right", fontsize=8)
    ax[1].plot(b1.t, b1.y[0] / 1e3, color=C1)
    ax[1].plot(b2.t, b2.y[0] / 1e3, color=C2)
    ax[1].set(xlabel="Time (s)", ylabel="Speed (km/s)", title="Speed")
    fig.tight_layout()
    save(fig, "fig02_06a_ascent")


def fig_losses():
    cats = [("Gravity", "Grav", C1), ("Drag", "Drag", C2), ("Steering", "Steer", C3), ("Back-pressure", "Press", C4)]
    fig, ax = plt.subplots(figsize=(W, 1.9))
    for row, st in ((1, "One"), (0, "Two")):
        left = 0.0
        for name, key, col in cats:
            v = N[f"loss{key.lower()}{st}"]
            ax.barh(row, v, left=left, color=col, height=0.55, edgecolor="white", linewidth=1.0,
                    label=name if row == 1 else None)
            if v > 60:
                ax.text(left + v / 2, row, f"{v:.0f}", ha="center", va="center", fontsize=8, color="white")
            left += v
        ax.text(left + 15, row, f"{left:.0f} m/s", va="center", fontsize=8, color=INK)
    ax.set(yticks=[1, 0], yticklabels=["Stage 1", "Stage 2"], xlabel="$\\Delta v$ lost (m/s)",
           xlim=(0, 1500), title="Where the $\\Delta v$ goes: gravity dominates (model, expendable ascent)")
    ax.grid(axis="y", visible=False)
    ax.legend(ncol=2, loc="lower right", fontsize=8)
    save(fig, "fig02_06_losses")


def fig_dv_budget():
    steps = [("Ideal, stage 1", N["dvIdealOne"]), ("Ideal, stage 2", N["dvIdealTwo"]),
             ("Gravity", -(N["lossgravOne"] + N["lossgravTwo"])),
             ("Drag", -(N["lossdragOne"] + N["lossdragTwo"])),
             ("Steering", -(N["losssteerOne"] + N["losssteerTwo"])),
             ("Back-pressure", -(N["losspressOne"] + N["losspressTwo"]))]
    fig, ax = plt.subplots(figsize=(W, 2.9))
    level = 0.0
    for i, (lab, v) in enumerate(steps):
        col = C1 if v > 0 else C2
        bottom = level if v > 0 else level + v
        ax.bar(i, abs(v) / 1e3, bottom=bottom / 1e3, color=col, width=0.62, edgecolor="white")
        ax.text(i, (level + max(v, 0)) / 1e3 + 0.15, f"{v:+,.0f}", ha="center", fontsize=8)
        level += v
    level += 1.0  # the model starts from 1 m/s (avoids dividing by v = 0)
    ax.bar(len(steps), level / 1e3, color=INK2, width=0.62)
    ax.text(len(steps), level / 1e3 + 0.15, f"{level:,.0f}", ha="center", fontsize=8)
    ax.axhline(N["vCirc"] / 1e3, color=INK2, ls="--", lw=0.8)
    ax.text(2.6, N["vCirc"] / 1e3 - 0.55, "circular speed at 200 km", fontsize=8, color=INK2)
    ax.set_xticks(range(len(steps) + 1), ["Ideal\nstage 1", "Ideal\nstage 2", "Gravity", "Drag",
                                          "Steering", "Back-\npressure", "Orbit\nspeed"], fontsize=7.5)
    ax.set(ylabel="Speed (km/s)", ylim=(0, 11),
           title="$\\Delta v$ budget to a 200 km orbit (model, non-rotating Earth): ideal minus losses equals orbit speed")
    ax.grid(axis="x", visible=False)
    save(fig, "fig02_13_dv_budget")


def fig_landing():
    v = np.linspace(0, 300, 300)
    m = N["mLand"]
    fig, ax = plt.subplots(figsize=(W, 2.6))
    for n, col in ((1, C1), (3, C2)):
        a = n * S1.thrust_sl_engine / m
        h = np.array([stopping_distance(vi, a) for vi in v])
        ax.plot(v, h, color=col)
        ax.text(302, h[-1], f"{n} engine{'s' if n > 1 else ''}", va="center", fontsize=8)
    ax.axvline(N["vTerminal"], color=INK2, ls="--", lw=0.8)
    ax.text(N["vTerminal"] - 4, 1500, f"terminal speed\n{N['vTerminal']:.0f} m/s", ha="right", fontsize=8, color=INK2)
    ax.set(xlabel="Downward speed at ignition (m/s)", ylabel="Height needed to stop (m)", xlim=(0, 300), ylim=(0, 1800),
           title=f"Landing burn: ignition height grows with speed squared (booster mass {m/1e3:.1f} t, model)")
    save(fig, "fig02_14_landing_burn")


def fig_payload_reserve():
    from sim.ch02_results import solve_orbit
    res = np.linspace(0, 40e3, 9)
    pay = []
    guess = (0.32, -0.53, 22.6)
    for r in res:
        s = solve_orbit(reserve=float(r), guess=guess)
        pay.append(s["payload"])
        guess = (s["a"], s["b"] * 1e3, s["payload"] / 1e3)
    pay = np.array(pay)
    fig, ax = plt.subplots(figsize=(W, 2.8))
    ax.plot(res / 1e3, pay / 1e3, color=C1)
    for key, lab, col in (("Ship", "drone ship", C2), ("Rtls", "return to launch site", C3)):
        ax.plot(N[f"reserve{key}"] / 1e3, N[f"payload{key}"] / 1e3, "o", color=col, ms=7, mec="white", mew=1.5)
        ax.annotate(f"{lab}: {N[f'payload{key}']/1e3:.1f} t (-{N[f'penalty{key}']:.0f}%)",
                    (N[f"reserve{key}"] / 1e3, N[f"payload{key}"] / 1e3), xytext=(8, 6),
                    textcoords="offset points", fontsize=8)
    ax.plot(0, N["payloadExp"] / 1e3, "o", color=C1, ms=7, mec="white", mew=1.5)
    ax.annotate(f"expendable: {N['payloadExp']/1e3:.1f} t", (0, N["payloadExp"] / 1e3), xytext=(8, 6),
                textcoords="offset points", fontsize=8)
    ax.set(xlabel="Stage-1 propellant held back for recovery (t)", ylabel="Payload to 200 km orbit (t)",
           xlim=(-1, 41), ylim=(14, 24.5), title="The price of reuse: every tonne kept for landing is payload not flown (model)")
    save(fig, "fig02_12_payload_reserve")

    # Sensitivity of the drone-ship case to the assumed entry-burn dv,
    # read off this curve (reserve from Eq. 2.reserve, payload interpolated).
    sens = {}
    for dv_entry in (300.0, 500.0, 800.0, 1200.0):
        r = S1.m_dry * (np.exp(N["landDVdry"] / S1.c_sl) * np.exp(dv_entry / S1.c_vac) - 1.0)
        p = float(np.interp(r, res, pay))
        sens[str(int(dv_entry))] = dict(reserve=r, payload=p, penalty=100 * (1 - p / N["payloadExp"]))
    sens["curve"] = dict(reserve=res.tolist(), payload=pay.tolist())
    (OUT / "ch02_sensitivity.json").write_text(json.dumps(sens, indent=2))


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    for f in (fig_thrust_altitude, fig_rocket_equation, fig_gravity_loss_tw, fig_staging,
              fig_earth_rotation, fig_ascent, fig_losses, fig_dv_budget, fig_landing,
              fig_payload_reserve):
        f()
        print("made", f.__name__, flush=True)
