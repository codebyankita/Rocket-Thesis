"""Chapter 5 figures and numbers: atmosphere, max-Q, falling booster, entry heating, gusts.
Run: python -m thesis.ch05.figures.make_ch05
"""
from __future__ import annotations

import json

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp

from sim import ch02_results as R
from sim.atmosphere import atmosphere
from sim.constants import G0
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(5)
# US Standard Atmosphere 1976: published layer-base pressures (Pa) at 11, 20, 32, 47 km geopotential [P]
US76_BASE = {11000: 22632.06, 20000: 5474.889, 32000: 868.0187, 47000: 110.9063}
K_SG = 1.7415e-4      # Sutton-Graves constant for air, SI (kg^0.5 / m), as commonly quoted [E]


def atmosphere_check():
    from sim.atmosphere import geopotential
    from sim.constants import R_EARTH
    err = 0.0
    for hgp, p_ref in US76_BASE.items():
        z = R_EARTH * hgp / (R_EARTH - hgp)          # geometric altitude of that geopotential height
        p = atmosphere(z)[1]
        err = max(err, abs(p - p_ref) / p_ref)
    return err


def falling_booster(v0=-1200.0, h0=70e3, m=275e3, cd=1.2, D=9.0, rn=4.5, burn=None):
    """Vertical fall, engines first (1-D) [A]. burn: (h_start, decel) optional entry burn.
    Returns dict of arrays: t, h, v, q, heat flux (W/m^2), deceleration (g)."""
    A = np.pi * (D / 2) ** 2

    def f(t, y):
        h, v = y
        rho = atmosphere(max(h, 0.0))[2]
        drag = 0.5 * rho * v * v * cd * A / m        # opposes motion (v < 0, so drag is upward)
        a = -G0 + drag
        return [v, a]

    ev = lambda t, y: y[0] - 1000.0
    ev.terminal = True
    sol = solve_ivp(f, (0, 400), [h0, v0], max_step=0.2, events=ev, rtol=1e-8)
    h, v = sol.y
    rho = np.array([atmosphere(max(x, 0.0))[2] for x in h])
    q = 0.5 * rho * v**2
    heat = K_SG * np.sqrt(rho / rn) * np.abs(v) ** 3
    decel = (0.5 * rho * v**2 * cd * A / m) / G0
    return dict(t=sol.t, h=h, v=v, q=q, heat=heat, decel=decel)


def gust_series(sigma=1.5, tau=5.0, dt=0.05, T=600.0, seed=5):
    rng = np.random.default_rng(seed)
    n = int(T / dt)
    phi = np.exp(-dt / tau)
    g = np.zeros(n)
    for k in range(1, n):
        g[k] = phi * g[k - 1] + np.sqrt(1 - phi**2) * sigma * rng.normal()
    return np.arange(n) * dt, g


def main():
    N = {}
    N["usErr"] = 100 * atmosphere_check()
    # ---- atmosphere figure + max-Q from the Chapter 2 ascent -------------------------------
    z = np.linspace(0, 86e3, 400)
    TT, PP, RR, AA = np.array([atmosphere(x) for x in z]).T
    sol = R.solve_orbit()
    b1 = sol["b1"]
    t, v, h = b1.t, b1.y[0], b1.y[2]
    rho = np.array([atmosphere(max(x, 0.0))[2] for x in h])
    a = np.array([atmosphere(max(x, 0.0))[3] for x in h])
    q = 0.5 * rho * v**2
    M = v / a
    i = int(np.argmax(q))
    N.update(maxQ=q[i] / 1e3, tMaxQ=t[i], hMaxQ=h[i] / 1e3, machMaxQ=M[i], vMaxQ=v[i])
    i1 = int(np.argmin(np.abs(M - 1.0)))
    N.update(tMachOne=t[i1], hMachOne=h[i1] / 1e3)
    fig, ax = plt.subplots(1, 3, figsize=(W, 2.6))
    ax[0].plot(TT, z / 1e3, color=C1); ax[0].set(xlabel="Temperature (K)", ylabel="Altitude (km)", title="(a) US76")
    ax[1].semilogx(RR, z / 1e3, color=C2); ax[1].set(xlabel="Density (kg/m$^3$)", title="(b) density")
    ax[2].plot(t, q / 1e3, color=C3, lw=1.4, label="dynamic pressure")
    ax2 = ax[2].twinx(); ax2.plot(t, M, color=C4, lw=1.1, ls="--", label="Mach"); ax2.set_ylabel("Mach", color=C4)
    ax[2].axvline(t[i], color=INK2, ls=":", lw=1)
    ax[2].set(xlabel="Time after liftoff (s)", ylabel="$q$ (kPa)", title="(c) Chapter 2 ascent")
    fig.tight_layout()
    save(fig, 5, "fig05_atmosphere")

    # ---- falling booster: speed, q, heating ------------------------------------------------
    cases = {"1.2 km/s": falling_booster(v0=-1200.0), "2.0 km/s": falling_booster(v0=-2000.0),
             "0.6 km/s": falling_booster(v0=-600.0)}
    fig, ax = plt.subplots(1, 3, figsize=(W, 2.6))
    for (lab, d), col in zip(cases.items(), (C1, C2, C3)):
        ax[0].plot(-d["v"], d["h"] / 1e3, color=col, label=f"start {lab}")
        ax[1].plot(d["heat"] / 1e3, d["h"] / 1e3, color=col)
        ax[2].plot(d["decel"], d["h"] / 1e3, color=col)
    # terminal velocity near the ground
    A = np.pi * 4.5**2
    hh = np.linspace(1000, 40e3, 100)
    vt = [np.sqrt(2 * 275e3 * G0 / (atmosphere(x)[2] * 1.2 * A)) for x in hh]
    ax[0].plot(vt, hh / 1e3, color=INK2, ls=":", lw=1, label="terminal speed")
    ax[0].set(xlabel="Falling speed (m/s)", ylabel="Altitude (km)", title="(a) speed", xlim=(0, 2100))
    ax[0].legend(fontsize=6)
    ax[1].set(xlabel="Stagnation heat flux (kW/m$^2$)", title="(b) heating (Sutton--Graves)")
    ax[2].set(xlabel="Drag deceleration ($g$)", title="(c) deceleration")
    fig.tight_layout()
    save(fig, 5, "fig05_falling")
    for lab, key in (("0.6 km/s", "S"), ("1.2 km/s", "M"), ("2.0 km/s", "F")):
        d = cases[lab]
        N[f"heat{key}"] = float(np.max(d["heat"]) / 1e3)
        N[f"q{key}"] = float(np.max(d["q"]) / 1e3)
        N[f"g{key}"] = float(np.max(d["decel"]))
        N[f"vEnd{key}"] = float(-d["v"][-1])
        N[f"hHeat{key}"] = float(d["h"][int(np.argmax(d["heat"]))] / 1e3)
    N["vTermSL"] = float(np.sqrt(2 * 275e3 * G0 / (1.225 * 1.2 * A)))
    N["heatRatio"] = N["heatF"] / N["heatM"]

    # ---- gust model -------------------------------------------------------------------------
    tg, g = gust_series()
    f = np.fft.rfftfreq(len(g), 0.05)
    P = np.abs(np.fft.rfft(g - g.mean())) ** 2 * 0.05 / len(g) * 2
    Pth = 2 * 1.5**2 * 5.0 / (1 + (2 * np.pi * f * 5.0) ** 2)
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.4))
    ax[0].plot(tg[:2400], g[:2400], color=C1, lw=0.8); ax[0].set(xlabel="Time (s)", ylabel="Gust (m/s)", title="(a) one gust record")
    ax[1].loglog(f[1:], P[1:], color=C1, lw=0.4, alpha=0.5, label="simulated")
    ax[1].loglog(f[1:], Pth[1:], color=C2, lw=1.4, label="theory")
    ax[1].set(xlabel="Frequency (Hz)", ylabel="PSD (m$^2$/s$^2$/Hz)", title="(b) spectrum", ylim=(1e-5, 1e2))
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    save(fig, 5, "fig05_gust")
    N["gustStd"] = float(np.std(g))

    spec = [("usErr", "usErr", 1, 3), ("maxQ", "maxQ", 1, 0), ("tMaxQ", "tMaxQ", 1, 0), ("hMaxQ", "hMaxQ", 1, 1),
            ("machMaxQ", "machMaxQ", 1, 2), ("vMaxQ", "vMaxQ", 1, 0), ("tMachOne", "tMachOne", 1, 0), ("hMachOne", "hMachOne", 1, 1),
            ("vTermSL", "vTermSL", 1, 0), ("heatRatio", "heatRatio", 1, 1), ("gustStd", "gustStd", 1, 2)]
    for key in "SMF":
        spec += [(f"heat{key}", f"heat{key}", 1, 0), (f"q{key}", f"q{key}", 1, 0), (f"g{key}", f"g{key}", 1, 1),
                 (f"vEnd{key}", f"vEnd{key}", 1, 0), (f"hHeat{key}", f"hHeat{key}", 1, 0)]
    write_macros(5, "Ny", N, spec)
    (OUT / "ch05_numbers_full.json").write_text(json.dumps(N, indent=1, default=float))
    print(json.dumps(N, indent=1, default=float))


if __name__ == "__main__":
    main()
