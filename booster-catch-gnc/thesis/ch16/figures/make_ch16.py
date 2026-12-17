"""Chapter 16 figures and numbers (after gate2.py has run).
Run: python -m thesis.ch16.figures.make_ch16   (about 30 minutes on 2 cores)
"""
from __future__ import annotations

import json
from concurrent.futures import ProcessPoolExecutor

import matplotlib.pyplot as plt
import numpy as np

from control.lateral import lateral_margins
from sim.quaternion import rotation_matrix
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros
from simulator.config import GNSSModel, SimConfig
from simulator.flight import run_flight

OUT = outdir(16)
N: dict = {}
RUNS = 30

CONFIGS = {
    "truth": dict(nav_truth=True),
    "rtk18": dict(),
    "rtk15": dict(filter_gnss_bias=False),
    "sps18": dict(gnss=GNSSModel.sps()),
    "sps15": dict(gnss=GNSSModel.sps(), filter_gnss_bias=False),
}
LABEL = {"truth": "perfect navigation", "rtk18": "RTK, 18-state filter", "rtk15": "RTK, 15-state filter",
         "sps18": "GPS SPS, 18-state", "sps15": "GPS SPS, 15-state"}


def _one(args):
    key, seed = args
    o = run_flight(SimConfig(**CONFIGS[key]), seed)
    return o["final"]


def lateral_figure():
    wps = np.linspace(0.04, 0.3, 40)
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
    for bb, col in ((0.5, C2), (0.82, C1), (1.3, C4)):
        M = np.array([lateral_margins(1.0, x, 0.0, b=bb, zeta_p=0.7, wi_frac=0.15)[:2] for x in wps])
        ax[0].plot(wps, M[:, 0], color=col, label=f"b = {bb} 1/s$^2$")
        gm = np.where(M[:, 0] > 0, M[:, 1], np.nan)
        ax[1].plot(wps, gm, color=col)
    ax[0].axhline(30, color=INK2, ls="--", lw=1); ax[1].axhline(6, color=INK2, ls="--", lw=1)
    for a in ax:
        a.axvline(0.1, color=C3, ls=":", lw=1)
    ax[0].set(xlabel=r"Horizontal-loop bandwidth $\omega_h$ (rad/s)", ylabel="Phase margin (deg)", ylim=(-60, 90))
    ax[1].set(xlabel=r"Horizontal-loop bandwidth $\omega_h$ (rad/s)", ylabel="Gain margin (dB)", ylim=(0, 20))
    ax[0].legend(fontsize=7, loc="lower left")
    fig.tight_layout()
    save(fig, 16, "fig16_lateral")
    pm, gm, wc = lateral_margins(1.0, 0.1, 0.0, b=0.82, zeta_p=0.7, wi_frac=0.15)
    pms = [lateral_margins(1.0, 0.1, 0.0, b=bb, zeta_p=0.7, wi_frac=0.15) for bb in (0.5, 0.82, 1.3)]
    N.update(latPm=pm, latGm=gm, latWc=wc[0] if wc else np.nan,
             latPmMin=min(x[0] for x in pms), latGmMin=min(x[1] for x in pms))
    # unstable example: the 0.3 rad/s design used first
    N["latPmBad"] = lateral_margins(1.0, 0.3, 0.0, b=0.82, zeta_p=0.7, wi_frac=0.15)[0]


def flight_figure():
    o = run_flight(SimConfig(), 7, log_every=2)
    t = o["t"]
    e = o["p"] - o["p_ref"]
    fig, ax = plt.subplots(2, 2, figsize=(W, 4.6))
    ax[0, 0].plot(o["p_ref"][:, 1], o["p_ref"][:, 0], color=INK2, ls=":", lw=1, label="reference")
    ax[0, 0].plot(o["p"][:, 1], o["p"][:, 0], color=C1, label="flown")
    ax[0, 0].set(xlabel="East (m)", ylabel="Up (m)", title="(a) path")
    ax[0, 0].legend(fontsize=7)
    for j, (lab, col) in enumerate((("up", C1), ("east", C2), ("north", C3))):
        ax[0, 1].plot(t, e[:, j], color=col, label=lab)
    ax[0, 1].set(xlabel="Time (s)", ylabel="m", title="(b) tracking error")
    ax[0, 1].legend(fontsize=7)
    ax[1, 0].plot(t, o["thr"].mean(axis=1) * 100, color=C1, label="throttle (%)")
    g = np.degrees(np.abs(o["gimbal"]).max(axis=(1, 2)))
    ax[1, 0].plot(t, g * 5, color=C2, label="largest gimbal (deg x 5)")
    ax[1, 0].axhline(40, color=INK2, ls="--", lw=0.8)
    ax[1, 0].set(xlabel="Time (s)", title="(c) actuators")
    ax[1, 0].legend(fontsize=7)
    ne = np.linalg.norm(o["nav_err"][:, 1:3], axis=1) * 100
    ns = np.sqrt(o["nav_sig"][:, 1] ** 2 + o["nav_sig"][:, 2] ** 2) * 100
    ax[1, 1].plot(t, ne, color=C1, label="horizontal nav. error")
    ax[1, 1].plot(t, 3 * ns, color=INK2, ls="--", lw=1, label=r"filter 3$\sigma$")
    ax[1, 1].set(xlabel="Time (s)", ylabel="cm", title="(d) navigation (18-state, RTK)", ylim=(0, 15))
    ax[1, 1].legend(fontsize=7)
    fig.tight_layout()
    save(fig, 16, "fig16_flight")
    f = o["final"]
    N.update(flHor=f["hor_err"], flVert=f["vert_err"], flSpeed=f["speed"], flTilt=f["tilt_deg"], flProp=f["prop_used"] / 1e3)


def wind_figure():
    winds = [0, 2, 4, 6, 8, 10]
    with ProcessPoolExecutor() as ex:
        res = list(ex.map(_wind, winds))
    fig, ax = plt.subplots(figsize=(W * 0.55, 2.6))
    ax.plot(winds, [r["hor_err"] for r in res], "o-", color=C1)
    ax.set(xlabel="Steady crosswind (m/s)", ylabel="Horizontal miss at catch (m)")
    save(fig, 16, "fig16_wind")
    N.update(windZero=res[0]["hor_err"], windFive=[r for w, r in zip(winds, res) if w == 4][0]["hor_err"],
             windTen=res[-1]["hor_err"])
    return res


def _wind(wv):
    return run_flight(SimConfig(dispersions=False, nav_truth=True, wind_steady=(0.0, float(wv), 0.0)), 1)["final"]


if __name__ == "__main__":
    lateral_figure()
    flight_figure()
    wind_figure()
    jobs = [(k, 100 + s) for k in CONFIGS for s in range(RUNS)]
    with ProcessPoolExecutor() as ex:
        finals = list(ex.map(_one, jobs))
    mc = {k: [] for k in CONFIGS}
    for (k, _), f in zip(jobs, finals):
        mc[k].append(f)
    (OUT / "ch16_mc.json").write_text(json.dumps(mc, indent=1))
    stats = {}
    for k, rows in mc.items():
        h = np.array([r["hor_err"] for r in rows]); v = np.array([r["vert_err"] for r in rows])
        sp = np.array([r["speed"] for r in rows]); nh = np.array([r["nav_hor"] for r in rows])
        ns = np.array([r["nav_hor_sig"] for r in rows])
        stats[k] = dict(h_med=float(np.median(h)), h_p90=float(np.percentile(h, 90)), v_rms=float(np.sqrt(np.mean(v**2))),
                        sp_med=float(np.median(sp)), nav_rms=float(np.sqrt(np.mean(nh**2))),
                        nav_sig=float(np.sqrt(np.mean(ns**2))), ratio=float(np.sqrt(np.mean(nh**2)) / np.sqrt(np.mean(ns**2))),
                        within1=float(np.mean(h < 1.0) * 100), within10=float(np.mean(h < 10.0) * 100))
    (OUT / "ch16_mc_stats.json").write_text(json.dumps(stats, indent=1))
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.8))
    keys = list(CONFIGS)
    ax[0].boxplot([[r["hor_err"] for r in mc[k]] for k in keys], vert=False, widths=0.5)
    ax[0].set_yticks(range(1, len(keys) + 1), [LABEL[k] for k in keys], fontsize=7)
    ax[0].set(xlabel="Horizontal miss at catch (m)", title=f"(a) catch miss, {RUNS} runs each")
    ax[0].invert_yaxis()
    ax[1].barh(range(len(keys)), [stats[k]["ratio"] for k in keys], color=C1, height=0.5)
    ax[1].axvline(1, color=INK2, ls="--", lw=1)
    ax[1].set_yticks(range(len(keys)), ["" for _ in keys])
    ax[1].invert_yaxis()
    ax[1].set(xlabel="nav. error RMS / filter sigma", title="(b) filter honesty", xscale="log")
    fig.tight_layout()
    save(fig, 16, "fig16_mc")
    for k, K in (("truth", "Truth"), ("rtk18", "RtkE"), ("rtk15", "RtkF"), ("sps18", "SpsE"), ("sps15", "SpsF")):
        s = stats[k]
        N.update({f"mc{K}Hmed": s["h_med"], f"mc{K}Hp": s["h_p90"], f"mc{K}V": s["v_rms"], f"mc{K}Sp": s["sp_med"],
                  f"mc{K}Nav": s["nav_rms"], f"mc{K}Sig": s["nav_sig"], f"mc{K}Ratio": s["ratio"],
                  f"mc{K}Ten": s["within10"]})
    rep = json.loads((OUT / "gate2_report.json").read_text())
    N.update(gVone=rep["V1"]["rel_err"], gVtwoH=rep["V2"]["H_drift"], gVtwoE=rep["V2"]["E_drift"],
             gVthreeW=rep["V3"]["max_rate_diff"], gVthreeA=rep["V3"]["max_att_diff"],
             gVfourR=rep["V4"]["max_pos_diff"], gVfourA=rep["V4"]["max_att_diff"], gVfourTravel=rep["V4"]["travel"],
             gOrder=rep["V7_open"]["stage"]["order"], gOrderZoh=rep["V7_open"]["zoh"]["order"],
             gSubTwo=rep["V7_closed"]["diff_vs_16"]["2"] * 1000, gSubEight=rep["V7_closed"]["diff_vs_16"]["8"] * 1000,
             runs=RUNS)
    # gate 2 figure
    d = np.load(OUT / "gate2_series.npz")
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
    n = min(len(d["t3"]), len(d["wb3"]))
    for j, col in enumerate((C1, C2, C3)):
        ax[0].plot(d["t3"][:n], np.degrees(d["w3"][:n, j]), color=col, lw=1.4)
        ax[0].plot(d["t3"][:n:200], np.degrees(d["wb3"][:n:200, j]), "o", color=col, ms=2.5)
    ax[0].set(xlabel="Time (s)", ylabel="Body rate (deg/s)", title="(a) tumbling brick: ours (lines), Basilisk (dots)")
    rs = rep["V7_open"]
    for key, col, lab in (("stage", C1, "input at stage times"), ("zoh", C2, "input held over the step")):
        dts = [r["dt"] for r in rs[key]["rows"]]; es = [r["pos_err"] for r in rs[key]["rows"]]
        ax[1].loglog(dts, es, "o-", color=col, label=lab)
    ax[1].set(xlabel="Step (s)", ylabel="Position error after 25 s (m)", title="(b) time-step study")
    ax[1].legend(fontsize=7)
    fig.tight_layout()
    save(fig, 16, "fig16_gate2")

    spec = [("latPm", "latPm", 1, 0), ("latGm", "latGm", 1, 1), ("latWc", "latWc", 1, 2), ("latPmMin", "latPmMin", 1, 0),
            ("latGmMin", "latGmMin", 1, 1), ("latPmBad", "latPmBad", 1, 0),
            ("flHor", "flHor", 1, 2), ("flVert", "flVert", 1, 2), ("flSpeed", "flSpeed", 1, 2), ("flTilt", "flTilt", 1, 1),
            ("flProp", "flProp", 1, 1), ("windZero", "windZero", 1, 2), ("windFour", "windFive", 1, 1),
            ("windTen", "windTen", 1, 1), ("runs", "runs", 1, 0),
            ("gVone", "gVone", 1e13, 1), ("gVtwoH", "gVtwoH", 1e13, 1), ("gVtwoE", "gVtwoE", 1e14, 1),
            ("gVthreeW", "gVthreeW", 1e15, 0), ("gVthreeA", "gVthreeA", 1e8, 1), ("gVfourR", "gVfourR", 1e11, 1),
            ("gVfourA", "gVfourA", 1e8, 1), ("gVfourTravel", "gVfourTravel", 1, 0), ("gOrder", "gOrder", 1, 2),
            ("gOrderZoh", "gOrderZoh", 1, 2), ("gSubTwo", "gSubTwo", 1, 1), ("gSubEight", "gSubEight", 1, 2)]
    for K in ("Truth", "RtkE", "RtkF", "SpsE", "SpsF"):
        spec += [(f"mc{K}Hmed", f"mc{K}Hmed", 1, 2), (f"mc{K}Hp", f"mc{K}Hp", 1, 1), (f"mc{K}V", f"mc{K}V", 1, 2),
                 (f"mc{K}Sp", f"mc{K}Sp", 1, 2), (f"mc{K}Nav", f"mc{K}Nav", 100, 1), (f"mc{K}Sig", f"mc{K}Sig", 100, 1),
                 (f"mc{K}Ratio", f"mc{K}Ratio", 1, 1), (f"mc{K}Ten", f"mc{K}Ten", 1, 0)]
    write_macros(16, "Ns", N, spec)
    for k, v in N.items():
        print(k, v)
