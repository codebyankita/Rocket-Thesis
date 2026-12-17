"""Chapter 11 numbers and figures. Run: python -m thesis.ch11.figures.make_ch11  (about 6 minutes)"""
from __future__ import annotations

import json
from concurrent.futures import ProcessPoolExecutor

import matplotlib.pyplot as plt
import numpy as np
from scipy.stats import chi2

from nav.drift import drift_mc, drift_sigma
from nav.imu import CONSUMER, GRADES, HG1700, allan_deviation, static_gyro_record
from nav.ins_gnss import NavConfig, Trajectory, gnss_rtk, gnss_sps, run
from nav.kalman import Burn1D, nees, run_1d
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

N: dict = {}
RUNS = 50
TRAJ = Trajectory().sample()

# ---------------------------------------------------------------------------
# 11.1 Allan deviation of a tactical-grade gyro (2 h record)
# ---------------------------------------------------------------------------
rng = np.random.default_rng(11)
x = static_gyro_record(HG1700, 2.0, rng)
taus = np.logspace(-2, 3.3, 60)
tt, ad = allan_deviation(x, HG1700.rate, taus)
ad_deg_h = np.degrees(ad) * 3600
i1 = np.argmin(np.abs(tt - 1.0))
N["arwIn"] = HG1700.gyro_arw
N["arwOut"] = np.degrees(ad[i1]) * 60            # sigma(1 s) in deg/s -> deg/sqrt(h)
N["biMin"] = ad_deg_h.min()
N["biTau"] = tt[np.argmin(ad_deg_h)]
N["biIn"] = HG1700.gyro_instab
fig, ax = plt.subplots(figsize=(W * 0.62, 3.0))
ax.loglog(tt, ad_deg_h, color=C1, label="simulated HG1700-class gyro")
ax.loglog(tt, HG1700.gyro_arw * 60 / np.sqrt(tt), color=INK2, ls="--", lw=1,
          label=r"slope $-1/2$: angle random walk")
ax.axhline(N["biMin"], color=C2, ls=":", lw=1, label="flat bottom: bias instability")
ax.set(xlabel=r"Averaging time $\tau$ (s)", ylabel=r"Allan deviation (deg/h)")
ax.legend(fontsize=7.5, loc="upper right")
save(fig, 11, "fig11_allan")

# ---------------------------------------------------------------------------
# 11.2 Dead-reckoning drift for three IMU grades
# ---------------------------------------------------------------------------
T = 120.0
t = np.linspace(0.1, T, 400)
fig, ax = plt.subplots(figsize=(W * 0.62, 3.0))
for spec, col in zip(GRADES, (C3, C1, C2)):
    s = drift_sigma(spec, t)["total"]
    ax.loglog(t, s, color=col, label=spec.name)
    tm, P = drift_mc(spec, T, 300, np.random.default_rng(3))
    idx = np.unique(np.logspace(1, np.log10(len(tm) - 1), 25).astype(int))
    ax.loglog(tm[idx], P[idx].std(axis=1), "o", ms=2.6, color=col)
ax.loglog([], [], "o", color=INK2, ms=2.6, label="Monte Carlo (300 runs)")
ax.set(xlabel="Time without any position fix (s)", ylabel=r"Horizontal position error, 1$\sigma$ (m)")
ax.legend(fontsize=7.5, loc="upper left")
save(fig, 11, "fig11_drift")
for spec, key in zip(GRADES, ("Nav", "Tac", "Con")):
    d60 = drift_sigma(spec, np.array([60.0]))
    N[f"drift{key}"] = float(d60["total"][0])
    N[f"drift{key}Ten"] = float(drift_sigma(spec, np.array([10.0]))["total"][0])
dT = drift_sigma(HG1700, np.array([60.0]))
N["tacAccBias"] = float(dT["acc_bias"][0]); N["tacGyroBias"] = float(dT["gyro_bias"][0])
N["tacAccNoise"] = float(dT["acc_noise"][0]); N["tacGyroNoise"] = float(dT["gyro_noise"][0])
tm, P = drift_mc(HG1700, 60.0, 2000, np.random.default_rng(5))
N["tacMC"] = float(P[-1].std())

# ---------------------------------------------------------------------------
# 11.3 1-D Kalman filter: accelerometer + radar altimeter
# ---------------------------------------------------------------------------
cfg = Burn1D()
N.update(kfH0=cfg.h0, kfV0=-cfg.v0, kfT=cfg.T, kfA=cfg.a)
r = run_1d(cfg, np.random.default_rng(1))
e = np.stack([r["h"], r["v"], r["b"]], 1) - r["xh"]
s3 = 3 * np.sqrt(np.einsum("kii->ki", r["P"]))
fig, ax = plt.subplots(1, 3, figsize=(W, 2.4))
for i, (lab, sc) in enumerate((("height error (m)", 1), ("speed error (m/s)", 1), ("accel. bias error (mg)", 1 / 9.80665e-3))):
    ax[i].fill_between(r["t"], -s3[:, i] * sc, s3[:, i] * sc, color=C1, alpha=0.18, lw=0)
    ax[i].plot(r["t"], e[:, i] * sc, color=C1, lw=1.0)
    ax[i].set(xlabel="Time (s)", title=lab)
ax[0].set_ylim(-6, 6)
fig.tight_layout()
save(fig, 11, "fig11_kf1d")
N["kfHerr"] = abs(e[-1, 0]); N["kfHsig"] = s3[-1, 0] / 3
N["kfVsig"] = s3[-1, 1] / 3

M = 100
cases = {"tuned": {}, "nobias": dict(model_bias=False), "smallr": dict(r_scale=0.01),
         "smallq": dict(q_scale=1e-4, P0_scale=1e-4)}
avg = {}
for name, kw in cases.items():
    E = np.array([nees(run_1d(cfg, np.random.default_rng(1000 + m), **kw)) for m in range(M)])
    avg[name] = E.mean(axis=0)
lo, hi = chi2.ppf([0.025, 0.975], 2 * M) / M
N["neesLo"], N["neesHi"] = lo, hi
N["neesTuned"] = float(np.mean((avg["tuned"] > lo) & (avg["tuned"] < hi)) * 100)
N["neesNobias"] = float(np.median(avg["nobias"]))
N["neesSmallq"] = float(np.median(avg["smallq"]))
N["neesSmallr"] = float(np.median(avg["smallr"]))
fig, ax = plt.subplots(figsize=(W * 0.62, 2.8))
for name, col, lab in (("tuned", C1, "correct model"), ("nobias", C3, "bias left out of the model"),
                       ("smallr", C2, "altimeter noise R 100 times too small"),
                       ("smallq", C4, "Q and P$_0$ $10^4$ times too small")):
    ax.semilogy(r["t"], avg[name], color=col, lw=1.1, label=lab)
ax.axhspan(lo, hi, color="#dcdcd8", alpha=0.8, lw=0, label="95% band for a consistent filter")
ax.set(xlabel="Time (s)", ylabel=f"average NEES, height and speed ({M} runs)")
ax.legend(fontsize=7, loc="upper left", bbox_to_anchor=(1.02, 1.0))
save(fig, 11, "fig11_nees")

# ---------------------------------------------------------------------------
# 11.4 and 11.5: 15-state ESKF Monte Carlo
# ---------------------------------------------------------------------------
CONFIGS = {
    "sps": NavConfig(HG1700, gnss_sps(), 0.05),
    "spsc": NavConfig(HG1700, gnss_sps(), 0.05, gnss_tau=300.0),
    "rtk": NavConfig(HG1700, gnss_rtk(), 0.03),
    "rtkout": NavConfig(HG1700, gnss_rtk(), 0.03, outage_last=10.0),
    "conout": NavConfig(CONSUMER, gnss_rtk(), 0.03, outage_last=10.0),
    "conoutalt": NavConfig(CONSUMER, gnss_rtk(), 0.03, outage_last=10.0, altimeter=True),
}
LABELS = {"sps": "GPS SPS, tactical IMU", "spsc": "GPS SPS, correlated errors",
          "rtk": "RTK, tactical IMU", "rtkout": "RTK, tactical, 10 s outage",
          "conout": "RTK, consumer, 10 s outage", "conoutalt": "same + radar altimeter"}


def _one(args):
    key, seed, on = args
    c = CONFIGS[key]
    if on is not None:
        c = NavConfig(c.imu, c.gnss_pos_sigma, c.gnss_vel_sigma, outage_last=c.outage_last,
                      altimeter=c.altimeter, on=on, init_sigma=c.init_sigma)
    return run(c, TRAJ, np.random.default_rng(seed))


def mc(key, on=None, runs=RUNS):
    with ProcessPoolExecutor() as ex:
        return list(ex.map(_one, [(key, 500 + s, on) for s in range(runs)]))


if __name__ == "__main__":
    res = {k: mc(k) for k in CONFIGS}

    # Fig 11.6: RTK + tactical, errors with the filter's 3-sigma band
    R = res["rtk"]
    tt_ = R[0]["t"]
    fig, ax = plt.subplots(1, 3, figsize=(W, 2.5))
    for i, (j, lab, sc) in enumerate(((0, "up position (cm)", 100), (4, "east velocity (cm/s)", 100),
                                      (7, "attitude error, body y (deg)", 180 / np.pi))):
        for rr in R[:20]:
            ax[i].plot(tt_, rr["err"][:, j] * sc, color=C1, lw=0.4, alpha=0.5)
        sg = np.mean([rr["sig"][:, j] for rr in R], axis=0) * sc
        ax[i].plot(tt_, 3 * sg, color=INK2, lw=1.0, ls="--")
        ax[i].plot(tt_, -3 * sg, color=INK2, lw=1.0, ls="--")
        ax[i].set(xlabel="Time (s)", title=lab)
    ax[0].set_ylim(-5, 5)
    ax[1].set_ylim(-5, 5)
    ax[2].set_ylim(-0.5, 0.5)
    fig.tight_layout()
    save(fig, 11, "fig11_eskf_rtk")

    # Fig 11.7: the last 15 s with a 10 s outage
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
    for key, col in (("rtkout", C1), ("conout", C2), ("conoutalt", C3)):
        Rk = res[key]
        h = np.sqrt(np.mean([rr["err"][:, 1] ** 2 + rr["err"][:, 2] ** 2 for rr in Rk], axis=0))
        v = np.sqrt(np.mean([rr["err"][:, 0] ** 2 for rr in Rk], axis=0))
        ax[0].plot(tt_, h, color=col, label=LABELS[key])
        ax[1].plot(tt_, v, color=col)
    for a, lab in zip(ax, ("horizontal position error, RMS (m)", "vertical position error, RMS (m)")):
        a.axvspan(TRAJ["t"][-1] - 10, TRAJ["t"][-1], color="#dcdcd8", alpha=0.5, lw=0)
        a.set(xlabel="Time (s)", title=lab, xlim=(10, 25), yscale="log")
    ax[0].legend(fontsize=7, loc="upper left")
    fig.tight_layout()
    save(fig, 11, "fig11_outage")

    # 11.5 error budget at the catch (last sample)
    budget = {}
    for key, Rk in res.items():
        E = np.array([rr["err"][-1] for rr in Rk])
        Sg = np.array([rr["sig"][-1] for rr in Rk])
        hor = np.sqrt(E[:, 1] ** 2 + E[:, 2] ** 2)
        budget[key] = dict(h99=float(np.percentile(hor, 99)), hrms=float(np.sqrt(np.mean(hor**2))),
                           vrms=float(np.sqrt(np.mean(E[:, 0] ** 2))),
                           velrms=float(np.sqrt(np.mean(np.sum(E[:, 3:6] ** 2, 1)))),
                           tiltrms=float(np.degrees(np.sqrt(np.mean(E[:, 7] ** 2 + E[:, 8] ** 2)))),
                           hsig=float(np.sqrt(np.mean(Sg[:, 1] ** 2 + Sg[:, 2] ** 2))),
                           vsig=float(np.mean(Sg[:, 0])))
    # one source at a time, consumer IMU with outage
    src = {}
    keys = ("init", "acc_bias", "gyro_bias", "acc_noise", "gyro_noise", "gnss_noise")
    for s_ in keys:
        on = {k: (k == s_) for k in keys}
        Rk = mc("conout", on=on, runs=30)
        E = np.array([rr["err"][-1] for rr in Rk])
        src[s_] = float(np.sqrt(np.mean(E[:, 1] ** 2 + E[:, 2] ** 2)))
    (outdir(11) / "ch11_budget.json").write_text(json.dumps(dict(budget=budget, sources=src), indent=2))

    fig, ax = plt.subplots(figsize=(W, 2.8))
    ks = list(CONFIGS)
    y = np.arange(len(ks))
    ax.barh(y, [3 * budget[k]["hrms"] for k in ks], color=C1, height=0.55)
    for x_, lab, col in ((1.0, "1 m (two simulators)", C2), (10.0, "10 m (one simulator)", C4)):
        ax.axvline(x_, color=col, ls="--", lw=1)
        ax.text(x_ * 1.05, -0.45, lab, color=col, fontsize=7.5, va="bottom")
    ax.set_yticks(y, [LABELS[k] for k in ks])
    ax.set_ylim(len(ks) - 0.5, -0.9)
    ax.set_xscale("log")
    ax.set_xlabel("Horizontal navigation error at the catch, 3 x RMS (m)")
    save(fig, 11, "fig11_budget")

    for key, K in (("sps", "Sps"), ("spsc", "Spsc"), ("rtk", "Rtk"), ("rtkout", "Rtkout"),
                   ("conout", "Conout"), ("conoutalt", "Conoutalt")):
        b = budget[key]
        N[f"b{K}H"] = 3 * b["hrms"]; N[f"b{K}V"] = 3 * b["vrms"]; N[f"b{K}Vel"] = 3 * b["velrms"]
        N[f"b{K}Tilt"] = 3 * b["tiltrms"]; N[f"b{K}Hsig"] = 3 * b["hsig"]
    N["srcTot"] = 3 * float(np.sqrt(sum(v**2 for v in src.values())))
    N["spscRatio"] = budget["spsc"]["hrms"] / budget["spsc"]["hsig"]
    tot = np.sqrt(sum(v**2 for v in src.values()))
    for k_, K in zip(keys, ("Init", "AccB", "GyroB", "AccN", "GyroN", "Gnss")):
        N[f"src{K}"] = 3 * src[k_]
        N[f"src{K}Pct"] = 100 * src[k_] ** 2 / tot**2
    N["runs"] = RUNS
    N["trajT"] = TRAJ["t"][-1]
    N["trajH"] = TRAJ["p"][0][0]; N["trajX"] = TRAJ["p"][0][1]
    N["trajTilt"] = float(np.degrees(max(np.arccos(np.clip([2 * (q[0]**2 + q[1]**2) - 1 for q in TRAJ["q"]], -1, 1)))))
    N["rtkSigma"] = float(gnss_rtk()[0] * 100)
    N["spsSigH"] = float(gnss_sps()[1]); N["spsSigV"] = float(gnss_sps()[0])

    spec = [("arwIn", "arwIn", 1, 3), ("arwOut", "arwOut", 1, 3), ("biMin", "biMin", 1, 2), ("biTau", "biTau", 1, 0),
            ("biIn", "biIn", 1, 2),
            ("driftNav", "driftNav", 1, 2), ("driftTac", "driftTac", 1, 1), ("driftCon", "driftCon", 1, 0),
            ("driftNavTen", "driftNavTen", 1, 3), ("driftTacTen", "driftTacTen", 1, 2), ("driftConTen", "driftConTen", 1, 1),
            ("tacAccBias", "tacAccBias", 1, 1), ("tacGyroBias", "tacGyroBias", 1, 1), ("tacAccNoise", "tacAccNoise", 1, 2),
            ("tacGyroNoise", "tacGyroNoise", 1, 2), ("tacMC", "tacMC", 1, 1),
            ("kfHzero", "kfH0", 1, 0), ("kfVzero", "kfV0", 1, 0), ("kfT", "kfT", 1, 0), ("kfA", "kfA", 1, 1),
            ("kfHsig", "kfHsig", 1, 2), ("kfVsig", "kfVsig", 1, 2),
            ("neesLo", "neesLo", 1, 2), ("neesHi", "neesHi", 1, 2), ("neesTuned", "neesTuned", 1, 0),
            ("neesNobias", "neesNobias", 1, 1), ("neesSmallq", "neesSmallq", 1, 0), ("neesSmallr", "neesSmallr", 1, 0),
            ("runs", "runs", 1, 0), ("trajT", "trajT", 1, 0), ("trajH", "trajH", 1, 0), ("trajX", "trajX", 1, 0),
            ("trajTilt", "trajTilt", 1, 1), ("rtkSigma", "rtkSigma", 1, 2), ("spsSigH", "spsSigH", 1, 1),
            ("spsSigV", "spsSigV", 1, 1), ("spscRatio", "spscRatio", 1, 0), ("srcTot", "srcTot", 1, 2)]
    for K in ("Sps", "Spsc", "Rtk", "Rtkout", "Conout", "Conoutalt"):
        spec += [(f"b{K}H", f"b{K}H", 1, 3), (f"b{K}V", f"b{K}V", 1, 3), (f"b{K}Vel", f"b{K}Vel", 1, 3),
                 (f"b{K}Tilt", f"b{K}Tilt", 1, 3), (f"b{K}Hsig", f"b{K}Hsig", 1, 3)]
    for K in ("Init", "AccB", "GyroB", "AccN", "GyroN", "Gnss"):
        spec += [(f"src{K}", f"src{K}", 1, 3), (f"src{K}Pct", f"src{K}Pct", 1, 0)]
    write_macros(11, "Nn", N, spec)
    for k, v in N.items():
        print(k, v)
