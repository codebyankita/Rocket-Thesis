"""Gate 2 check V6: NASA 6-DoF check-case Atmospheric 2 (tumbling brick, no damping).

Reference: Murri, Jackson, Shelton (2015), NASA/TM-2015-218675, data set
Atmos_02_TumblingBrickNoDamping.zip from https://nescacademy.nasa.gov/flightsim/2015/atmospheric/acc02
(five NASA simulation tools, files Atmos_02_sim_01/02/04/05/06.csv).

The file data/nasa_checkcases/atmos02_body_rates_1s.txt holds the body rates
(bodyAngularRateWrtEi_deg_s_Roll/Pitch/Yaw) of all five tools at 1 s spacing, copied
from the CSV files. A checksum computed on the original CSVs matched the copy to all
printed digits (see docs/gate2_plan.md, change 4).

Pass criterion (fixed in docs/gate2_plan.md before any run): body rates within
1e-4 rad/s of the NASA reference data over the 30 s case. We read "the reference
data" strictly: our rates must be within 1e-4 rad/s of every one of the five tools.

Run: python -m thesis.ch16.figures.v6_nasa   (a few seconds; Basilisk optional)
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros
from thesis.ch16.figures.gate2 import BRICK_J, BRICK_M, v2

ROOT = Path(__file__).resolve().parents[3]
DATA = ROOT / "data/nasa_checkcases/atmos02_body_rates_1s.txt"
OUT = outdir(16)
TOL = 1e-4      # rad/s, fixed in docs/gate2_plan.md before the run
T = 30.0


def load_nasa(path=DATA):
    D, cur = {}, None
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            cur = line[1:].replace("Atmos_02_", "")
            D[cur] = []
            continue
        D[cur].append([float(x) for x in line.split(",")])
    return {k: np.array(v) for k, v in D.items()}


def checksum(A):
    """Same checksum as computed in the browser on the original CSV files."""
    return float(sum(A[i, j] * (j + A[i, 0]) for i in range(len(A)) for j in (1, 2, 3)))


def ours(dt):
    _, (t, X) = v2(dt=dt, T=T)
    idx = np.round(np.arange(int(T) + 1) / dt).astype(int)
    return t, X, X[idx, 11:14]                     # rad/s at t = 0, 1, ..., 30 s


def basilisk_rates(dt):
    try:
        from thesis.ch16.figures.gate2 import basilisk_run
        B = basilisk_run(BRICK_M, BRICK_J, np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]),
                         np.radians([10.0, 20.0, 30.0]), T, dt)
    except ImportError:
        return None
    idx = np.round(np.arange(int(T) + 1) / dt).astype(int)
    return B["w"][idx]


def v6():
    D = load_nasa()
    w0 = D["sim_04"][0, 1:4]                       # initial rates from the data: 10, 20, 30 deg/s
    assert np.allclose(w0, [10, 20, 30])
    rep = dict(tol=TOL, checksums={k: checksum(A) for k, A in D.items()}, w0_deg_s=w0.tolist())
    nasa = {k: np.radians(A[:, 1:4]) for k, A in D.items()}
    stack = np.stack(list(nasa.values()))
    rep["nasa_spread_1s"] = float(np.max(stack.max(0) - stack.min(0)))
    median = np.median(stack, axis=0)
    rows = {}
    for dt in (0.01, 0.005):
        _, _, Wo = ours(dt)
        rows[str(dt)] = {k: float(np.max(np.abs(Wo - A))) for k, A in nasa.items()}
        rows[str(dt)]["median"] = float(np.max(np.abs(Wo - median)))
    rep["ours"] = rows
    Wb = basilisk_rates(0.01)
    if Wb is not None:
        rep["basilisk"] = {k: float(np.max(np.abs(Wb - A))) for k, A in nasa.items()}
    worst = max(v for k, v in rows["0.01"].items() if k != "median")
    rep["worst"] = worst
    rep["worst_tool"] = max((v, k) for k, v in rows["0.01"].items() if k != "median")[1]
    rep["pass"] = bool(worst < TOL and max(v for k, v in rows["0.005"].items() if k != "median") < TOL)
    return rep, D


def figure(D):
    t, X, Wo = ours(0.01)
    fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
    A = D["sim_01"]
    for j, (col, lab) in enumerate(zip((C1, C2, C3), ("roll", "pitch", "yaw"))):
        ax[0].plot(t, np.degrees(X[:, 11 + j]), color=col, lw=1.3, label=lab)
        ax[0].plot(A[:, 0], A[:, 1 + j], "o", color=col, ms=2.5)
    ax[0].set(xlabel="Time (s)", ylabel="Body rate (deg/s)", title="(a) ours (lines), NASA sim 01 (dots)")
    ax[0].set_ylim(-30, 48)
    ax[0].legend(fontsize=7, ncol=3, loc="upper center")
    tt = np.arange(int(T) + 1)
    for (k, A), col in zip(D.items(), (C1, C2, C3, C4, INK2)):
        e = np.max(np.abs(Wo - np.radians(A[:, 1:4])), axis=1)
        ax[1].semilogy(tt[1:], np.maximum(e[1:], 1e-14), "o-", color=col, ms=2.5, lw=1, label=k.replace("_", " "))
    ax[1].axhline(TOL, color="k", ls="--", lw=1)
    ax[1].text(0.5, TOL * 1.4, "tolerance 1e-4 rad/s", fontsize=7)
    ax[1].set(xlabel="Time (s)", ylabel="|ours - NASA| (rad/s)", title="(b) difference to each NASA tool")
    ax[1].legend(fontsize=6, ncol=2, loc="center right")
    fig.tight_layout()
    save(fig, 16, "fig16_v6")


if __name__ == "__main__":
    rep, D = v6()
    figure(D)
    (OUT / "gate2_v6.json").write_text(json.dumps(rep, indent=2))
    o = rep["ours"]["0.01"]
    N = dict(sOne=o["sim_01"], sTwo=o["sim_02"], sFour=o["sim_04"], sFive=o["sim_05"], sSix=o["sim_06"],
             med=o["median"], spread=rep["nasa_spread_1s"], worst=rep["worst"],
             margin=100 * (1 - rep["worst"] / TOL), verdict="passed" if rep["pass"] else "failed")
    if "basilisk" in rep:
        N["bskWorst"] = max(rep["basilisk"].values())
    spec = [("sOne", "sOne", 1e12, 1), ("sTwo", "sTwo", 1e5, 2), ("sFour", "sFour", 1e12, 1),
            ("sFive", "sFive", 1e7, 1), ("sSix", "sSix", 1e5, 2), ("med", "med", 1e7, 1),
            ("spread", "spread", 1e5, 2), ("worst", "worst", 1e5, 2), ("margin", "margin", 1, 0),
            ("verdict", "verdict", 1, 0)]
    if "bskWorst" in N:
        spec.append(("bskWorst", "bskWorst", 1e5, 2))
    write_macros(16, "Nv", N, spec, stem="ch16_v6_numbers")
    print(json.dumps(rep, indent=2))
