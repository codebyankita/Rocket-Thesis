"""Compute every number quoted in Chapter 2.

Run:  python -m sim.ch02_results
Writes:
  thesis/ch02/figures/out/ch02_numbers.json   (all values, machine readable)
  thesis/ch02/ch02_numbers.tex                (LaTeX macros used by ch02.tex)

The chapter text never types a computed number by hand: it uses the macros,
so the text and the code cannot disagree.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import signal

from scipy.optimize import root

from .atmosphere import atmosphere
from .constants import (G0, LAT_LC39A_DEG, LAT_STARBASE_DEG, MU_EARTH,
                        OMEGA_EARTH, R_EARTH)
from .point_mass_2d import fly_two_stage
from .rocket import (delta_v, earth_rotation_speed, hover_mass_flow,
                     propellant_fraction_for, reserve_propellant, stopping_distance,
                     stopping_time, v_circular, v_escape)
from .vehicles import AREA, falcon9_class

ROOT = Path(__file__).resolve().parents[1]
OUT_JSON = ROOT / "thesis/ch02/figures/out/ch02_numbers.json"
OUT_TEX = ROOT / "thesis/ch02/ch02_numbers.tex"

# --- Assumptions [A] (each one is listed in the claims ledger) -------------
H_TARGET = 200e3            # m, target circular orbit altitude
KICK = dict(t_kick=10.0, dt_kick=5.0, alpha_kick_deg=0.8)
CD_FALLING = 1.0            # axial drag coefficient of a booster falling engines-first
DV_ENTRY = 500.0            # m/s, entry burn (assumed; sensitivity in Reviewer-2 note)
M_LEGS = 2000.0             # kg, landing-leg mass, illustrative only
MIN_THROTTLE = 0.40         # fraction of one engine (reported, Musk 2016 via Wikipedia)

S1, S2 = falcon9_class()
V_TARGET = v_circular(R_EARTH + H_TARGET)


def solve_orbit_kick(reserve: float, s1, v_target: float, kick: dict, guess):
    """Find linear-tangent constants (a, b) and payload P (t) that put stage 2
    burnout exactly on a circular orbit at H_TARGET, for a given pitch kick."""

    def res(p):
        a, b, P = p
        _, b2 = fly_two_stage(s1, S2, P * 1e3, a, b * 1e-3, reserve=reserve, kick=kick)
        f = b2.final
        return [(f["h"] - H_TARGET) / 1e4, np.degrees(f["gamma"]), (f["v"] - v_target) / 100]

    sol = root(res, guess, method="hybr", options={"maxfev": 120})
    if not sol.success or max(abs(np.array(res(sol.x)))) > 1e-6:
        raise RuntimeError(f"orbit solve failed: {sol.message}")
    a, b, P = sol.x
    b1, b2 = fly_two_stage(s1, S2, P * 1e3, a, b * 1e-3, reserve=reserve, kick=kick)
    return dict(a=a, b=b * 1e-3, payload=P * 1e3, b1=b1, b2=b2, kick=kick["alpha_kick_deg"])


def solve_orbit(reserve: float = 0.0, s1=None, v_target: float = V_TARGET,
                guess=(0.32, -0.53, 22.6)):
    """Payload-maximising ascent within the model's steering family: the
    stage-1 pitch-kick angle is chosen by a 1-D search, and for each kick the
    stage-2 linear-tangent constants and payload close the orbit exactly."""
    s1 = s1 or S1
    sols = {}
    g = guess

    def attempt(k, g):
        signal.signal(signal.SIGALRM, _timeout)
        signal.alarm(10)  # a degenerate trajectory can make one solve very slow
        try:
            return solve_orbit_kick(reserve, s1, v_target, dict(KICK, alpha_kick_deg=float(k)), g)
        except (RuntimeError, TimeoutError):
            return None
        finally:
            signal.alarm(0)

    # Coarse grid with warm starts (continuation), then a parabolic refinement.
    for k in np.arange(0.60, 1.301, 0.05):
        s = attempt(k, g)
        if s is not None:
            sols[round(float(k), 4)] = s
            g = (s["a"], s["b"] * 1e3, s["payload"] / 1e3)
    if not sols:
        raise RuntimeError("no feasible ascent found")
    ks = sorted(sols)
    i = int(np.argmax([sols[k]["payload"] for k in ks]))
    if 0 < i < len(ks) - 1:
        x = np.array(ks[i - 1:i + 2])
        y = np.array([sols[k]["payload"] for k in x])
        c2, c1, _ = np.polyfit(x, y, 2)
        k_star = float(np.clip(-c1 / (2 * c2), x[0], x[-1])) if c2 < 0 else ks[i]
        best = sols[ks[i]]
        s = attempt(k_star, (best["a"], best["b"] * 1e3, best["payload"] / 1e3))
        if s is not None and s["payload"] >= best["payload"]:
            return s
        return best
    return sols[ks[i]]


def _timeout(signum, frame):
    raise TimeoutError


def boostback_dv(meco: dict) -> float:
    """Model: instantaneous burn at MECO that cancels downrange speed and sends
    the booster back to the pad in a drag-free ballistic arc (flat Earth)."""
    v, gam, h, x = meco["v"], meco["gamma"], meco["h"], meco["x"]
    vx, vz = v * np.cos(gam), v * np.sin(gam)
    t_f = (vz + np.sqrt(vz**2 + 2 * G0 * h)) / G0
    return vx + x / t_f


def landing_burn(m_land: float, n_eng: int = 1) -> dict:
    """Terminal speed at sea level, then a full-thrust stop with n_eng engines."""
    _, _, rho, _ = atmosphere(0.0)
    v_t = np.sqrt(2 * m_land * G0 / (rho * CD_FALLING * AREA))
    a_T = n_eng * S1.thrust_sl_engine / m_land
    t = stopping_time(v_t, a_T)
    h = stopping_distance(v_t, a_T)
    dv = v_t + G0 * t              # speed removed plus gravity loss during the burn
    m_prop = n_eng * S1.mdot_engine * t
    return dict(v_t=v_t, a_T=a_T, t=t, h=h, dv=dv, m_prop=m_prop)


def recovery_case(mode: str, s1=None) -> dict:
    """Fixed-point solve: the reserve depends on MECO, MECO depends on the reserve."""
    s1 = s1 or S1
    reserve, sol = (0.0 if mode == "ship" else 35000.0), None
    for _ in range(14):
        sol = solve_orbit(reserve, s1=s1, guess=(sol["a"], sol["b"] * 1e3, sol["payload"] / 1e3)
                          if sol else (0.32, -0.53, 22.6))
        meco = sol["b1"].final
        land = landing_burn(s1.m_dry)
        dv_bb = boostback_dv(meco) if mode in ("rtls", "catch") else 0.0
        # Work backwards from touchdown: landing (sea-level c), entry and boostback (vacuum c).
        m = s1.m_dry * np.exp(land["dv"] / s1.c_sl)
        m *= np.exp(DV_ENTRY / s1.c_vac)
        m *= np.exp(dv_bb / s1.c_vac)
        new_res = m - s1.m_dry
        print(f"  [{mode}] reserve {reserve:9.1f} -> {new_res:9.1f} kg, payload {sol['payload']:9.1f}", flush=True)
        if abs(new_res - reserve) < 20.0:
            reserve = new_res
            break
        # Under-relaxation: the plain fixed-point iteration oscillates for RTLS.
        reserve = new_res if reserve == 0.0 and mode == "ship" else 0.5 * (reserve + new_res)
    sol = solve_orbit(reserve, s1=s1, guess=(sol["a"], sol["b"] * 1e3, sol["payload"] / 1e3))
    return dict(mode=mode, reserve=reserve, payload=sol["payload"], dv_bb=dv_bb,
                dv_land=land["dv"], dv_return=dv_bb + DV_ENTRY + land["dv"],
                meco=sol["b1"].final)


def main() -> dict:
    N = {}
    # Engine (W1)
    N["mdotEng"] = S1.mdot_engine
    N["cSL"] = S1.c_sl
    N["cVac"] = S1.c_vac
    N["TvacEng"] = S1.thrust_vac_engine
    N["AeEng"] = S1.A_e_engine
    N["DeEng"] = 2 * np.sqrt(S1.A_e_engine / np.pi)
    N["TslEng"] = S1.thrust_sl_engine
    for z in (10e3, 30e3):
        N[f"Teng{int(z/1e3)}km"] = S1.thrust_vac_engine - atmosphere(z)[1] * S1.A_e_engine
    N["cTwoVac"] = S2.c_vac
    N["mdotTwo"] = S2.mdot
    N["burnOne"] = S1.m_prop / S1.mdot
    N["burnTwo"] = S2.m_prop / S2.mdot
    N["liftoffTW"] = S1.n_engines * S1.thrust_sl_engine / (
        (S1.m_dry + S1.m_prop + S2.m_dry + S2.m_prop) * G0)

    # Single stage (W2, W3)
    N["dvStageOneAloneVac"] = delta_v(S1.c_vac, S1.m_dry + S1.m_prop, S1.m_dry)
    N["dvStageOneAloneSL"] = delta_v(S1.c_sl, S1.m_dry + S1.m_prop, S1.m_dry)
    N["epsOne"] = S1.m_dry / (S1.m_dry + S1.m_prop)
    N["ssto_dv"] = 9300.0
    N["ssto_propfrac"] = propellant_fraction_for(9300.0, S1.c_vac)

    # Orbit (W7 + Section 2.8)
    N["vCirc"] = V_TARGET
    N["vCircSurface"] = v_circular(R_EARTH)
    N["vEsc"] = v_escape(R_EARTH)
    N["vRotEq"] = OMEGA_EARTH * R_EARTH
    N["vRotLCA"] = earth_rotation_speed(LAT_LC39A_DEG)
    N["vRotStarbase"] = earth_rotation_speed(LAT_STARBASE_DEG)
    N["periodLEO"] = 2 * np.pi * np.sqrt((R_EARTH + H_TARGET) ** 3 / MU_EARTH) / 60

    # Two-stage ascent, expendable (W4, Fig 2.6, 2.13)
    exp = solve_orbit()
    f1, f2 = exp["b1"].final, exp["b2"].final
    N["payloadExp"] = exp["payload"]
    N["mecoV"], N["mecoH"], N["mecoX"] = f1["v"], f1["h"], f1["x"]
    N["mecoGammaDeg"] = np.degrees(f1["gamma"])
    m0_1 = S1.m_dry + S1.m_prop + S2.m_dry + S2.m_prop + exp["payload"]
    N["mZero"] = m0_1
    N["dvIdealOne"] = delta_v(S1.c_vac, m0_1, m0_1 - S1.m_prop)
    m0_2 = S2.m_dry + S2.m_prop + exp["payload"]
    N["dvIdealTwo"] = delta_v(S2.c_vac, m0_2, m0_2 - S2.m_prop)
    N["dvIdealTotal"] = N["dvIdealOne"] + N["dvIdealTwo"]
    for k, src in (("One", f1), ("Two", f2)):
        for q in ("L_grav", "L_drag", "L_steer", "L_press"):
            N[f"{q.replace('L_', 'loss')}{k}"] = src[q]
    N["lossTotal"] = sum(f1[q] + f2[q] for q in ("L_grav", "L_drag", "L_steer", "L_press"))
    # Bookkeeping check (Eq. 2.losses): ideal = gained + losses
    N["closureOne"] = N["dvIdealOne"] - (f1["v"] - 1.0) - sum(f1[q] for q in ("L_grav", "L_drag", "L_steer", "L_press"))
    N["closureTwo"] = N["dvIdealTwo"] - (f2["v"] - f1["v"]) - sum(f2[q] for q in ("L_grav", "L_drag", "L_steer", "L_press"))
    N["ltA"], N["ltB"] = exp["a"], exp["b"]
    N["kickDeg"] = exp["kick"]
    N["tOrbit"] = f2["t"]
    N["xOrbit"] = f2["x"]

    # Earth-rotation credit, approximated as a lower speed target
    rot = solve_orbit(v_target=V_TARGET - N["vRotLCA"])
    N["payloadExpRot"] = rot["payload"]

    # Hover and landing (W5, W6)
    m_land = S1.m_dry + 2000.0   # dry mass plus 2 t of propellant left [A]
    N["mLand"] = m_land
    N["hoverMdot"] = hover_mass_flow(m_land, S1.c_sl)
    N["minThrust"] = MIN_THROTTLE * S1.thrust_sl_engine
    N["minTW"] = N["minThrust"] / (m_land * G0)
    N["hoverMdotRatio"] = N["hoverMdot"] / S1.mdot_engine
    lb = landing_burn(m_land, 1)
    N["vTerminal"], N["landAccel"], N["landTime"] = lb["v_t"], lb["a_T"], lb["t"]
    N["landHeight"], N["landDV"], N["landProp"] = lb["h"], lb["dv"], lb["m_prop"]
    lb3 = landing_burn(m_land, 3)
    N["landHeightThree"], N["landTimeThree"] = lb3["h"], lb3["t"]
    # Timing sensitivity: igniting 0.5 s late at terminal speed
    N["lateHalfSecond"] = lb["v_t"] * 0.5

    # Price of reuse (W8)
    cases = {m: recovery_case(m) for m in ("ship", "rtls")}
    s1_noleg = falcon9_class()[0]
    s1_noleg.m_dry -= M_LEGS
    cases["catch"] = recovery_case("catch", s1=s1_noleg)
    for m, c in cases.items():
        k = m.capitalize()
        N[f"reserve{k}"] = c["reserve"]
        N[f"payload{k}"] = c["payload"]
        N[f"penalty{k}"] = 100 * (1 - c["payload"] / N["payloadExp"])
        N[f"dvReturn{k}"] = c["dv_return"]
        N[f"dvBoostback{k}"] = c["dv_bb"]
    N["dvEntry"] = DV_ENTRY
    N["mLegs"] = M_LEGS
    N["landDVdry"] = cases["ship"]["dv_land"]
    # Gear ratio: payload change per kg of stage-1 dry mass (expendable)
    s1_heavy = falcon9_class()[0]
    s1_heavy.m_dry += 1000.0
    N["gearOne"] = (N["payloadExp"] - solve_orbit(s1=s1_heavy)["payload"]) / 1000.0

    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps({k: float(v) for k, v in N.items()}, indent=2))
    write_tex(N)
    return N


def _fmt(v: float, nd: int) -> str:
    s = f"{v:,.{nd}f}"
    return s


# (macro name, value key, scale, decimals). Units are written in the text.
TEX = [
    ("mdotEng", "mdotEng", 1, 1), ("cSL", "cSL", 1, 0), ("cVac", "cVac", 1, 0),
    ("TvacEng", "TvacEng", 1e-3, 0), ("TslEng", "TslEng", 1e-3, 0),
    ("AeEng", "AeEng", 1, 3), ("DeEng", "DeEng", 1, 2),
    ("TengTen", "Teng10km", 1e-3, 0), ("TengThirty", "Teng30km", 1e-3, 0),
    ("cTwoVac", "cTwoVac", 1, 0), ("mdotTwo", "mdotTwo", 1, 1),
    ("burnOne", "burnOne", 1, 0), ("burnTwo", "burnTwo", 1, 0), ("liftoffTW", "liftoffTW", 1, 2),
    ("dvOneAloneVac", "dvStageOneAloneVac", 1, 0), ("dvOneAloneSL", "dvStageOneAloneSL", 1, 0),
    ("epsOne", "epsOne", 100, 1), ("sstoPropFrac", "ssto_propfrac", 100, 1),
    ("sstoMax", "ssto_propfrac", -100, 1),
    ("vCirc", "vCirc", 1, 0), ("vCircSurface", "vCircSurface", 1, 0), ("vEsc", "vEsc", 1, 0),
    ("vRotEq", "vRotEq", 1, 0), ("vRotLCA", "vRotLCA", 1, 0), ("vRotStarbase", "vRotStarbase", 1, 0),
    ("periodLEO", "periodLEO", 1, 1),
    ("payloadExp", "payloadExp", 1e-3, 1), ("payloadExpRot", "payloadExpRot", 1e-3, 1),
    ("mecoV", "mecoV", 1, 0), ("mecoH", "mecoH", 1e-3, 0), ("mecoX", "mecoX", 1e-3, 0),
    ("mecoGamma", "mecoGammaDeg", 1, 1), ("mZero", "mZero", 1e-3, 1),
    ("dvIdealOne", "dvIdealOne", 1, 0), ("dvIdealTwo", "dvIdealTwo", 1, 0),
    ("dvIdealTotal", "dvIdealTotal", 1, 0),
    ("lossGravOne", "lossgravOne", 1, 0), ("lossDragOne", "lossdragOne", 1, 0),
    ("lossSteerOne", "losssteerOne", 1, 0), ("lossPressOne", "losspressOne", 1, 0),
    ("lossGravTwo", "lossgravTwo", 1, 0), ("lossDragTwo", "lossdragTwo", 1, 0),
    ("lossSteerTwo", "losssteerTwo", 1, 0), ("lossPressTwo", "losspressTwo", 1, 0),
    ("lossTotal", "lossTotal", 1, 0), ("kickDeg", "kickDeg", 1, 2), ("tOrbit", "tOrbit", 1, 0), ("xOrbit", "xOrbit", 1e-3, 0),
    ("mLand", "mLand", 1e-3, 1), ("hoverMdot", "hoverMdot", 1, 1), ("minThrust", "minThrust", 1e-3, 0),
    ("minTW", "minTW", 1, 2), ("hoverMdotRatio", "hoverMdotRatio", 100, 0),
    ("vTerminal", "vTerminal", 1, 0), ("landAccel", "landAccel", 1, 1), ("landTime", "landTime", 1, 1),
    ("landHeight", "landHeight", 1, 0), ("landDV", "landDV", 1, 0), ("landProp", "landProp", 1, 0),
    ("landHeightThree", "landHeightThree", 1, 0), ("landTimeThree", "landTimeThree", 1, 1),
    ("lateHalfSecond", "lateHalfSecond", 1, 0),
    ("reserveShip", "reserveShip", 1e-3, 1), ("reserveRtls", "reserveRtls", 1e-3, 1),
    ("reserveCatch", "reserveCatch", 1e-3, 1),
    ("payloadShip", "payloadShip", 1e-3, 1), ("payloadRtls", "payloadRtls", 1e-3, 1),
    ("payloadCatch", "payloadCatch", 1e-3, 1),
    ("penaltyShip", "penaltyShip", 1, 0), ("penaltyRtls", "penaltyRtls", 1, 0),
    ("penaltyCatch", "penaltyCatch", 1, 0),
    ("dvReturnShip", "dvReturnShip", 1, 0), ("dvReturnRtls", "dvReturnRtls", 1, 0),
    ("dvBoostbackRtls", "dvBoostbackRtls", 1, 0), ("dvEntry", "dvEntry", 1, 0),
    ("mLegs", "mLegs", 1e-3, 1), ("landDVdry", "landDVdry", 1, 0), ("gearOne", "gearOne", 1, 3),
]


def write_tex(N: dict) -> None:
    lines = ["% AUTO-GENERATED by `python -m sim.ch02_results`. Do not edit by hand.",
             "% Every number in Chapter 2 that comes from the model is a macro here."]
    for name, key, scale, nd in TEX:
        v = N[key] * scale if scale != -100 else 100 - 100 * N[key]
        lines.append(f"\\newcommand{{\\N{name}}}{{{_fmt(v, nd)}}}")
    OUT_TEX.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    out = main()
    for k, v in out.items():
        print(f"{k:22s} {v:14.4f}")
