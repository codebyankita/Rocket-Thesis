"""Chapter 17 figures and numbers: the catch envelope derived from geometry.
Run: python -m thesis.ch17.figures.make_ch17   (about 1 minute)
"""
from __future__ import annotations

import json

import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from capture.envelope import CONSTRAINTS, G, NICE, PARAMS, Geometry, LegLanding, caught, convex_ok_np
from sim.report import C1, C2, C3, C4, INK2, W, outdir, save, write_macros

OUT = outdir(17)
RNG_SEED = 1717
N_MC = 200_000

# Illustrative error budgets at the moment the arms start to close (1 sigma, per axis) [A].
# These are NOT results of any guidance law; they only show which limit binds.
BUDGET = dict(pos_xy=0.3, pos_z=0.2, vel_xy=0.10, vel_z=0.10, tilt=0.3, rate_xy=0.10, roll=0.5, rate_z=0.10)

# Published envelopes of open-source catch simulators (docs/lit_search_capture_envelope.md)
PRIOR = {
    "Aidenn8": dict(pos=1.0, v_down=1.5, v_h=0.5, tilt=3.0, rate=0.0),
    "Muzenitov": dict(pos=10.0, v_down=5.0, v_h=2.0, tilt=3.0, rate=5.0),
    "Hypnotic008": dict(pos=1.0, v_down=1.0, v_h=0.5, tilt=0.5, rate=1.0),
}


SHORT = dict(D="diameter", l_pin="pins above CoM", l_base="pins above skirt", pin_out="pin length",
             pin_w="pin width", rail_L="rail length", gap="open-arm gap", c_y="side clearance",
             t_c="arm closing time", v_side="side contact speed", c_z="clearance above rail",
             band="bumper band height", stroke="shock stroke", n_load="allowed g-load",
             comply="bumper compliance", c_T="skirt-tower clearance", e_stab="stabilizer-pin range")


def nominal_state(g: Geometry):
    """Target pin height and descent speed: descend at a quarter of the allowed speed, aim
    for the middle of the remaining height window."""
    v_nom = 0.25 * g.v_down
    return v_nom, 0.5 * (g.h_start_min(v_nom) + g.h_start_max(v_nom))


def sample(g: Geometry, n, rng, budget=BUDGET, scale=1.0):
    v_nom, h_nom = nominal_state(g)
    b = {k: v * scale for k, v in budget.items()}
    ang = np.radians(np.c_[rng.normal(0, b["tilt"], n), rng.normal(0, b["tilt"], n), rng.normal(0, b["roll"], n)])
    R = Rot.from_rotvec(ang).as_matrix()
    w = np.radians(np.c_[rng.normal(0, b["rate_xy"], (n, 2)), rng.normal(0, b["rate_z"], n)])
    # position errors are errors of the CoM about the CoM position that puts the pins on target
    p = np.c_[rng.normal(0, b["pos_xy"], (n, 2)), h_nom - g.l_pin + rng.normal(0, b["pos_z"], n)]
    v = np.c_[rng.normal(0, b["vel_xy"], (n, 2)), -v_nom + rng.normal(0, b["vel_z"], n)]
    return p, v, R, w, ang


def mc(g, n=N_MC, seed=RNG_SEED, scale=1.0):
    rng = np.random.default_rng(seed)
    p, v, R, w, _ = sample(g, n, rng, scale=scale)
    ok, m = caught(g, p, v, R, w)
    M = np.stack([m[k] for k in CONSTRAINTS])
    viol = {k: float(np.mean(m[k] < 0)) for k in CONSTRAINTS}
    fails = ~ok
    bind = np.argmin(M[:, fails], axis=0) if fails.any() else np.array([], int)
    share = {k: float(np.mean(bind == i)) if fails.any() else 0.0 for i, k in enumerate(CONSTRAINTS)}
    return dict(p_catch=float(ok.mean()), viol=viol, bind_share=share)


def inner_check(g, n=200_000, seed=7):
    """Is the small-angle convex set inside the exact set? Sample uniformly near the
    boundary (each component up to its one-at-a-time limit)."""
    rng = np.random.default_rng(seed)
    L = g.limits()
    p = np.c_[rng.uniform(-1, 1, n) * L["x"], rng.uniform(-1, 1, n) * L["y"], rng.uniform(0, g.band, n) - g.l_pin]
    v = np.c_[rng.uniform(-1, 1, n) * L["v_x"], rng.uniform(-1, 1, n) * L["v_y"], -rng.uniform(0, L["v_down"], n)]
    ang = np.radians(np.c_[rng.uniform(-1, 1, (n, 2)) * L["tilt"], rng.uniform(-1, 1, n) * L["roll"]])
    w = np.radians(np.c_[rng.uniform(-1, 1, (n, 2)) * L["rate_xy"], rng.uniform(-1, 1, n) * L["rate_z"]])
    ok_e, m = caught(g, p, v, Rot.from_rotvec(ang).as_matrix(), w)
    ok_c = convex_ok_np(g, p, v, ang[:, :2], ang[:, 2], w)
    bad = ok_c & ~ok_e
    worst = float(-np.min(np.stack([m[k][bad] for k in CONSTRAINTS]))) if bad.any() else 0.0
    return dict(n=n, exact_ok=int(ok_e.sum()), convex_ok=int(ok_c.sum()), false_accept=int(bad.sum()),
                worst_false=worst, conservative=int((ok_e & ~ok_c).sum()))


def convex_vs_exact_mc(g, n=N_MC, seed=RNG_SEED):
    """Catch probability under the illustrative budget: exact set vs convex inner set."""
    rng = np.random.default_rng(seed)
    p, v, R, w, ang = sample(g, n, rng)
    ok_e, _ = caught(g, p, v, R, w)
    ok_c = convex_ok_np(g, p, v, ang[:, :2], ang[:, 2], w)
    return dict(exact=float(ok_e.mean()), convex=float(ok_c.mean()), false=int((ok_c & ~ok_e).sum()))


def prior_check(g, n=100_000, seed=11):
    """Sample uniformly inside each published box envelope; how many states does the
    geometry-derived envelope reject? Mapping assumption: their position target is our pin
    point at its nominal height; their tilt and rate bound the booster axis."""
    rng = np.random.default_rng(seed)
    v_nom, h_nom = nominal_state(g)
    res = {}
    for name, e in PRIOR.items():
        # uniform in a ball (position), disc (horizontal speed), cone (tilt), ball (rate)
        def ball(r, d):
            x = rng.normal(size=(n, d)); x /= np.linalg.norm(x, axis=1, keepdims=True)
            return x * r * rng.uniform(0, 1, (n, 1)) ** (1 / d)
        dp = ball(e["pos"], 3)
        vh = ball(e["v_h"], 2)
        vz = -rng.uniform(0, e["v_down"], n)
        tilt = np.radians(e["tilt"]) * np.sqrt(rng.uniform(0, 1, n))
        az = rng.uniform(0, 2 * np.pi, n)
        ang = np.c_[tilt * np.cos(az), tilt * np.sin(az), np.zeros(n)]
        R = Rot.from_rotvec(ang).as_matrix()
        w = np.radians(ball(e["rate"], 3)) if e["rate"] > 0 else np.zeros((n, 3))
        b3 = R[:, :, 2]
        p = np.c_[dp[:, 0], dp[:, 1], h_nom + dp[:, 2]] - g.l_pin * b3
        v = np.c_[vh, vz]
        ok, m = caught(g, p, v, R, w)
        res[name] = dict(rejected=float(1 - ok.mean()),
                         top=max(CONSTRAINTS, key=lambda k: np.mean(m[k] < 0)))
    return res


def tornado(g0):
    base = mc(g0, n=60_000)["p_catch"]
    rows = []
    for k, (nom, lo, hi, *_r) in PARAMS.items():
        if lo == hi:
            continue
        a = mc(g0.with_(**{k: lo}), n=60_000)["p_catch"]
        b = mc(g0.with_(**{k: hi}), n=60_000)["p_catch"]
        rows.append((k, a, b))
    rows.sort(key=lambda r: -abs(r[2] - r[1]))
    return base, rows


SYM = dict(D="$D$", l_pin="$\\ell$", l_base="$\\ell_b$", pin_out="$p_o$", pin_w="$p_w$", rail_L="$L_r$",
           gap="$g_o$", c_y="$c_y$", t_c="$t_c$", v_side="$v_s$", c_z="$c_z$", band="$H_b$",
           stroke="$s$", n_load="$n$", comply="$\\delta_b$", c_T="$c_T$", e_stab="$e_s$")


def write_param_table():
    """LaTeX rows of the geometry parameters, straight from capture/envelope.PARAMS."""
    tag = dict(A="\\tagA", E="\\tagE", P="\\tagP")
    rows = ["% AUTO-GENERATED by make_ch17.py from capture/envelope.py. Do not edit by hand."]
    for k, (nom, lo, hi, unit, lab, meaning) in PARAMS.items():
        rng = "--" if lo == hi else f"{lo:g} to {hi:g}"
        u = "$g$" if unit == "g" else unit
        rows.append(f"{SYM[k]} & {meaning} & {nom:g} & {rng} & {u} & {tag[lab]} \\\\")
    from sim.report import ROOT
    (ROOT / "thesis/ch17/ch17_params.tex").write_text("\n".join(rows) + "\n")


def fig_vertical(g):
    """Allowed (descent speed, pin height) region at the start of arm closing."""
    vd = np.linspace(0, 1.2, 400)
    fig, ax = plt.subplots(figsize=(W * 0.5, 2.7))
    lower = np.array([g.h_start_min(x) for x in vd])
    drop = (g.v_impact**2 - vd**2) / (2 * G) + g.t_c * vd
    upper = np.minimum(g.band, drop)
    ax.fill_between(vd, lower, upper, where=upper > lower, color=C1, alpha=0.25, lw=0)
    ax.plot(vd, lower, color=C1, lw=1.4, label="pins still above rail")
    ax.plot(vd, drop, color=C2, lw=1.4, label="drop onto rails")
    ax.axhline(g.band, color=C3, lw=1.4, label="top of bumper band")
    v_nom, h_nom = nominal_state(g)
    ax.plot([v_nom], [h_nom], "k*", ms=7)
    ax.set(xlabel="Descent speed (m/s)", ylabel="Pin height above rail (m)", ylim=(0, 4.5), xlim=(0, 1.2),
           title="(a) vertical window")
    ax.legend(fontsize=6.5, loc="upper left")
    fig.tight_layout()
    save(fig, 17, "fig17_vertical")


def fig_coupling(g):
    """How attitude and rate use up the position budget along the arms (pin-point view)."""
    fig, ax = plt.subplots(figsize=(W * 0.5, 2.7))
    rates = np.linspace(0, 1.2, 200)
    for tilt, col in ((0.0, C1), (1.0, C2), (2.0, C3)):
        budget = g.X_rail - g.l_pin * np.radians(tilt) - g.l_pin * np.radians(rates) * g.t_c
        ax.plot(rates, np.maximum(budget, 0), color=col, lw=1.4, label=f"tilt {tilt:.0f}$^\\circ$")
    ax.set(xlabel="Pitch rate (deg/s)", ylabel="Offset left along the arm (m)",
           title="(b) attitude uses the position budget", ylim=(0, g.X_rail * 1.1))
    ax.legend(fontsize=7)
    fig.tight_layout()
    save(fig, 17, "fig17_coupling")


def fig_sensitivity(base, rows, budget_res):
    fig, ax = plt.subplots(1, 2, figsize=(W, 3.0), gridspec_kw=dict(width_ratios=[1.1, 1]))
    keys = [r[0] for r in rows][:10]
    for i, (k, a, b) in enumerate(rows[:10]):
        ax[0].plot([a, b], [i, i], color=INK2, lw=1)
        ax[0].plot([a], [i], "o", color=C1, ms=4)
        ax[0].plot([b], [i], "s", color=C2, ms=4)
    ax[0].axvline(base, color="k", ls="--", lw=0.8)
    ax[0].set_yticks(range(len(keys)), [SHORT[k] for k in keys], fontsize=6.5)
    ax[0].invert_yaxis()
    ax[0].set(xlabel="P(catch) under the illustrative budget", title="(a) low (circle) / high (square) value")
    v = budget_res["viol"]
    ks = sorted(CONSTRAINTS, key=lambda k: -v[k])
    ax[1].barh(range(len(ks)), [100 * v[k] for k in ks], color=C1)
    ax[1].set_yticks(range(len(ks)), [NICE[k] for k in ks], fontsize=6.5)
    ax[1].invert_yaxis()
    ax[1].set(xlabel="Violated (% of samples)", title="(b) which limit fails")
    fig.tight_layout()
    save(fig, 17, "fig17_sensitivity")


if __name__ == "__main__":
    g = Geometry()
    L = g.limits()
    leg = LegLanding().limits()
    res = mc(g)
    res2 = mc(g, scale=2.0)
    base, rows = tornado(g)
    inner = inner_check(g)
    inner_lo = inner_check(g.with_(t_c=1.5, l_pin=30.0, e_stab=0.3), seed=8)
    inner_hi = inner_check(g.with_(t_c=5.0, l_pin=45.0, e_stab=0.05), seed=9)
    cvx_mc = convex_vs_exact_mc(g)
    prior = prior_check(g)
    v_nom, h_nom = nominal_state(g)
    fig_vertical(g); fig_coupling(g); fig_sensitivity(base, rows, res)
    rep = dict(limits={k: float(x) for k, x in L.items()}, leg=leg, mc=res, mc2=res2, tornado=rows,
               tornado_base=base, inner=inner, inner_lo=inner_lo, inner_hi=inner_hi, cvx_mc=cvx_mc, prior=prior, v_nom=v_nom, h_nom=h_nom, budget=BUDGET)
    (OUT / "ch17_report.json").write_text(json.dumps(rep, indent=2, default=float))
    N = {f"L{k}": float(x) for k, x in L.items() if isinstance(x, (float, np.floating, int))}
    N.update(legX=leg["x"], legVd=leg["v_down"], legVs=leg["v_side"], legTilt=leg["tilt"],
             pCatch=100 * res["p_catch"], pCatchTwo=100 * res2["p_catch"],
             vNom=v_nom, hNom=h_nom,
             innerN=inner["n"], innerFalse=inner["false_accept"], innerCons=inner["conservative"],
             innerExact=inner["exact_ok"], innerConvex=inner["convex_ok"],
             innerFalseAll=inner["false_accept"] + inner_lo["false_accept"] + inner_hi["false_accept"],
             cvxExact=100 * cvx_mc["exact"], cvxConvex=100 * cvx_mc["convex"], cvxFalse=cvx_mc["false"],
             priorA=100 * prior["Aidenn8"]["rejected"], priorM=100 * prior["Muzenitov"]["rejected"],
             priorH=100 * prior["Hypnotic008"]["rejected"],
             tornTop=PARAMS[rows[0][0]][5], tornTopLo=100 * rows[0][1], tornTopHi=100 * rows[0][2],
             tornSecond=PARAMS[rows[1][0]][5], tornSecondLo=100 * rows[1][1], tornSecondHi=100 * rows[1][2],
             tornBase=100 * base)
    for k in CONSTRAINTS:
        N[f"viol{k.replace('_', '')}"] = 100 * res["viol"][k]
        N[f"bind{k.replace('_', '')}"] = 100 * res["bind_share"][k]
    spec = [(k, k, 1, 2) for k in ("Lx", "Ly", "Lv_x", "Lv_y", "Lv_down", "Lh_drop", "Lv_impact")]
    spec = [(n.replace("_", ""), n, s, d) for n, _, s, d in spec]
    spec += [("Ltilt", "Ltilt", 1, 1), ("Ltiltbumper", "Ltilt_bumper", 1, 1), ("Ltilttower", "Ltilt_tower", 1, 1),
             ("Lratexy", "Lrate_xy", 1, 2), ("Lroll", "Lroll", 1, 1), ("Lratez", "Lrate_z", 1, 2),
             ("Lpinshift", "Lpin_shift_per_deg", 1, 2),
             ("legX", "legX", 1, 0), ("legVd", "legVd", 1, 1), ("legVs", "legVs", 1, 1), ("legTilt", "legTilt", 1, 0),
             ("pCatch", "pCatch", 1, 1), ("pCatchTwo", "pCatchTwo", 1, 1), ("vNom", "vNom", 1, 2), ("hNom", "hNom", 1, 2),
             ("innerN", "innerN", 1, 0), ("innerFalse", "innerFalse", 1, 0), ("innerCons", "innerCons", 1, 0),
             ("innerExact", "innerExact", 1, 0), ("innerConvex", "innerConvex", 1, 0),
             ("innerFalseAll", "innerFalseAll", 1, 0), ("cvxExact", "cvxExact", 1, 1), ("cvxConvex", "cvxConvex", 1, 1),
             ("cvxFalse", "cvxFalse", 1, 0),
             ("priorA", "priorA", 1, 0), ("priorM", "priorM", 1, 0), ("priorH", "priorH", 1, 0),
             ("tornTop", "tornTop", 1, 0), ("tornTopLo", "tornTopLo", 1, 0), ("tornTopHi", "tornTopHi", 1, 0),
             ("tornSecond", "tornSecond", 1, 0), ("tornSecondLo", "tornSecondLo", 1, 0),
             ("tornSecondHi", "tornSecondHi", 1, 0), ("tornBase", "tornBase", 1, 0)]
    for k in CONSTRAINTS:
        kk = k.replace("_", "")
        spec += [(f"viol{kk}", f"viol{kk}", 1, 1), (f"bind{kk}", f"bind{kk}", 1, 0)]
    write_macros(17, "Ne", N, spec)
    write_param_table()
    print(json.dumps(rep, indent=1, default=float))
