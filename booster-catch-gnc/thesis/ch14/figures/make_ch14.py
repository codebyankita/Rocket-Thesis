"""Chapter 14 numbers and figures. Run: python -m thesis.ch14.figures.make_ch14  (about 1 minute)"""
from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np

import control.authority as au
from control.allocation import W_ATT, allocate_pinv_clip, allocate_qp, effectiveness, inner13
from control.attitude import Actuator, LoopSim, loop_margins, pid_gains
from control.vehicle import Booster
from sim.constants import G0
from sim.report import C1, C2, C3, C4, INK2, W, save, write_macros

N: dict = {}
B = Booster()
b = B.control_gain()
N.update(m=B.m / 1e3, Jyy=B.Jyy / 1e6, hover=100 * B.hover_throttle(3), b=b,
         bDeg=b * np.pi / 180, lg=B.l_gimbal, Tmn=B.T_engine / 1e6)

# ---------------------------------------------------------------------------
# 14.1 PID design and margins
# ---------------------------------------------------------------------------
WN, ZETA = 1.5, 0.7
kp, kd, ki = pid_gains(b, WN, ZETA, wi=0.2 * WN)
gm, pm, wc, gml = loop_margins(b, kp, kd, ki, B.act_tau, B.delay)
N.update(wn=WN, zeta=ZETA, kp=kp, kd=kd, ki=ki, gm=gm, pm=pm, wc=wc, gml=gml)

wns = np.linspace(0.3, 6.0, 60)
fig, ax = plt.subplots(1, 2, figsize=(W, 2.6))
for dly, col in ((0.03, C1), (0.10, C2), (0.20, C4)):
    M = np.array([loop_margins(b, *pid_gains(b, x, ZETA, wi=0.2 * x), B.act_tau, dly)[:2] for x in wns])
    ax[0].plot(wns, M[:, 1], color=col, label=f"delay {int(dly * 1000)} ms")
    gmv = np.where(M[:, 1] > 0, M[:, 0], np.nan)      # a gain margin means nothing once unstable
    ax[1].plot(wns, gmv, color=col)
ax[0].axhline(30, color=INK2, ls="--", lw=1)
ax[1].axhline(6, color=INK2, ls="--", lw=1)
ax[0].set(xlabel=r"Designed bandwidth $\omega_n$ (rad/s)", ylabel="Phase margin (deg)", ylim=(-20, 80))
ax[1].set(xlabel=r"Designed bandwidth $\omega_n$ (rad/s)", ylabel="Gain margin (dB)", ylim=(0, 40))
ax[0].legend(fontsize=7, loc="lower left")
ax[0].axvline(WN, color=C3, lw=0.8, ls=":")
ax[1].axvline(WN, color=C3, lw=0.8, ls=":")
fig.tight_layout()
save(fig, 14, "fig14_margins")
# largest bandwidth that keeps 30 deg / 6 dB with 30 ms and 100 ms delay
for dly, key in ((0.03, "Short"), (0.10, "Long")):
    ok = [x for x in wns if (lambda m: m[1] >= 30 and m[0] >= 6)(loop_margins(b, *pid_gains(b, x, ZETA, wi=0.2 * x), B.act_tau, dly))]
    N[f"wnMax{key}"] = max(ok) if ok else 0.0

# ---------------------------------------------------------------------------
# 14.6 Saturation, windup and rate limits
# ---------------------------------------------------------------------------
dist = -3 * B.hover_throttle() * B.T_engine * 0.10 / B.Jyy     # 0.10 m CoM offset [A]
N["distGimbal"] = np.degrees(-dist / b)


def sim(step_deg, aw, rate_deg, wn=WN):
    g = pid_gains(b, wn, ZETA, wi=0.2 * wn)
    act = Actuator(B.act_tau, B.gimbal_max, np.radians(rate_deg))
    s = LoopSim(b, *g, act, B.delay, dist=dist, anti_windup=aw, kaw=2.0)
    return s.run(lambda t: np.radians(step_deg) if t > 1 else 0.0, 15.0)


small = sim(2, True, 30)
noaw = sim(20, False, 30)
aw = sim(20, True, 30)
hi30 = sim(2, True, 30, wn=3.0)
hi10 = sim(2, True, 10, wn=3.0)
N["smallOS"] = (np.degrees(small[:, 1].max()) - 2) / 2 * 100
N["smallGimbal"] = np.degrees(np.abs(small[:, 3]).max())
N["noawOS"] = (np.degrees(noaw[:, 1].max()) - 20) / 20 * 100
N["awOS"] = max(0.0, (np.degrees(aw[:, 1].max()) - 20) / 20 * 100)
N["hiTenAmp"] = np.ptp(np.degrees(hi10[hi10[:, 0] > 10, 1])) / 2
N["hiThirtyAmp"] = np.ptp(np.degrees(hi30[hi30[:, 0] > 10, 1])) / 2

fig, ax = plt.subplots(1, 3, figsize=(W, 2.5))
for o, col, lab in ((noaw, C2, "no anti-windup"), (aw, C1, "with anti-windup")):
    ax[0].plot(o[:, 0], np.degrees(o[:, 1]), color=col, label=lab)
    ax[1].plot(o[:, 0], np.degrees(o[:, 3]), color=col)
ax[0].plot(aw[:, 0], np.degrees(aw[:, 2]), color=INK2, ls=":", lw=1)
ax[1].axhline(15, color=INK2, ls="--", lw=0.8); ax[1].axhline(-15, color=INK2, ls="--", lw=0.8)
for o, col, lab in ((hi30, C1, "rate limit 30 deg/s"), (hi10, C2, "rate limit 10 deg/s")):
    ax[2].plot(o[:, 0], np.degrees(o[:, 1]), color=col, label=lab)
ax[0].set(xlabel="Time (s)", title="(a) 20 deg tilt command", ylabel="Tilt (deg)")
ax[1].set(xlabel="Time (s)", title="(b) gimbal angle (deg)")
ax[2].set(xlabel="Time (s)", title=r"(c) $\omega_n$ = 3 rad/s, 2 deg step", ylim=(-30, 35))
ax[2].legend(fontsize=7, loc="lower right")
fig.tight_layout()
save(fig, 14, "fig14_saturation")

# ---------------------------------------------------------------------------
# 14.3 / 14.4 Control authority along the descent
# ---------------------------------------------------------------------------
au.CD_BODY = 1.2
D = au.descent(B, h0=40_000.0, v0=900.0, h_burn=1_500.0)
fin = np.array([au.fin_torque(B, q, M) for _, _, q, M in D])
i_max = np.argmax(fin)
N.update(qMax=D[:, 2].max() / 1e3, machQmax=D[np.argmax(D[:, 2]), 3], hQmax=D[np.argmax(D[:, 2]), 0] / 1e3,
         vBurn=D[-1, 1], finMax=fin.max() / 1e6, finTop=fin[0] / 1e6, hTop=D[0, 0] / 1e3,
         rcs=au.rcs_torque(B) / 1e6, gim13=au.gimbal_torque(B, 13, 0.6) / 1e6,
         gim3=au.gimbal_torque(B, 3, B.hover_throttle()) / 1e6)
h_fin_eq_rcs = D[np.argmax(fin > au.rcs_torque(B)), 0] / 1e3
N["hFinRcs"] = h_fin_eq_rcs
fig, ax = plt.subplots(figsize=(W * 0.7, 3.0))
ax.semilogx(fin / 1e6, D[:, 0] / 1e3, color=C1, label="grid fins (2 fins, 20 deg)")
ax.axvline(au.rcs_torque(B) / 1e6, color=C3, ls="--", label="cold-gas thrusters")
ax.plot([au.gimbal_torque(B, 13, 0.6) / 1e6] * 2, [0, 1.5], color=C2, lw=2.5, label="13 engines, 60%, 15 deg gimbal")
ax.plot([au.gimbal_torque(B, 3, B.hover_throttle()) / 1e6] * 2, [0, 1.5], color=C4, lw=2.5, label="3 engines at hover, 15 deg")
ax.set(xlabel="Largest pitch torque (MN m)", ylabel="Altitude (km)", ylim=(0, 41))
ax.legend(fontsize=7, loc="lower left", bbox_to_anchor=(0.1, 0.06))
save(fig, 14, "fig14_authority")

# ---------------------------------------------------------------------------
# 14.5 Thrust allocation across the inner 13 engines
# ---------------------------------------------------------------------------
T, tan = B.T_engine, np.tan(B.gimbal_max)
yz = inner13()
Bm = effectiveness(yz, B.l_gimbal)
on13 = np.ones(13)
Fx = 13 * 0.6 * T
dem = np.linspace(0, 160e6, 33)
ach = {"pinv": [], "qp": []}
for My in dem:
    d = np.array([Fx, 0, 0, 0, My, 0])
    for key, f in (("pinv", allocate_pinv_clip), ("qp", allocate_qp)):
        x = f(Bm, d, 0.4 * T, T, tan, on13, W=W_ATT)
        ach[key].append((Bm @ x)[4])
ach = {k: np.array(v) for k, v in ach.items()}
# largest pitch torque at exactly this axial thrust, with zero roll and yaw torque (LP)
import cvxpy as cp
xv = cp.Variable(39)
uu, vv, ww = xv[:13] / T, xv[13:26] / T, xv[26:] / T
Bs = Bm / np.array([T] * 3 + [T * 25] * 3)[:, None]
cons = [uu >= 0.4, uu <= 1, cp.abs(vv) <= tan * uu, cp.abs(ww) <= tan * uu,
        Bs[0] @ xv == Fx / T, Bs[3] @ xv == 0, Bs[5] @ xv == 0]
cp.Problem(cp.Maximize(Bs[4] @ xv), cons).solve(solver="CLARABEL")
N["MyMax"] = (Bm @ xv.value)[4] / 1e6
N["qpSat"] = None
k30 = np.argmin(np.abs(dem - 30e6))
N["pinvAt"] = ach["pinv"][k30] / 1e6
N["qpAt"] = ach["qp"][k30] / 1e6
N["pinvSat"] = ach["pinv"].max() / 1e6
N["qpSat"] = ach["qp"].max() / 1e6

# engine-out with the 3 centre engines: keep hover thrust, zero moment
on2 = np.r_[1, 1, 0, np.zeros(10)]
W0 = B.m * G0
x2 = allocate_qp(Bm, np.array([W0, 0, 0, 0, 0, 0]), 0.4 * T, T, tan, on2, W=W_ATT)
F2 = Bm @ x2
u2 = x2[:13][:2]
g2 = np.degrees(np.arctan(np.hypot(x2[13:26][:2], x2[26:][:2]) / u2))
N.update(eoThr=100 * u2.mean() / T, eoGimbal=g2.max(), eoSide=np.hypot(F2[1], F2[2]) / 1e3,
         eoSideAcc=np.hypot(F2[1], F2[2]) / B.m)

fig, ax = plt.subplots(figsize=(W * 0.62, 2.8))
ax.plot(dem / 1e6, dem / 1e6, color=INK2, ls=":", lw=1, label="demand")
ax.plot(dem / 1e6, ach["qp"] / 1e6, color=C1, label="constrained QP")
ax.plot(dem / 1e6, ach["pinv"] / 1e6, color=C2, label="pseudo-inverse + clipping")
ax.axhline(N["MyMax"], color=C3, ls="--", lw=1, label="largest possible")
ax.set(xlabel="Demanded pitch torque (MN m)", ylabel="Delivered (MN m)")
ax.legend(fontsize=7, loc="upper left")
save(fig, 14, "fig14_allocation")

spec = [("m", "m", 1, 0), ("Jyy", "Jyy", 1, 0), ("hover", "hover", 1, 0), ("b", "b", 1, 3), ("bDeg", "bDeg", 1, 4),
        ("lg", "lg", 1, 0), ("Tmn", "Tmn", 1, 2), ("wn", "wn", 1, 1), ("zeta", "zeta", 1, 1),
        ("kp", "kp", 1, 2), ("kd", "kd", 1, 2), ("ki", "ki", 1, 2), ("gm", "gm", 1, 1), ("pm", "pm", 1, 0),
        ("wc", "wc", 1, 2), ("gml", "gml", 1, 1), ("wnMaxShort", "wnMaxShort", 1, 1), ("wnMaxLong", "wnMaxLong", 1, 1),
        ("distGimbal", "distGimbal", 1, 2), ("smallOS", "smallOS", 1, 0), ("smallGimbal", "smallGimbal", 1, 1),
        ("noawOS", "noawOS", 1, 0), ("awOS", "awOS", 1, 0), ("hiTenAmp", "hiTenAmp", 1, 0),
        ("hiThirtyAmp", "hiThirtyAmp", 1, 2),
        ("qMax", "qMax", 1, 0), ("machQmax", "machQmax", 1, 1), ("hQmax", "hQmax", 1, 1), ("vBurn", "vBurn", 1, 0),
        ("finMax", "finMax", 1, 0), ("finTop", "finTop", 1, 2), ("hTop", "hTop", 1, 0), ("rcs", "rcs", 1, 2),
        ("gimThirteen", "gim13", 1, 0), ("gimThree", "gim3", 1, 0), ("hFinRcs", "hFinRcs", 1, 0),
        ("MyMax", "MyMax", 1, 0), ("pinvAt", "pinvAt", 1, 1), ("qpAt", "qpAt", 1, 1), ("pinvSat", "pinvSat", 1, 0), ("qpSat", "qpSat", 1, 0),
        ("eoThr", "eoThr", 1, 0), ("eoGimbal", "eoGimbal", 1, 1), ("eoSide", "eoSide", 1, 0), ("eoSideAcc", "eoSideAcc", 1, 2)]
write_macros(14, "Nc", N, spec)
if __name__ == "__main__":
    for k, v in N.items():
        print(k, v)
