"""Chapter 10 numbers and figures. Run: python -m thesis.ch10.figures.make_ch10"""
from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np

from sim.constants import G0
from sim.quaternion import rotation_matrix, tilt_angle
from sim.report import C1, C2, C3, INK2, W, save, write_macros
from sim.rigid_body import RigidRocket, cylinder_inertia, gimbaled_thrust, simulate, rk4_step

N = {}

# ---- W1: inertia of a Falcon 9-class booster at landing [A] -----------------
m_land = 24_200.0         # kg, Chapter 2 landing mass [A]
R = 3.7 / 2               # m, diameter [P]
L = 40.0                  # m, stage length [A] (not a published figure)
l_arm = 20.0              # m, CoM to engine gimbal plane [A]
T1 = 845e3                # N, one engine [P]
J = cylinder_inertia(m_land, R, L)
N.update(mLand=m_land, R=R, L=L, lArm=l_arm, Ixx=J[0, 0], Iyy=J[1, 1])

# ---- W2: gimbal torque ------------------------------------------------------
delta = np.radians(3.0)
tau = T1 * l_arm * np.sin(delta)
alpha = tau / J[1, 1]
N.update(delta=3.0, tau=tau, alphaDeg=np.degrees(alpha),
         tTen=np.sqrt(2 * np.radians(10.0) / alpha))      # time to rotate 10 deg from rest

# ---- W3: engine-out with three engines in a row [A] --------------------------
d = 1.2                   # m, lateral spacing of the outer engines [A]
delta_req = np.arctan(d / (2 * l_arm))   # from  -2 l T sin(delta) + d T cos(delta) = 0
N.update(d=d, deltaReq=np.degrees(delta_req))
pos = np.array([[-l_arm, -d, 0.0], [-l_arm, 0.0, 0.0]])   # engine at +d has failed
rocket = RigidRocket(J=J, isp=282.0, engine_pos=pos, g_I=np.zeros(3))
x0 = np.concatenate(([m_land + 6000.0], np.zeros(6), [1, 0, 0, 0], np.zeros(3)))


def no_fix(t, x):
    return np.array([[T1, 0, 0], [T1, 0, 0]])


def gimbal_fix(t, x):
    # Yaw both engines so their side force at the tail cancels the offset torque.
    dy = delta_req
    return np.array([gimbaled_thrust(T1, 0.0, dy), gimbaled_thrust(T1, 0.0, dy)])


tA, XA = simulate(rocket, x0, no_fix, 3.0, 0.005)
tB, XB = simulate(rocket, x0, gimbal_fix, 3.0, 0.005)
tiltA = np.degrees([tilt_angle(x[7:11]) for x in XA])
tiltB = np.degrees([tilt_angle(x[7:11]) for x in XB])
N.update(tiltNoFix=tiltA[-1], tiltFix=tiltB[-1], rateNoFix=np.degrees(np.abs(XA[-1, 13])))

fig, ax = plt.subplots(1, 2, figsize=(W, 2.4))
ax[0].plot(tA, tiltA, color=C2, label="no correction")
ax[0].plot(tB, tiltB, color=C1, label=f"both engines gimballed {N['deltaReq']:.1f}°")
ax[0].set(xlabel="Time (s)", ylabel="Tilt from vertical (deg)", title="Engine-out: attitude")
ax[0].legend(fontsize=8, loc="upper left")
ax[1].plot(tA, np.degrees(XA[:, 13]), color=C2)
ax[1].plot(tB, np.degrees(XB[:, 13]), color=C1)
ax[1].set(xlabel="Time (s)", ylabel="Yaw rate (deg/s)", title="Engine-out: body rate")
fig.tight_layout()
save(fig, 10, "fig10_engine_out")

# ---- W4: quaternion norm drift --------------------------------------------
Jt = np.diag([1.0, 2.0, 3.0])
free = RigidRocket(J=Jt, isp=300.0, engine_pos=[[0, 0, 0]], g_I=np.zeros(3))
xq = np.concatenate(([1.0], np.zeros(6), [1, 0, 0, 0], [0.4, 0.2, 0.9]))
dt = 0.05
errs = {}
for norm in (False, True):
    x = xq.copy()
    e = []
    for _ in range(4000):   # 200 s
        x = rk4_step(lambda s: free.derivatives(s, np.zeros((1, 3))), x, dt, normalize_quaternion=norm)
        e.append(abs(np.linalg.norm(x[7:11]) - 1.0))
    errs[norm] = np.array(e)
N.update(normErrRaw=errs[False][-1], normErrFix=max(errs[True].max(), 1e-16))
sci = lambda v: "{:.1e}".format(v).replace("e-0", r"\times10^{-").replace("e-", r"\times10^{-") + "}"
N["normErrRawS"] = sci(errs[False][-1])

# ---- W5: intermediate-axis (tennis racket) instability -----------------------
xd = np.concatenate(([1.0], np.zeros(6), [1, 0, 0, 0], [1e-3, 1.0, 1e-3]))
tD, XD = simulate(free, xd, lambda t, x: np.zeros((1, 3)), 60.0, 0.002)
E = np.array([0.5 * w @ Jt @ w for w in XD[:, 11:14]])
H = np.array([np.linalg.norm(Jt @ w) for w in XD[:, 11:14]])
N.update(energyErr=np.ptp(E) / E[0], momErr=np.ptp(H) / H[0])
N["energyErrS"] = sci(max(np.ptp(E) / E[0], 1e-16))
N["momErrS"] = sci(max(np.ptp(H) / H[0], 1e-16))

fig, ax = plt.subplots(1, 2, figsize=(W, 2.4))
ax[0].semilogy(np.arange(1, 4001) * dt, np.maximum(errs[False], 1e-17), color=C2, label="RK4, no renormalisation")
ax[0].semilogy(np.arange(1, 4001) * dt, np.maximum(errs[True], 1e-17), color=C1, label="RK4 + renormalisation")
ax[0].set(xlabel="Time (s)", ylabel="| |q| - 1 |", title="Quaternion norm drift (dt = 0.05 s)", ylim=(1e-17, 1))
ax[0].legend(fontsize=7.5, loc="upper right")
for i, (col, lab) in enumerate(((C1, r"$\omega_x$ (min axis)"), (C2, r"$\omega_y$ (intermediate)"), (C3, r"$\omega_z$ (max axis)"))):
    ax[1].plot(tD, XD[:, 11 + i], color=col, lw=1.2, label=lab)
ax[1].set(xlabel="Time (s)", ylabel="Body rate (rad/s)", title="Spin about the intermediate axis flips")
ax[1].legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.32), ncol=3, handlelength=1.2)
ax[1].set_title("Spin about the intermediate axis flips", pad=6)
fig.tight_layout()
save(fig, 10, "fig10_quaternion_dzhanibekov")

write_macros(10, "Nx", N, [
    ("mLand", "mLand", 1e-3, 1), ("L", "L", 1, 0), ("lArm", "lArm", 1, 0),
    ("Ixx", "Ixx", 1e-3, 0), ("Iyy", "Iyy", 1e-6, 2),
    ("tau", "tau", 1e-3, 0), ("alphaDeg", "alphaDeg", 1, 1), ("tTen", "tTen", 1, 2),
    ("d", "d", 1, 1), ("deltaReq", "deltaReq", 1, 2),
    ("tiltNoFix", "tiltNoFix", 1, 1), ("tiltFix", "tiltFix", 1, 3), ("rateNoFix", "rateNoFix", 1, 1),
    ("normErrRaw", "normErrRawS", 1, 0), ("energyErr", "energyErrS", 1, 0), ("momErr", "momErrS", 1, 0),
])

if __name__ == "__main__":
    for k, v in N.items():
        print(f"{k:12s} {v}")
