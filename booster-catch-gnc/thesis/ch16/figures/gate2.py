"""Gate 2 checks V1 to V4 and V7 (Chapter 16, Section 16.5). Tolerances were fixed
in docs/gate2_plan.md before this script was first run.

Run: python -m thesis.ch16.figures.gate2   (about 2 minutes; needs Basilisk: pip install bsk)
Writes thesis/ch16/figures/out/gate2_report.json and figure data.
"""
from __future__ import annotations

import json

import numpy as np

from sim.constants import G0
from sim.quaternion import rotation_matrix
from sim.report import outdir
from sim.rigid_body import RigidRocket, cylinder_inertia, gimbaled_thrust, rk4_step

OUT = outdir(16)
SLUG = 14.5939029        # kg
FT = 0.3048              # m
# NASA check-case brick (Murri, Jackson, Shelton 2015, Vol. II, Table 4) [P]
BRICK_M = 0.155404754 * SLUG
BRICK_J = np.diag([0.001894220, 0.006211019, 0.007194665]) * SLUG * FT**2
W0_BRICK = np.radians([10.0, 20.0, 30.0])        # initial body rates (ours) [A]


def integrate(rocket, x0, thrust_fn, T, dt, stage_time=False):
    """RK4. With stage_time=False the input is held over the step (zero-order hold,
    as in the closed-loop simulator); with True it is evaluated at each RK4 stage
    time, which is what a pure integrator-order test needs."""
    n = int(round(T / dt))
    X = np.zeros((n + 1, x0.size))
    X[0] = x0
    for k in range(n):
        t, x = k * dt, X[k]
        if not stage_time:
            X[k + 1] = rk4_step(lambda xx: rocket.derivatives(xx, thrust_fn(t, xx)), x, dt)
            continue
        f = lambda tt, xx: rocket.derivatives(xx, thrust_fn(tt, xx))
        k1 = f(t, x); k2 = f(t + dt / 2, x + dt / 2 * k1); k3 = f(t + dt / 2, x + dt / 2 * k2); k4 = f(t + dt, x + dt * k3)
        xn = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        xn[7:11] /= np.linalg.norm(xn[7:11])
        X[k + 1] = xn
    return np.arange(n + 1) * dt, X


# ---------------------------------------------------------------------------
# V1 rocket equation with gravity loss
# ---------------------------------------------------------------------------
def v1():
    m0, T, isp, tb = 350_000.0, 7.0e6, 350.0, 20.0
    r = RigidRocket(J=np.diag([1e6, 1e8, 1e8]), isp=isp, engine_pos=np.zeros((1, 3)))
    x0 = np.r_[m0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]
    _, X = integrate(r, x0, lambda t, x: np.array([[T, 0, 0]]), tb, 0.01)
    c = isp * G0
    m1 = m0 - T / c * tb
    dv_exact = c * np.log(m0 / m1) - G0 * tb
    dv_sim = X[-1, 4]
    return dict(dv_exact=dv_exact, dv_sim=dv_sim, rel_err=abs(dv_sim - dv_exact) / dv_exact, tol=1e-6)


# ---------------------------------------------------------------------------
# V2 conservation, torque-free asymmetric body
# ---------------------------------------------------------------------------
def v2(dt=0.005, T=60.0):
    r = RigidRocket(J=BRICK_J, isp=1e30, engine_pos=np.zeros((1, 3)), g_I=np.zeros(3))
    x0 = np.r_[BRICK_M, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, W0_BRICK]
    t, X = integrate(r, x0, lambda t, x: np.zeros((1, 3)), T, dt)
    H = np.array([rotation_matrix(x[7:11]) @ (BRICK_J @ x[11:14]) for x in X])
    E = np.array([0.5 * x[11:14] @ BRICK_J @ x[11:14] for x in X])
    return dict(H_drift=float(np.max(np.linalg.norm(H - H[0], axis=1)) / np.linalg.norm(H[0])),
                E_drift=float(np.max(np.abs(E - E[0])) / E[0]), tol=1e-8), (t, X)


# ---------------------------------------------------------------------------
# Basilisk runs (V3, V4)
# ---------------------------------------------------------------------------
def basilisk_run(m, J, r0, v0, q0, w0, T, dt, force_B=None, torque_B=None, force_N=None):
    from Basilisk.simulation import extForceTorque, spacecraft
    from Basilisk.utilities import RigidBodyKinematics as rbk
    from Basilisk.utilities import SimulationBaseClass, macros
    sim = SimulationBaseClass.SimBaseClass()
    proc = sim.CreateNewProcess("p")
    proc.addTask(sim.CreateNewTask("t", macros.sec2nano(dt)))
    sc = spacecraft.Spacecraft()
    sc.hub.mHub = m
    sc.hub.IHubPntBc_B = [list(row) for row in J]
    sc.hub.r_CN_NInit = list(r0)
    sc.hub.v_CN_NInit = list(v0)
    sc.hub.sigma_BNInit = list(rbk.EP2MRP(q0))
    sc.hub.omega_BN_BInit = list(w0)
    sim.AddModelToTask("t", sc)
    if force_B is not None or torque_B is not None or force_N is not None:
        ext = extForceTorque.ExtForceTorque()
        if force_B is not None:
            ext.extForce_B = list(force_B)
        if force_N is not None:
            ext.extForce_N = list(force_N)
        if torque_B is not None:
            ext.extTorquePntB_B = list(torque_B)
        sc.addDynamicEffector(ext)
        sim.AddModelToTask("t", ext)
    rec = sc.scStateOutMsg.recorder(macros.sec2nano(dt))
    sim.AddModelToTask("t", rec)
    sim.InitializeSimulation()
    sim.ConfigureStopTime(macros.sec2nano(T))
    sim.ExecuteSimulation()
    sig = np.array(rec.sigma_BN)
    C = np.array([np.array(rbk.MRP2C(s)).T for s in sig])       # C_{I/B}
    return dict(t=np.array(rec.times()) * 1e-9, r=np.array(rec.r_BN_N), v=np.array(rec.v_BN_N),
                w=np.array(rec.omega_BN_B), C=C)


def att_diff(C1, C2):
    """Largest rotation angle between two attitude histories (rad)."""
    return float(np.max([np.arccos(np.clip((np.trace(a.T @ b) - 1) / 2, -1, 1)) for a, b in zip(C1, C2)]))


def v3(dt=0.005, T=60.0):
    _, (t, X) = v2(dt, T)
    B = basilisk_run(BRICK_M, BRICK_J, np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), W0_BRICK, T, dt)
    n = min(len(B["t"]), len(t))
    dw = float(np.max(np.abs(B["w"][:n] - X[:n, 11:14])))
    C = np.array([rotation_matrix(x[7:11]) for x in X[:n]])
    return dict(max_rate_diff=dw, max_att_diff=att_diff(C, B["C"][:n]), tol_rate=1e-6, tol_att=1e-6,
                basilisk_version=__import__("Basilisk").__version__), (t[:n], X[:n], B)


def v4(dt=0.005, T=20.0):
    m = 320_000.0
    J = cylinder_inertia(m, 4.5, 71.0)
    F_B = np.array([4.0e6, 2.0e5, -1.0e5])               # constant body-fixed force (N)
    M_B = np.array([1.0e5, 3.0e6, -2.0e6])               # constant body torque (N m)
    q0 = np.array([np.cos(0.05), 0, np.sin(0.05), 0])
    w0 = np.array([0.0, 0.01, -0.02])
    g = np.array([-G0, 0, 0])
    r = RigidRocket(J=J, isp=1e30, engine_pos=np.zeros((1, 3)), g_I=g, aero=lambda x: (np.zeros(3), M_B))
    x0 = np.r_[m, 1000.0, 0, 0, -50.0, 3.0, 0, q0, w0]
    t, X = integrate(r, x0, lambda t, x: F_B[None, :], T, dt)
    B = basilisk_run(m, J, x0[1:4], x0[4:7], q0, w0, T, dt, force_B=F_B, torque_B=M_B, force_N=m * g)
    n = min(len(B["t"]), len(t))
    dr = float(np.max(np.linalg.norm(B["r"][:n] - X[:n, 1:4], axis=1)))
    C = np.array([rotation_matrix(x[7:11]) for x in X[:n]])
    return dict(max_pos_diff=dr, max_att_diff=att_diff(C, B["C"][:n]), travel=float(np.linalg.norm(X[-1, 1:4] - X[0, 1:4])),
                tol_pos=1e-3, tol_att=1e-6), (t[:n], X[:n], B)


# ---------------------------------------------------------------------------
# V7 time-step study: open-loop booster with smooth thrust, aero torque
# ---------------------------------------------------------------------------
def v7_open_loop(T=25.0):
    m0 = 355_000.0
    J = cylinder_inertia(m0, 4.5, 71.0)
    pos = np.array([[-25.0, 1.4 * np.cos(a), 1.4 * np.sin(a)] for a in np.radians([90, 210, 330])])
    r = RigidRocket(J=J, isp=350.0, engine_pos=pos, aero=lambda x: (np.zeros(3), np.array([0, 2e6 * np.sin(0.3 * x[1]), 0])))

    def thrust(t, x):
        th = 0.7 + 0.2 * np.sin(0.4 * t)
        d = np.radians(1.0) * np.sin(0.8 * t)
        return np.array([gimbaled_thrust(th * 2.452e6, d, 0.5 * d) for _ in range(3)])

    x0 = np.r_[m0, 1200.0, 150.0, 0, -110.0, -5.0, 0, 1, 0, 0, 0, 0, 0, 0]
    out = {}
    for st in (True, False):
        ref = integrate(r, x0, thrust, T, 0.00125, st)[1][-1]
        rows = []
        for dt in (0.08, 0.04, 0.02, 0.01, 0.005):
            X = integrate(r, x0, thrust, T, dt, st)[1][-1]
            rows.append(dict(dt=dt, pos_err=float(np.linalg.norm(X[1:4] - ref[1:4]))))
        e = np.array([r_["pos_err"] for r_ in rows])
        order = np.polyfit(np.log([r_["dt"] for r_ in rows[1:]]), np.log(e[1:]), 1)[0]   # 0.08 s is outside the asymptotic range
        out["stage" if st else "zoh"] = dict(rows=rows, order=float(order))
    out["order"] = out["stage"]["order"]
    return out


def v7_closed_loop():
    """Truth substeps per 10 ms control step; reference = 16 substeps (0.625 ms)."""
    from simulator.config import SimConfig
    from simulator.flight import run_flight
    out = {}
    for sub in (1, 2, 4, 8, 16):
        o = run_flight(SimConfig(dispersions=False, nav_truth=True, substeps=sub), 1)
        out[sub] = np.array(o["final"]["pos_err"])
    diffs = {s: float(np.linalg.norm(out[s] - out[16])) for s in (1, 2, 4, 8)}
    chosen = min(s for s in (1, 2, 4, 8) if diffs[s] < 1e-3) if any(d < 1e-3 for d in diffs.values()) else None
    return dict(diff_vs_16=diffs, tol=1e-3, chosen_substeps=chosen)


if __name__ == "__main__":
    rep = {}
    rep["V1"] = v1()
    rep["V2"], _ = v2()
    rep["V3"], d3 = v3()
    rep["V4"], d4 = v4()
    rep["V7_open"] = v7_open_loop()
    rep["V7_closed"] = v7_closed_loop()
    rep["pass"] = dict(
        V1=rep["V1"]["rel_err"] < rep["V1"]["tol"],
        V2=max(rep["V2"]["H_drift"], rep["V2"]["E_drift"]) < rep["V2"]["tol"],
        V3=rep["V3"]["max_rate_diff"] < 1e-6 and rep["V3"]["max_att_diff"] < 1e-6,
        V4=rep["V4"]["max_pos_diff"] < 1e-3 and rep["V4"]["max_att_diff"] < 1e-6,
        V7=3.5 <= rep["V7_open"]["order"] <= 4.5 and rep["V7_closed"]["chosen_substeps"] is not None)
    (OUT / "gate2_report.json").write_text(json.dumps(rep, indent=2, default=float))
    np.savez(OUT / "gate2_series.npz", t3=d3[0], w3=d3[1][:, 11:14], wb3=d3[2]["w"],
             t4=d4[0], r4=d4[1][:, 1:4], rb4=d4[2]["r"])
    print(json.dumps(rep, indent=2, default=float))
