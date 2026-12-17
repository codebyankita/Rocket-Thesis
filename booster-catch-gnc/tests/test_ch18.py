"""Tests for Chapter 18 (guidance laws and the campaign simulator)."""
import warnings

import numpy as np
import pytest

from capture.envelope import Geometry
from control.attitude import Actuator
from nav.ins_gnss import attitude_from_thrust
from sim.rigid_body import RigidRocket, cylinder_inertia, gimbaled_thrust, rk4_step
from simulator import fasttruth as ft
from simulator.campaign import (G_I, CampaignConfig, Dispersions, Est, draw_world, envelope_margins,
                                run_catch, to_tower)
from simulator.config import SimConfig
from simulator.flight import make_aero


def test_compiled_truth_matches_validated_python_truth():
    """simulator/fasttruth.py against sim/rigid_body + flight.make_aero + Actuator (gate-2 code)."""
    cfg = SimConfig()
    rng = np.random.default_rng(3)
    ang = np.radians([90.0, 210.0, 330.0])
    eng = np.c_[np.full(3, -cfg.l_gimbal), cfg.r_center * np.cos(ang), cfg.r_center * np.sin(ang)]
    J = cylinder_inertia(cfg.m0, 4.5, 71.0)
    wind_now = [np.array([0, 5.0, 0])]
    rocket = RigidRocket(J=J, isp=350.0, engine_pos=eng, aero=make_aero(cfg, wind_now))
    x = np.r_[cfg.m0, 1200, 150, 0, -110, -5, 0, attitude_from_thrust(np.array([1.0, 0.05, 0.02])), 0.01, 0.02, -0.01]
    xf = x.copy()
    scale = np.array([1.01, 0.99, 1.0])
    thr = [Actuator(cfg.throttle_tau, 1.0, 10.0, x=0.6) for _ in range(3)]
    gimb = [[Actuator(cfg.gimbal_tau, cfg.gimbal_max, cfg.gimbal_rate) for _ in range(2)] for _ in range(3)]
    gust = np.array([0.2, -0.5, 0.3]); gpy = gust.copy()
    phi = np.exp(-(cfg.dt / cfg.substeps) / cfg.gust_tau)
    act = np.r_[0.6, 0.6, 0.6, np.zeros(6)]
    ap = np.array([cfg.cd_axial, cfg.cd_side, cfg.x_cp, np.pi * 4.5**2, 71 * 9.0, cfg.h_catch])
    TB = np.zeros((3, 3)); h = cfg.dt / cfg.substeps
    for k in range(150):
        tc = 0.5 + 0.3 * np.sin(0.3 * k * cfg.dt) + np.array([0, 0.05, -0.05])
        gc = np.radians(3) * np.c_[np.sin(0.5 * k * cfg.dt + np.arange(3)), np.cos(0.4 * k * cfg.dt + np.arange(3))]
        noise = rng.normal(size=(cfg.substeps, 3))
        for s in range(cfg.substeps):
            for i in range(3):
                ti = thr[i].step(float(np.clip(tc[i], cfg.throttle_min, 1.0)), h)
                TB[i] = gimbaled_thrust(ti * cfg.T_engine * scale[i], gimb[i][0].step(gc[i, 0], h), gimb[i][1].step(gc[i, 1], h))
            gpy = phi * gpy + np.sqrt(1 - phi**2) * noise[s] * cfg.gust_sigma * np.array([0.3, 1, 1])
            wind_now[0] = np.array([0, 5.0, 0]) + gpy
            x = rk4_step(lambda xx: rocket.derivatives(xx, TB), x, h)
        xf, _ = ft.control_step(xf, act, tc, gc, eng, J, np.linalg.inv(J), 350.0, cfg.T_engine, scale,
                                cfg.throttle_min, cfg.throttle_tau, cfg.gimbal_tau, cfg.gimbal_max, cfg.gimbal_rate,
                                np.array([0, 5.0, 0]), gust, noise, phi, cfg.gust_sigma, ap, cfg.substeps, cfg.dt)
    assert np.max(np.abs(x - xf)) < 1e-9


def test_world_draws_are_reproducible_and_seed_dependent():
    cfg, d = SimConfig(), Dispersions()
    a = draw_world(cfg, d, np.random.default_rng([5, 0]))
    b = draw_world(cfg, d, np.random.default_rng([5, 0]))
    c = draw_world(cfg, d, np.random.default_rng([6, 0]))
    assert np.array_equal(a.p0, b.p0) and np.array_equal(a.wind, b.wind)
    assert not np.array_equal(a.p0, c.p0)
    speeds = [np.linalg.norm(draw_world(cfg, d, np.random.default_rng([s, 0])).wind) for s in range(400)]
    assert 0 <= min(speeds) and max(speeds) <= 10.0 and 4.0 < np.mean(speeds) < 6.0


def test_common_random_numbers_same_world_for_every_guidance():
    """Different guidance laws see the same wind and the same initial state for a seed."""
    from guidance.catch_classical import ClassicalGuidance, ClassicalParams
    cc = CampaignConfig(sim=SimConfig(T=3.0), window=(-0.5, 0.0))
    r1 = run_catch(cc, ClassicalGuidance(ClassicalParams(T_arr=2.5, freeze=1.0)), 300050, log_every=1)
    r2 = run_catch(cc, ClassicalGuidance(ClassicalParams(T_arr=2.5, freeze=1.0, h_aim=5.0)), 300050, log_every=1)
    assert r1["wind"] == r2["wind"]
    # the first three control steps use the same (delayed, initial) actuator commands
    assert np.allclose(r1["log"]["p"][:3], r2["log"]["p"][:3], atol=0, rtol=0)


def test_tower_mapping_and_envelope_at_target():
    g = Geometry()
    q = np.array([1.0, 0, 0, 0])
    pt, vt, R, wt = to_tower(np.array([1.5, 0.2, -0.3]), np.array([-0.2, 0.1, 0.0]), q, np.zeros(3), g)
    assert np.allclose(R, np.eye(3)) and np.allclose(pt, [0.2, -0.3, 1.5 - g.l_pin]) and np.allclose(vt, [0.1, 0.0, -0.2])
    m = envelope_margins(np.array([1.5, 0, 0]), np.array([-0.2, 0, 0]), q, np.zeros(3), g)
    assert min(m.values()) > 0.05
    m2 = envelope_margins(np.array([1.5, 2.0, 0]), np.array([-0.2, 0, 0]), q, np.zeros(3), g)   # 2 m East
    assert m2["rail_x"] < 0


def _ctx_est():
    cfg = SimConfig()
    W = draw_world(cfg, Dispersions(), np.random.default_rng([300001, 0]))
    J = cylinder_inertia(cfg.m0, 4.5, 71.0)
    ctx = dict(cfg=cfg, geom=Geometry(), T=cfg.T, T_engine=cfg.T_engine, isp=cfg.isp, J=J, l_gimbal=cfg.l_gimbal,
               n_eng=3, thr_min=cfg.throttle_min, gimbal_max=cfg.gimbal_max)
    return cfg, W, J, ctx, Est(0.0, W.p0, W.v0, W.q0, W.w0, W.m0, np.zeros(3))


def test_box_mpc_plan_meets_box_and_dynamics():
    from guidance.catch_mpc3 import BoxMPC, MPC3Params
    cfg, W, J, ctx, est = _ctx_est()
    g = BoxMPC(MPC3Params())
    g.start(ctx, est)
    assert g.n_fail == 0
    P = g.plan
    # double-integrator consistency of the stored plan
    dt = P["dt"]
    p_next = P["p"][:-1] + P["v"][:-1] * dt + 0.5 * P["a"] * dt**2
    assert np.allclose(p_next, P["p"][1:], atol=1e-4)
    geom = Geometry()
    assert abs(P["p"][-1, 1]) <= geom.X_rail + 1e-3 and abs(P["p"][-1, 2]) <= geom.Y_gap + 1e-3


def test_scvx_plan_is_dynamically_feasible_and_in_envelope():
    from capture.envelope import convex_ok_np
    from guidance.catch_scvx6 import SCvx6, SCvxParams, f_batch
    warnings.filterwarnings("ignore")
    cfg, W, J, ctx, est = _ctx_est()
    g = SCvx6(SCvxParams())
    g.start(ctx, est)
    assert g.n_fail == 0 and g.nu_last < 1e-6
    P = g.plan
    x = np.r_[W.m0, W.p0, W.v0, W.q0, W.w0][None]
    args = (J, np.linalg.inv(J), cfg.l_gimbal, cfg.isp, G_I)
    for k in range(len(P["t"]) - 1):
        for _ in range(50):
            h = P["dt"] / 50
            u = P["U"][k][None]
            k1 = f_batch(x, u, *args); k2 = f_batch(x + 0.5 * h * k1, u, *args)
            k3 = f_batch(x + 0.5 * h * k2, u, *args); k4 = f_batch(x + h * k3, u, *args)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    assert np.linalg.norm(x[0, 1:4] - P["X"][-1, 1:4]) < 0.05
    xf = P["X"][-1]
    geom = Geometry()
    ok = convex_ok_np(geom, np.array([[xf[2], xf[3], xf[1] - geom.l_pin]]), np.array([[xf[5], xf[6], xf[4]]]),
                      np.array([[2 * xf[9], 2 * xf[10]]]), np.array([2 * xf[8]]), np.array([[xf[12], xf[13], xf[11]]]))
    assert ok[0]
