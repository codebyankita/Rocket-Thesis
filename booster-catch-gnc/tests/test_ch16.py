"""Tests for Chapter 16 (simulator)."""
import numpy as np
import pytest

from control.lateral import lateral_margins
from nav.eskf_gnss_bias import ESKF
from nav.imu import HG1700
from simulator.config import SimConfig
from simulator.flight import run_flight


def test_rocket_equation_v1():
    from thesis.ch16.figures.gate2 import v1
    r = v1()
    assert r["rel_err"] < r["tol"]


def test_torque_free_conservation_v2():
    from thesis.ch16.figures.gate2 import v2
    r, _ = v2(dt=0.005, T=10.0)
    assert max(r["H_drift"], r["E_drift"]) < 1e-8


def test_basilisk_cross_check_v3():
    pytest.importorskip("Basilisk")
    from thesis.ch16.figures.gate2 import v3
    r, _ = v3(dt=0.005, T=5.0)
    assert r["max_rate_diff"] < 1e-6 and r["max_att_diff"] < 1e-6


def test_lateral_design_has_margin():
    for b in (0.5, 0.82, 1.3):
        pm, gm, _ = lateral_margins(1.0, 0.1, 0.0, b=b, zeta_p=0.7, wi_frac=0.15)
        assert pm >= 30 and gm >= 6


def test_lateral_loop_too_fast_is_unstable():
    pm, _, _ = lateral_margins(1.0, 0.3, 0.0, b=0.82, zeta_p=0.7, wi_frac=0.15)
    assert pm < 0


def test_eskf_bias_states_shape():
    f = ESKF(HG1700, np.zeros(3), np.zeros(3), np.array([1.0, 0, 0, 0]), gnss_bias=(0.02, 30.0))
    assert f.P.shape == (18, 18)
    f.propagate(np.array([9.80665, 0, 0]), np.zeros(3), 0.01)
    assert np.all(np.isfinite(f.P))


def test_closed_loop_calm_reaches_catch_point():
    """No wind, no aerodynamics, no dispersions: the tracker stops near the catch point.
    It still misses by a few metres sideways (tail-wag side force of the gimbal, Section 16.2)."""
    cfg = SimConfig(dispersions=False, nav_truth=True, cd_axial=0.0, cd_side=0.0,
                    wind_steady=(0.0, 0.0, 0.0), substeps=2)
    f = run_flight(cfg, 1)["final"]
    assert f["hor_err"] < 5.0 and abs(f["vert_err"]) < 0.5 and f["speed"] < 1.0


def test_simulator_is_deterministic():
    cfg = SimConfig(T=3.0, substeps=1)
    a = run_flight(cfg, 5)["final"]["pos_err"]
    b = run_flight(cfg, 5)["final"]["pos_err"]
    assert a == b


def test_nasa_checkcase_v6():
    from thesis.ch16.figures.v6_nasa import v6, TOL
    rep, _ = v6()
    assert rep["pass"] and rep["worst"] < TOL
    assert rep["ours"]["0.01"]["sim_01"] < 1e-9
