"""Tests for Chapter 11 (navigation and state estimation)."""
import numpy as np
import pytest

from nav.drift import drift_mc, drift_sigma
from nav.imu import HG1700, IMUSpec, allan_deviation
from nav.ins_gnss import NavConfig, Trajectory, gnss_rtk, qexp, qlog, run
from nav.kalman import Burn1D, nees, run_1d


def test_allan_recovers_angle_random_walk():
    spec = IMUSpec("white", 0, 0.125, 0, 0, 0.02, 0)
    rng = np.random.default_rng(0)
    dt = 1 / spec.rate
    x = spec.ng / np.sqrt(dt) * rng.normal(size=200_000)
    t, s = allan_deviation(x, spec.rate, np.array([1.0, 10.0]))
    arw = np.degrees(s[0]) * 60                       # deg/sqrt(h)
    assert arw == pytest.approx(0.125, rel=0.1)
    assert s[1] / s[0] == pytest.approx(10**-0.5, rel=0.1)   # slope -1/2


def test_drift_formula_matches_monte_carlo():
    T = 30.0
    t, P = drift_mc(HG1700, T, 4000, np.random.default_rng(1))
    assert P[-1].std() == pytest.approx(drift_sigma(HG1700, np.array([T]))["total"][0], rel=0.05)


def test_quaternion_exp_log_round_trip():
    phi = np.array([0.3, -0.2, 0.1])
    assert qlog(qexp(phi)) == pytest.approx(phi, abs=1e-12)


def test_kalman_1d_is_consistent():
    cfg = Burn1D()
    M = 40
    E = np.array([nees(run_1d(cfg, np.random.default_rng(m))) for m in range(M)])
    # time-averaged NEES of a consistent 2-state filter is 2; samples in time are
    # correlated, so we test the overall mean with a tolerance, not a fraction.
    assert 1.8 < E.mean() < 2.5


def test_eskf_noise_free_tracks_truth_exactly():
    tr = Trajectory(T=5.0).sample()
    off = dict(init=False, acc_bias=False, gyro_bias=False, acc_noise=False, gyro_noise=False, gnss_noise=False)
    r = run(NavConfig(HG1700, gnss_rtk(), 0.03, on=off), tr, np.random.default_rng(0))
    assert np.abs(r["err"]).max() < 1e-9


def test_eskf_rtk_errors_inside_three_sigma():
    tr = Trajectory(T=10.0).sample()
    inside = []
    for s in range(8):
        r = run(NavConfig(HG1700, gnss_rtk(), 0.03), tr, np.random.default_rng(s))
        inside.append(np.abs(r["err"][-1, :6]) < 3 * r["sig"][-1, :6])
    assert np.mean(inside) > 0.9
