"""Tests for Chapter 14 (control and actuation)."""
import numpy as np
import pytest

from control.allocation import W_ATT, allocate_pinv_clip, allocate_qp, effectiveness, inner13
from control.attitude import Actuator, LoopSim, loop_margins, pid_gains
from control.vehicle import Booster

B = Booster()


def test_pid_pole_placement():
    b, wn, z, wi = 0.57, 1.5, 0.7, 0.3
    kp, kd, ki = pid_gains(b, wn, z, wi=wi)
    roots = np.roots([1, b * kd, b * kp, b * ki])
    expect = np.r_[np.roots([1, 2 * z * wn, wn**2]), -wi]
    assert np.sort_complex(roots) == pytest.approx(np.sort_complex(expect), abs=1e-9)


def test_margins_of_a_known_loop():
    # P = 1/s^2, C = kp + kd s, no actuator lag or delay: PM = atan(kd wc / kp) at |L| = 1
    b, kp, kd = 1.0, 1.0, 1.0
    gm, pm, wc, _ = loop_margins(b, kp, kd, 0.0, 1e-9, 0.0)
    wc_exact = np.sqrt((1 + np.sqrt(5)) / 2)
    assert wc == pytest.approx(wc_exact, rel=1e-3)
    assert pm == pytest.approx(np.degrees(np.arctan(wc_exact)), abs=0.2)


def test_actuator_respects_limits():
    a = Actuator(tau=0.05, pos_max=0.2, rate_max=0.5)
    xs = [a.step(1.0, 0.001) for _ in range(2000)]
    assert max(xs) <= 0.2 + 1e-12
    assert np.max(np.diff(xs)) <= 0.5 * 0.001 + 1e-12


def test_anti_windup_removes_overshoot():
    b = B.control_gain()
    g = pid_gains(b, 1.5, 0.7, wi=0.3)
    run = lambda aw: LoopSim(b, *g, Actuator(B.act_tau, B.gimbal_max, np.radians(30)), B.delay,
                             anti_windup=aw, kaw=2.0).run(lambda t: np.radians(20) if t > 1 else 0.0, 15)
    os_no = np.degrees(run(False)[:, 1].max()) - 20
    os_aw = np.degrees(run(True)[:, 1].max()) - 20
    assert os_aw < 2.0 < os_no


def test_allocation_meets_feasible_demand_exactly():
    T, tan = B.T_engine, np.tan(B.gimbal_max)
    Bm = effectiveness(inner13(), B.l_gimbal)
    d = np.array([13 * 0.6 * T, 0, 0, 1e6, 20e6, -5e6])
    for f in (allocate_qp, allocate_pinv_clip):
        x = f(Bm, d, 0.4 * T, T, tan, np.ones(13), W=W_ATT)
        err = (Bm @ x - d)[[0, 3, 4, 5]]
        assert np.abs(err).max() < 0.01 * np.abs(d).max()
        u = x[:13]
        assert u.min() >= 0.4 * T * (1 - 1e-6) and u.max() <= T * (1 + 1e-6)
