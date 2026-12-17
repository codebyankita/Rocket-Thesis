"""Tests for the Chapter 2 physics code. Run: pytest -q"""
import numpy as np
import pytest

from sim.atmosphere import atmosphere
from sim.constants import G0, MU_EARTH, R_EARTH
from sim.point_mass_2d import burn, fly_two_stage
from sim.rocket import (c_from_isp, delta_v, earth_rotation_speed, hover_time,
                        isp_from_c, mass_ratio_for, payload_fraction_equal_stages,
                        reserve_propellant, stopping_distance, thrust, v_circular,
                        v_escape, vis_viva)
from sim.vehicles import Stage, falcon9_class


def test_isp_round_trip():
    assert isp_from_c(c_from_isp(311.0)) == pytest.approx(311.0)


def test_thrust_equation_matched_nozzle():
    # With p_e = p_a the pressure term vanishes: F = mdot v_e.
    assert thrust(300.0, 3000.0, 50e3, 50e3, 0.9) == pytest.approx(900e3)


def test_rocket_equation_inverse():
    c, dv = 3000.0, 5000.0
    assert delta_v(c, mass_ratio_for(dv, c), 1.0) == pytest.approx(dv)


def test_us76_reference_points():
    # Published US Standard Atmosphere 1976 values (geometric altitude).
    T, p, rho, a = atmosphere(0.0)
    assert (T, p, rho) == pytest.approx((288.15, 101325.0, 1.225), rel=1e-3)
    T, p, rho, a = atmosphere(11000.0)
    assert T == pytest.approx(216.77, abs=0.1) and p == pytest.approx(22700, rel=5e-3)
    _, p, _, _ = atmosphere(20000.0)
    assert p == pytest.approx(5529, rel=5e-3)


def test_orbital_speeds():
    r = R_EARTH + 200e3
    assert vis_viva(r, r) == pytest.approx(v_circular(r))
    assert v_escape(r) == pytest.approx(np.sqrt(2) * v_circular(r))
    assert earth_rotation_speed(0.0) == pytest.approx(465.1, abs=0.1)


def test_numerical_burn_matches_rocket_equation_in_vacuum_without_gravity():
    """The integrator must reproduce Tsiolkovsky exactly when gravity, drag and
    back-pressure are absent. We fly far above the atmosphere, horizontally, and
    subtract the gravity-loss integral, which the model tracks separately."""
    s = Stage("test", m_dry=1000.0, m_prop=9000.0, n_engines=1, thrust_sl_engine=np.nan,
              isp_sl=np.nan, isp_vac=300.0, thrust_vac_engine=100e3)
    y0 = np.array([100.0, 0.0, 2000e3, 0.0, 10000.0, 0, 0, 0, 0])
    r = burn(s, y0, 0.0, 9000.0 / s.mdot, lambda t, y: 0.0)
    f = r.final
    ideal = delta_v(s.c_vac, 10000.0, 1000.0)
    gained = f["v"] - 100.0
    assert gained + f["L_grav"] + f["L_drag"] + f["L_steer"] + f["L_press"] == pytest.approx(ideal, rel=1e-6)


def test_loss_bookkeeping_closes_for_two_stage_ascent():
    s1, s2 = falcon9_class()
    b1, b2 = fly_two_stage(s1, s2, 20000.0, 0.3, -5e-4,
                           kick=dict(t_kick=10, dt_kick=5, alpha_kick_deg=0.9))
    for b, st, m_above in ((b1, s1, s2.m_dry + s2.m_prop + 20000.0), (b2, s2, 20000.0)):
        f0, f = b.y[:, 0], b.final
        ideal = delta_v(st.c_vac, f0[4], f["m"])
        losses = f["L_grav"] + f["L_drag"] + f["L_steer"] + f["L_press"]
        assert (f["v"] - f0[0]) + losses == pytest.approx(ideal, abs=0.05)


def test_energy_conserved_on_unpowered_orbit():
    """With zero thrust above the atmosphere, specific orbital energy is constant."""
    s = Stage("coast", m_dry=1000.0, m_prop=1e-9, n_engines=1, thrust_sl_engine=np.nan,
              isp_sl=np.nan, isp_vac=300.0, thrust_vac_engine=1e-12)
    r0 = R_EARTH + 500e3
    y0 = np.array([v_circular(r0) * 1.05, np.radians(3.0), 500e3, 0.0, 1000.0, 0, 0, 0, 0])
    res = burn(s, y0, 0.0, 3000.0, lambda t, y: 0.0, max_step=20.0)
    E = res.y[0] ** 2 / 2 - MU_EARTH / (R_EARTH + res.y[2])
    assert np.ptp(E) / abs(E[0]) < 1e-6


def test_staging_two_beats_one():
    one = payload_fraction_equal_stages(9400.0, 3250.0, 0.08, 1)
    two = payload_fraction_equal_stages(9400.0, 3250.0, 0.08, 2)
    assert one == 0.0 and two > 0.0


def test_hover_and_stopping():
    # Hover time from Eq. (2.hovertime) agrees with direct integration.
    m0, mp, c = 25000.0, 2000.0, 2765.0
    t_closed = hover_time(m0, mp, c)
    m, t, dt = m0, 0.0, 1e-3
    while m > m0 - mp:
        m -= m * G0 / c * dt
        t += dt
    assert t == pytest.approx(t_closed, rel=1e-3)
    assert stopping_distance(100.0, 3 * G0) == pytest.approx(100.0**2 / (4 * G0))
    assert stopping_distance(100.0, G0) == np.inf


def test_reserve_formula():
    assert reserve_propellant(0.0, 3000.0, 20000.0) == pytest.approx(0.0)
    m = reserve_propellant(1000.0, 3000.0, 20000.0)
    assert delta_v(3000.0, 20000.0 + m, 20000.0) == pytest.approx(1000.0)
