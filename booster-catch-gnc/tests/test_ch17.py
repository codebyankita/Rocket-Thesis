"""Tests for Chapter 17 (catch envelope from geometry)."""
import cvxpy as cp
import numpy as np
from scipy.spatial.transform import Rotation as Rot

from capture.envelope import (CONSTRAINTS, G, Geometry, LegLanding, caught, convex_constraints,
                              convex_ok_np)


def _nominal(g, v_down=0.2):
    h = 0.5 * (g.h_start_min(v_down) + g.h_start_max(v_down))
    p = np.array([[0.0, 0.0, h - g.l_pin]])
    v = np.array([[0.0, 0.0, -v_down]])
    return p, v, np.eye(3)[None], np.zeros((1, 3))


def test_limits_formulas():
    g = Geometry()
    assert np.isclose(g.v_impact, np.sqrt(2 * g.stroke * G * (g.n_load - 1)))
    assert np.isclose(g.X_rail, (g.rail_L - g.pin_w) / 2)
    assert np.isclose(g.Y_gap, (g.gap - g.D) / 2 - g.c_y)
    # descent-speed limit: window [h_min, h_max] just closes
    assert np.isclose(g.h_start_min(g.v_down), g.h_start_max(g.v_down), atol=1e-6)


def test_nominal_is_caught_and_each_limit_bites():
    g = Geometry()
    p, v, R, w = _nominal(g)
    ok, _ = caught(g, p, v, R, w)
    assert ok[0]
    cases = {
        "rail_x": dict(p=p + [[g.X_rail + 0.1, 0, 0]]),
        "gap_y": dict(p=p + [[0, g.Y_gap + 0.1, 0]]),
        "above_rail": dict(v=v + [[0, 0, -1.0]]),
        "roll": dict(R=Rot.from_rotvec([[0, 0, 1.2 * g.roll_max]]).as_matrix()),
    }
    # lean the top away from the tower while the pins stay on target: the skirt swings in
    Rt = Rot.from_rotvec([[0, 1.2 * g.tilt_tower, 0]]).as_matrix()
    s_nom = p + g.l_pin * np.array([[0, 0, 1.0]])
    cases["skirt_tower"] = dict(R=Rt, p=s_nom - g.l_pin * Rt[:, :, 2])
    for name, kw in cases.items():
        args = dict(p=p, v=v, R=R, w=w) | kw
        _, m = caught(g, **args)
        assert m[name][0] < 0, name


def test_attitude_moves_the_pins():
    """1 degree of tilt moves the pin point by l_pin * 1 deg (about 0.7 m): a CoM-only
    envelope cannot see this."""
    g = Geometry()
    p, v, _, w = _nominal(g)
    R = Rot.from_rotvec([[0, np.radians(1.0), 0]]).as_matrix()
    s = p + g.l_pin * R[:, :, 2]
    assert abs(s[0, 0] - g.l_pin * np.sin(np.radians(1.0))) < 1e-9
    assert 0.6 < s[0, 0] < 0.8


def _samples(g, n, seed):
    rng = np.random.default_rng(seed)
    L = g.limits()
    p = np.c_[rng.uniform(-1, 1, n) * L["x"], rng.uniform(-1, 1, n) * L["y"], rng.uniform(0, g.band, n) - g.l_pin]
    v = np.c_[rng.uniform(-1, 1, n) * L["v_x"], rng.uniform(-1, 1, n) * L["v_y"], -rng.uniform(0, L["v_down"], n)]
    ang = np.radians(np.c_[rng.uniform(-1, 1, (n, 2)) * L["tilt"], rng.uniform(-1, 1, n) * L["roll"]])
    w = np.radians(np.c_[rng.uniform(-1, 1, (n, 2)) * L["rate_xy"], rng.uniform(-1, 1, n) * L["rate_z"]])
    return p, v, ang, w


def test_numpy_copy_matches_cvxpy():
    g = Geometry()
    p, v, ang, w = _samples(g, 300, 3)
    # bias towards feasible states so both outcomes occur
    p[:, :2] *= 0.3; v[:, :2] *= 0.3; ang *= 0.3; w *= 0.3
    ok_np = convex_ok_np(g, p, v, ang[:, :2], ang[:, 2], w)
    ok_cp = np.array([all(c.value() for c in convex_constraints(
        g, cp.Constant(p[i]), cp.Constant(v[i]), cp.Constant(ang[i, :2]), cp.Constant(ang[i, 2]),
        cp.Constant(w[i]))) for i in range(len(p))])
    assert ok_np.any() and (~ok_np).any()
    assert np.array_equal(ok_np, ok_cp)


def test_convex_set_is_inside_exact_set():
    for g, seed in ((Geometry(), 21), (Geometry().with_(t_c=1.5, l_pin=30.0, e_stab=0.3), 22)):
        p, v, ang, w = _samples(g, 50_000, seed)
        ok_e, _ = caught(g, p, v, Rot.from_rotvec(ang).as_matrix(), w)
        ok_c = convex_ok_np(g, p, v, ang[:, :2], ang[:, 2], w)
        assert ok_c.sum() > 0.5 * ok_e.sum() > 0
        assert not np.any(ok_c & ~ok_e)


def test_convex_constraints_are_dcp_and_solvable():
    """Largest descent speed the convex set allows with no other errors."""
    g = Geometry()
    p, v, th, phi, w = cp.Variable(3), cp.Variable(3), cp.Variable(2), cp.Variable(), cp.Variable(3)
    C = convex_constraints(g, p, v, th, phi, w)
    C += [v[:2] == 0, th == 0, phi == 0, w == 0, p[:2] == 0]
    prob = cp.Problem(cp.Maximize(-v[2]), C)
    assert prob.is_dcp()
    prob.solve(solver=cp.ECOS)
    assert prob.status == "optimal"
    assert 0.9 * g.v_down < -v.value[2] <= g.v_down + 1e-6


def test_leg_landing_is_much_looser():
    g, leg = Geometry().limits(), LegLanding().limits()
    assert leg["x"] > 10 * g["x"] and leg["tilt"] > 4 * g["tilt"] and leg["v_down"] > 4 * g["v_down"]
