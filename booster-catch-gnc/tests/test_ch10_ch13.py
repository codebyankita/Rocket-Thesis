"""Tests for Chapters 10 (6-DoF dynamics), 12 (optimization) and 13 (guidance)."""
import numpy as np
import pytest

from sim.constants import G0
from sim.quaternion import (from_axis_angle, multiply, conjugate, omega_matrix,
                            rotation_matrix, tilt_angle)
from sim.rigid_body import RigidRocket, simulate, gimbaled_thrust


# ---- quaternions -----------------------------------------------------------

def test_rotation_matrix_is_orthonormal_and_matches_product():
    q = from_axis_angle([1, 2, 3], 0.7)
    R = rotation_matrix(q)
    assert R @ R.T == pytest.approx(np.eye(3), abs=1e-12)
    assert np.linalg.det(R) == pytest.approx(1.0)
    v = np.array([0.3, -1.0, 2.0])
    rotated = multiply(multiply(q, np.concatenate(([0.0], v))), conjugate(q))[1:]
    assert rotated == pytest.approx(R @ v)


def test_rotation_about_z_by_90deg():
    q = from_axis_angle([0, 0, 1], np.pi / 2)
    assert rotation_matrix(q) @ np.array([1.0, 0, 0]) == pytest.approx([0, 1, 0], abs=1e-12)


def test_kinematics_constant_rate_gives_axis_angle():
    w = np.array([0.0, 0.0, 0.5])
    q = np.array([1.0, 0, 0, 0])
    dt = 1e-3
    for _ in range(2000):  # 2 s
        k1 = 0.5 * omega_matrix(w) @ q
        k2 = 0.5 * omega_matrix(w) @ (q + dt / 2 * k1)
        k3 = 0.5 * omega_matrix(w) @ (q + dt / 2 * k2)
        k4 = 0.5 * omega_matrix(w) @ (q + dt * k3)
        q = q + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    assert q == pytest.approx(from_axis_angle([0, 0, 1], 1.0), abs=1e-9)


def test_tilt_angle():
    assert np.degrees(tilt_angle(from_axis_angle([0, 0, 1], np.radians(30)))) == pytest.approx(30.0)


# ---- rigid body ------------------------------------------------------------

def test_torque_free_conserves_energy_and_angular_momentum():
    J = np.diag([1.0, 2.0, 3.0])
    rocket = RigidRocket(J=J, isp=300.0, engine_pos=[[0, 0, 0]], g_I=np.zeros(3))
    x0 = np.concatenate(([1.0], np.zeros(6), [1, 0, 0, 0], [0.05, 1.0, 0.02]))
    t, X = simulate(rocket, x0, lambda t, x: np.zeros((1, 3)), 30.0, 0.002)
    E = np.array([0.5 * w @ J @ w for w in X[:, 11:14]])
    H_I = np.array([rotation_matrix(x[7:11]) @ (J @ x[11:14]) for x in X])
    assert np.ptp(E) / E[0] < 1e-8
    assert np.max(np.linalg.norm(H_I - H_I[0], axis=1)) / np.linalg.norm(H_I[0]) < 1e-7


def test_vertical_burn_matches_rocket_equation():
    """Thrust along body X with the body upright: speed gained must equal
    c ln(m0/mf) - g t (Chapter 2), to integration accuracy."""
    rocket = RigidRocket(J=np.eye(3) * 1e5, isp=300.0, engine_pos=[[-10.0, 0, 0]])
    x0 = np.concatenate(([20000.0], np.zeros(6), [1, 0, 0, 0], np.zeros(3)))
    T = 4e5
    t, X = simulate(rocket, x0, lambda t, x: np.array([[T, 0, 0]]), 20.0, 0.01)
    c = 300.0 * G0
    expected = c * np.log(X[0, 0] / X[-1, 0]) - G0 * 20.0
    assert X[-1, 4] == pytest.approx(expected, rel=1e-8)
    assert np.allclose(X[:, 11:14], 0.0)


def test_gimbal_torque_sign_and_size():
    """Engine behind the CoM (x = -l), gimbal pitched by +delta: the thrust's
    +z component at x = -l produces a torque about +y of magnitude T l sin(delta)."""
    l, T, d = 20.0, 1e5, np.radians(3.0)
    rocket = RigidRocket(J=np.diag([1e5, 1e6, 1e6]), isp=300.0, engine_pos=[[-l, 0, 0]], g_I=np.zeros(3))
    x = np.concatenate(([1e4], np.zeros(6), [1, 0, 0, 0], np.zeros(3)))
    xdot = rocket.derivatives(x, gimbaled_thrust(T, d, 0.0)[None, :])
    assert xdot[12] == pytest.approx(T * l * np.sin(d) / 1e6)


# ---- guidance -------------------------------------------------------------

def test_lcvx_relaxation_is_lossless():
    from guidance.lcvx import PDGProblem, solve_fixed_tf
    sol = solve_fixed_tf(PDGProblem(N=40), 45.0)
    assert sol is not None
    sig = sol["sigma"]
    assert sol["gap"] / sig.max() < 1e-3          # |u| = sigma at the optimum
    assert sol["Tmag"].max() <= PDGProblem().rho2 * 1.001


def test_scvx_short_run_is_dynamically_feasible():
    from guidance.scvx import LandingProblem, SCvxSolver, integrate_nonlinear
    p = LandingProblem(K=20, max_iter=8)
    s = SCvxSolver(p)
    r = s.solve(3.0)
    Xn = integrate_nonlinear(s.model, r["X"][:, 0], r["U"], r["tf"])
    assert np.max(np.abs(Xn - r["X"])) < 1e-3
    assert 2.5 < r["tf"] < 4.5


def test_gate1b_malyuta_lcvx_matches_maximum_principle():
    """Gate 1b: Malyuta et al. (2021) Problem 35, case (a). The relaxation is
    lossless at t_f = 10 and matches the analytic cost; past the optimal final
    time it becomes lossy and its cost collapses to t_f (sigma = 1 everywhere)."""
    from thesis.ch13.figures.gate1b_malyuta import analytic, lcvx
    L = lcvx(0.1, 47.0, 10.0)
    A = analytic(0.1, 47.0, 10.0)
    assert L["gap"] < 1e-4
    assert L["cost"] == pytest.approx(A["cost"], rel=5e-3)
    late = lcvx(0.1, 47.0, 14.5)
    assert late["cost"] == pytest.approx(14.5, rel=1e-6)
    assert late["gap"] > 0.5
