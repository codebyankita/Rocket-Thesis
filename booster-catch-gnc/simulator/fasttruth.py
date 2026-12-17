"""Compiled truth model for the Monte Carlo campaign (Chapters 18 and 19).

Same equations as sim/rigid_body.RigidRocket with the aerodynamics of simulator/flight.make_aero,
the actuators of control/attitude.Actuator and the gust model of simulator/flight.Wind, compiled
with Numba. One call advances the truth over one control step (n_sub RK4 substeps), with the
actuator commands held, exactly as simulator/flight.run_flight does.

tests/test_ch18.py checks this module against the validated Python code (gate 2) to rounding
level, so the gate-2 validation carries over.

State x (14) = [m, r (Up, East, North), v, q_{B/I} (scalar first), omega_B].
"""
from __future__ import annotations

import numpy as np
from numba import njit

from sim.atmosphere import R_AIR
from sim.constants import G0, P_SL, R_EARTH

T_SL = 288.15
LAPSE0 = -0.0065
EXP0 = -G0 / (LAPSE0 * R_AIR)


@njit(cache=True)
def rho_air(z):
    """US76 density in the first layer (0 to 11 km geopotential), as sim/atmosphere.py."""
    if z < 0.0:
        z = 0.0
    h = R_EARTH * z / (R_EARTH + z)
    T = T_SL + LAPSE0 * h
    p = P_SL * (T / T_SL) ** EXP0
    return p / (R_AIR * T)


@njit(cache=True)
def rotmat(q):
    q0, q1, q2, q3 = q[0], q[1], q[2], q[3]
    C = np.empty((3, 3))
    C[0, 0] = 1 - 2 * (q2 * q2 + q3 * q3); C[0, 1] = 2 * (q1 * q2 - q0 * q3); C[0, 2] = 2 * (q1 * q3 + q0 * q2)
    C[1, 0] = 2 * (q1 * q2 + q0 * q3); C[1, 1] = 1 - 2 * (q1 * q1 + q3 * q3); C[1, 2] = 2 * (q2 * q3 - q0 * q1)
    C[2, 0] = 2 * (q1 * q3 - q0 * q2); C[2, 1] = 2 * (q2 * q3 + q0 * q1); C[2, 2] = 1 - 2 * (q1 * q1 + q2 * q2)
    return C


@njit(cache=True)
def cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


@njit(cache=True)
def aero(x, wind, ap):
    """ap = [cd_axial, cd_side, x_cp, A_ax, A_plan, h_catch]. Returns (F_B, M_B)."""
    F = np.zeros(3)
    M = np.zeros(3)
    rho = rho_air(x[1] + ap[5])
    C = rotmat(x[7:11])
    vrel = x[4:7] - wind
    vr = C.T @ vrel
    V = np.sqrt(vr[0] ** 2 + vr[1] ** 2 + vr[2] ** 2)
    if V < 1e-6:
        return F, M
    qd = 0.5 * rho * V * V
    cos_a = abs(vr[0]) / V
    sin_a = np.sqrt(max(0.0, 1 - cos_a * cos_a))
    F[0] = -np.sign(vr[0]) * qd * ap[0] * ap[3] * cos_a * cos_a
    nl = np.sqrt(vr[1] ** 2 + vr[2] ** 2)
    if nl > 1e-9:
        cn = 2 * sin_a * cos_a + ap[1] * (ap[4] / ap[3]) * sin_a * sin_a
        F[1] = -qd * ap[3] * cn * vr[1] / nl
        F[2] = -qd * ap[3] * cn * vr[2] / nl
    rcp = np.array([ap[2], 0.0, 0.0])
    M = cross(rcp, F)
    return F, M


@njit(cache=True)
def deriv(x, TB, eng, J, Jinv, isp, wind, ap):
    m = x[0]
    F = TB[0] + TB[1] + TB[2]
    Mo = cross(eng[0], TB[0]) + cross(eng[1], TB[1]) + cross(eng[2], TB[2])
    Fa, Ma = aero(x, wind, ap)
    F = F + Fa
    Mo = Mo + Ma
    tn = 0.0
    for i in range(3):
        tn += np.sqrt(TB[i, 0] ** 2 + TB[i, 1] ** 2 + TB[i, 2] ** 2)
    dx = np.empty(14)
    dx[0] = -tn / (isp * G0)
    dx[1:4] = x[4:7]
    C = rotmat(x[7:11])
    a = C @ F / m
    dx[4] = a[0] - G0
    dx[5] = a[1]
    dx[6] = a[2]
    q = x[7:11]
    w = x[11:14]
    dx[7] = 0.5 * (-w[0] * q[1] - w[1] * q[2] - w[2] * q[3])
    dx[8] = 0.5 * (w[0] * q[0] + w[2] * q[2] - w[1] * q[3])
    dx[9] = 0.5 * (w[1] * q[0] - w[2] * q[1] + w[0] * q[3])
    dx[10] = 0.5 * (w[2] * q[0] + w[1] * q[1] - w[0] * q[2])
    Jw = J @ w
    dx[11:14] = Jinv @ (Mo - cross(w, Jw))
    return dx


@njit(cache=True)
def act_step(xa, cmd, tau, pmax, rmax, h):
    """control/attitude.Actuator.step."""
    c = min(max(cmd, -pmax), pmax)
    rate = (c - xa) / tau
    rate = min(max(rate, -rmax), rmax)
    return min(max(xa + rate * h, -pmax), pmax)


@njit(cache=True)
def gimbaled(T, pitch, yaw):
    v0 = np.cos(pitch) * np.cos(yaw)
    v1 = np.sin(yaw)
    v2 = np.sin(pitch) * np.cos(yaw)
    n = np.sqrt(v0 * v0 + v1 * v1 + v2 * v2)
    return np.array([T * v0 / n, T * v1 / n, T * v2 / n])


@njit(cache=True)
def control_step(x, act, thr_cmd, gim_cmd, eng, J, Jinv, isp, T_eng, thr_scale, thr_min,
                 tau_t, tau_g, gmax, grate, wind_steady, gust, gust_noise, gust_phi, gust_sig, ap,
                 n_sub, dt):
    """Advance truth over one control step.
    act: (9,) actuator states [thr0..2, pitch0, yaw0, pitch1, yaw1, pitch2, yaw2] (updated in place)
    gust: (3,) gust state (updated in place); gust_noise: (n_sub, 3) standard normals.
    Returns (x_new, TB at the end)."""
    h = dt / n_sub
    TB = np.zeros((3, 3))
    for s in range(n_sub):
        for i in range(3):
            c = min(max(thr_cmd[i], thr_min), 1.0)
            act[i] = act_step(act[i], c, tau_t, 1.0, 10.0, h)
            act[3 + 2 * i] = act_step(act[3 + 2 * i], gim_cmd[i, 0], tau_g, gmax, grate, h)
            act[4 + 2 * i] = act_step(act[4 + 2 * i], gim_cmd[i, 1], tau_g, gmax, grate, h)
            TB[i] = gimbaled(act[i] * T_eng * thr_scale[i], act[3 + 2 * i], act[4 + 2 * i])
        for j in range(3):
            sc = 0.3 if j == 0 else 1.0
            gust[j] = gust_phi * gust[j] + np.sqrt(1 - gust_phi * gust_phi) * gust_noise[s, j] * gust_sig * sc
        wind = wind_steady + gust
        k1 = deriv(x, TB, eng, J, Jinv, isp, wind, ap)
        k2 = deriv(x + 0.5 * h * k1, TB, eng, J, Jinv, isp, wind, ap)
        k3 = deriv(x + 0.5 * h * k2, TB, eng, J, Jinv, isp, wind, ap)
        k4 = deriv(x + h * k3, TB, eng, J, Jinv, isp, wind, ap)
        x = x + h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
        nq = np.sqrt(x[7] ** 2 + x[8] ** 2 + x[9] ** 2 + x[10] ** 2)
        x[7:11] = x[7:11] / nq
    return x, TB


@njit(cache=True)
def aero_force(x, wind, ap):
    return aero(x, wind, ap)
