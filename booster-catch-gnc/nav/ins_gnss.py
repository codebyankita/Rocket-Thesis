"""Loosely coupled IMU + GNSS (+ radar altimeter) error-state Kalman filter
(Chapter 11, Section 11.4).

Frame: flat, non-rotating Up-East-North landing frame with origin at the catch
point, as in Chapter 10 (e1 points up). Attitude q = q_{B/I}, scalar first,
Hamilton; body x axis along the vehicle's long axis.

Nominal state (17 numbers): p, v, q, b_a, b_g.
Error state (15 numbers): dp, dv, dtheta (local, q = q_hat (x) dq), db_a, db_g.
Error-state equations follow Sola (2017), Section 5.3.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from nav.imu import IMUErrors, IMUSpec
from sim.quaternion import multiply, rotation_matrix, skew

G_I = np.array([-9.80665, 0.0, 0.0])


def qexp(phi: np.ndarray) -> np.ndarray:
    a = np.linalg.norm(phi)
    if a < 1e-12:
        q = np.concatenate(([1.0], 0.5 * phi))
        return q / np.linalg.norm(q)
    return np.concatenate(([np.cos(a / 2)], np.sin(a / 2) * phi / a))


def qlog(q: np.ndarray) -> np.ndarray:
    q = q if q[0] >= 0 else -q
    v = np.linalg.norm(q[1:])
    if v < 1e-12:
        return 2 * q[1:]
    return 2 * np.arctan2(v, q[0]) * q[1:] / v


# ---------------------------------------------------------------------------
# Truth: a smooth landing-burn trajectory to the catch point [A]
# ---------------------------------------------------------------------------

def quintic(p0, v0, a0, pf, vf, af, T):
    """Coefficients c (6 x 3) of p(t) = sum c_i t^i matching both ends."""
    M = np.array([[1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 2, 0, 0, 0],
                  [1, T, T**2, T**3, T**4, T**5], [0, 1, 2 * T, 3 * T**2, 4 * T**3, 5 * T**4],
                  [0, 0, 2, 6 * T, 12 * T**2, 20 * T**3]], dtype=float)
    return np.linalg.solve(M, np.vstack([p0, v0, a0, pf, vf, af]))


def attitude_from_thrust(f_I: np.ndarray) -> np.ndarray:
    """q_{B/I} whose body x axis points along the specific force, zero roll about it."""
    b1 = f_I / np.linalg.norm(f_I)
    ax = np.array([0.0, -b1[2], b1[1]])          # e1 x b1
    s = np.sqrt(ax[1] ** 2 + ax[2] ** 2)
    if s < 1e-12:
        return np.array([1.0, 0, 0, 0])
    ang = np.arctan2(s, b1[0])
    return np.concatenate(([np.cos(ang / 2)], np.sin(ang / 2) * ax / s))


@dataclass
class Trajectory:
    """Final ~25 s of a landing burn, ending at the catch point at rest [A]."""
    p0: np.ndarray = field(default_factory=lambda: np.array([1200.0, 300.0, 0.0]))   # Up, East, North (m)
    v0: np.ndarray = field(default_factory=lambda: np.array([-110.0, -15.0, 0.0]))   # m/s
    a0: np.ndarray = field(default_factory=lambda: np.array([8.0, 1.5, 0.0]))        # m/s^2, net
    T: float = 25.0
    rate: float = 100.0

    def sample(self):
        c = quintic(self.p0, self.v0, self.a0, np.zeros(3), np.zeros(3), np.zeros(3), self.T)
        n = int(round(self.T * self.rate))
        t = np.arange(n + 1) / self.rate
        P = np.stack([t**i for i in range(6)], 1) @ c
        V = np.stack([i * t ** max(i - 1, 0) for i in range(6)], 1) @ c
        A = np.stack([i * (i - 1) * t ** max(i - 2, 0) for i in range(6)], 1) @ c
        F_I = A - G_I                                  # specific force, inertial axes
        Q = np.array([attitude_from_thrust(f) for f in F_I])
        dt = 1 / self.rate
        W = np.array([qlog(multiply(np.array([Q[k, 0], *-Q[k, 1:]]), Q[k + 1])) / dt
                      for k in range(n)] + [np.zeros(3)])
        F_B = np.array([rotation_matrix(Q[k]).T @ F_I[k] for k in range(n + 1)])
        # Re-integrate the truth with the same discrete equations the filter uses,
        # so that the only differences between truth and filter are sensor errors.
        for k in range(n):
            a = rotation_matrix(Q[k]) @ F_B[k] + G_I
            P[k + 1] = P[k] + V[k] * dt + 0.5 * a * dt**2
            V[k + 1] = V[k] + a * dt
        return dict(t=t, p=P, v=V, a=A, q=Q, w=W, f_b=F_B, f_i=F_I)


# ---------------------------------------------------------------------------
# Sensors and filter configuration
# ---------------------------------------------------------------------------

@dataclass
class NavConfig:
    imu: IMUSpec
    gnss_pos_sigma: np.ndarray        # m, 1 sigma per axis (Up, East, North)
    gnss_vel_sigma: float             # m/s
    gnss_rate: float = 10.0           # Hz [A]
    outage_last: float = 0.0          # s of GNSS outage at the end [A]
    altimeter: bool = False
    alt_rate: float = 20.0            # Hz
    init_sigma: tuple = (2.0, 0.2, np.radians(0.5))   # p (m), v (m/s), attitude (rad) [A]
    on: dict = field(default_factory=dict)            # switch individual error sources
    gnss_tau: float = 0.0             # s; > 0 makes GNSS errors time-correlated (filter not told) [A]


def gnss_sps():
    """GPS SPS: 8 m horizontal and 13 m vertical (95%, global average) [P].
    Per axis 1 sigma: 8/2.45 (2-D, 95%) and 13/1.96 (1-D, 95%)."""
    return np.array([13 / 1.96, 8 / 2.45, 8 / 2.45])


def gnss_rtk(baseline_m=1500.0):
    """RTK 1 cm + 1 ppm (RMS) [P], used as 1 sigma per axis; base station at the tower [A]."""
    s = 0.01 + 1e-6 * baseline_m
    return np.array([s, s, s])


def alt_sigma(h):
    return max(0.23, 0.01 * abs(h))     # +-1.5 ft and +-2% read as 2 sigma [A]


class ESKF:
    def __init__(self, cfg: NavConfig, p, v, q):
        s = cfg.imu
        self.cfg = cfg
        self.p, self.v, self.q = p.copy(), v.copy(), q.copy()
        self.ba, self.bg = np.zeros(3), np.zeros(3)
        sp, sv, sth = cfg.init_sigma
        self.P = np.diag(np.r_[[sp**2] * 3, [sv**2] * 3, [sth**2] * 3,
                               [s.ba**2 + s.sa**2] * 3, [s.bg**2 + s.sg**2] * 3])
        # continuous noise densities; bias instability as a random walk with
        # the Gauss-Markov steady-state growth rate 2 sigma^2 / tau
        self.Qc = np.diag(np.r_[[s.na**2] * 3, [s.ng**2] * 3,
                                [2 * s.sa**2 / s.tau] * 3, [2 * s.sg**2 / s.tau] * 3])

    def propagate(self, fm, wm, dt):
        f = fm - self.ba
        w = wm - self.bg
        C = rotation_matrix(self.q)
        a = C @ f + G_I
        self.p = self.p + self.v * dt + 0.5 * a * dt**2
        self.v = self.v + a * dt
        self.q = multiply(self.q, qexp(w * dt))
        self.q /= np.linalg.norm(self.q)
        F = np.zeros((15, 15))
        F[0:3, 3:6] = np.eye(3)
        F[3:6, 6:9] = -C @ skew(f)
        F[3:6, 9:12] = -C
        F[6:9, 6:9] = -skew(w)
        F[6:9, 12:15] = -np.eye(3)
        Fd = np.eye(15) + F * dt + 0.5 * (F @ F) * dt**2
        G = np.zeros((15, 12))
        G[3:6, 0:3] = -C
        G[6:9, 3:6] = -np.eye(3)
        G[9:12, 6:9] = np.eye(3)
        G[12:15, 9:12] = np.eye(3)
        self.P = Fd @ self.P @ Fd.T + G @ self.Qc @ G.T * dt
        self.P = 0.5 * (self.P + self.P.T)

    def correct(self, y, H, R):
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        dx = K @ y
        I_KH = np.eye(15) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.q = multiply(self.q, qexp(dx[6:9]))
        self.q /= np.linalg.norm(self.q)
        self.ba += dx[9:12]
        self.bg += dx[12:15]
        # reset Jacobian taken as identity (small-angle), Sola (2017) Sec. 6.3
        return float(y @ np.linalg.solve(S, y))


def run(cfg: NavConfig, traj: dict, rng: np.random.Generator):
    """One Monte Carlo run. Returns errors and filter sigmas at every IMU step."""
    t = traj["t"]
    n = len(t) - 1
    dt = t[1] - t[0]
    imu = IMUErrors(cfg.imu, rng, cfg.on)
    sp, sv, sth = cfg.init_sigma
    k0 = 1.0 if cfg.on.get("init", True) else 0.0     # initial-error source switch
    p0 = traj["p"][0] + k0 * rng.normal(0, sp, 3)
    v0 = traj["v"][0] + k0 * rng.normal(0, sv, 3)
    q0 = multiply(traj["q"][0], qexp(k0 * rng.normal(0, sth, 3)))
    f = ESKF(cfg, p0, v0, q0)
    g_every = int(round(1 / (cfg.gnss_rate * dt)))
    a_every = int(round(1 / (cfg.alt_rate * dt)))
    gnss_on = cfg.on.get("gnss_noise", True)
    phi_g = np.exp(-1 / (cfg.gnss_rate * cfg.gnss_tau)) if cfg.gnss_tau > 0 else 0.0
    eg = rng.normal(0, cfg.gnss_pos_sigma)
    T = t[-1]
    errs, sig, att = [], [], []
    Hp = np.hstack([np.eye(3), np.zeros((3, 12))])
    Hv = np.hstack([np.zeros((3, 3)), np.eye(3), np.zeros((3, 9))])
    Ha = np.zeros((1, 15)); Ha[0, 0] = 1.0
    for k in range(n):
        fm, wm = imu.measure(traj["f_b"][k], traj["w"][k])
        f.propagate(fm, wm, dt)
        tk = t[k + 1]
        if (k + 1) % g_every == 0 and tk <= T - cfg.outage_last + 1e-9:
            eg = phi_g * eg + np.sqrt(1 - phi_g**2) * rng.normal(0, cfg.gnss_pos_sigma)
            zp = traj["p"][k + 1] + gnss_on * eg
            zv = traj["v"][k + 1] + gnss_on * rng.normal(0, cfg.gnss_vel_sigma, 3)
            f.correct(zp - f.p, Hp, np.diag(cfg.gnss_pos_sigma**2))
            f.correct(zv - f.v, Hv, np.eye(3) * cfg.gnss_vel_sigma**2)
        if cfg.altimeter and (k + 1) % a_every == 0:
            h = traj["p"][k + 1][0]
            z = h + gnss_on * rng.normal(0, alt_sigma(h))
            f.correct(np.array([z - f.p[0]]), Ha, np.array([[alt_sigma(f.p[0]) ** 2]]))
        dth = qlog(multiply(np.array([traj["q"][k + 1][0], *-traj["q"][k + 1][1:]]), f.q))
        errs.append(np.r_[f.p - traj["p"][k + 1], f.v - traj["v"][k + 1], dth])
        sig.append(np.sqrt(np.diag(f.P)[:9]))
    return dict(t=t[1:], err=np.array(errs), sig=np.array(sig))
