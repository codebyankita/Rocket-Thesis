"""Error-state Kalman filter with optional GNSS position-bias states (Chapter 16).

Chapter 11 showed that a filter which treats time-correlated GNSS errors as white
noise becomes overconfident. The fix used here is the standard one: add three
states for the slowly varying GNSS position error, modelled as first-order
Gauss-Markov processes with correlation time tau_g and steady-state sigma_g.

Error state: [dp, dv, dtheta, db_a, db_g] (15) + [db_gnss] (3 if enabled).
GNSS position measurement: z = p + b_gnss + white noise.
"""
from __future__ import annotations

import numpy as np

from nav.imu import IMUSpec
from nav.ins_gnss import G_I, qexp
from sim.quaternion import multiply, rotation_matrix, skew


class ESKF:
    def __init__(self, imu: IMUSpec, p, v, q, init_sigma=(2.0, 0.2, np.radians(0.5)),
                 gnss_bias: tuple | None = None):
        """gnss_bias = (sigma_g, tau_g) to add bias states, or None for 15 states."""
        s = imu
        self.nb = 3 if gnss_bias else 0
        self.n = 15 + self.nb
        self.p, self.v, self.q = np.array(p, float), np.array(v, float), np.array(q, float)
        self.ba, self.bg, self.bgn = np.zeros(3), np.zeros(3), np.zeros(3)
        sp, sv, sth = init_sigma
        d = [sp**2] * 3 + [sv**2] * 3 + [sth**2] * 3 + [s.ba**2 + s.sa**2] * 3 + [s.bg**2 + s.sg**2] * 3
        qc = [s.na**2] * 3 + [s.ng**2] * 3 + [2 * s.sa**2 / s.tau] * 3 + [2 * s.sg**2 / s.tau] * 3
        if self.nb:
            sgn, self.tau_g = gnss_bias
            d += [sgn**2] * 3
            qc += [2 * sgn**2 / self.tau_g] * 3
        self.P = np.diag(d)
        self.Qc = np.diag(qc)

    def propagate(self, fm, wm, dt):
        f = fm - self.ba
        w = wm - self.bg
        C = rotation_matrix(self.q)
        a = C @ f + G_I
        self.p = self.p + self.v * dt + 0.5 * a * dt**2
        self.v = self.v + a * dt
        self.q = multiply(self.q, qexp(w * dt))
        self.q /= np.linalg.norm(self.q)
        n = self.n
        F = np.zeros((n, n))
        F[0:3, 3:6] = np.eye(3)
        F[3:6, 6:9] = -C @ skew(f)
        F[3:6, 9:12] = -C
        F[6:9, 6:9] = -skew(w)
        F[6:9, 12:15] = -np.eye(3)
        G = np.zeros((n, self.Qc.shape[0]))
        G[3:6, 0:3] = -C
        G[6:9, 3:6] = -np.eye(3)
        G[9:12, 6:9] = np.eye(3)
        G[12:15, 9:12] = np.eye(3)
        if self.nb:
            F[15:18, 15:18] = -np.eye(3) / self.tau_g
            G[15:18, 12:15] = np.eye(3)
            self.bgn = self.bgn * np.exp(-dt / self.tau_g)
        Fd = np.eye(n) + F * dt + 0.5 * (F @ F) * dt**2
        self.P = Fd @ self.P @ Fd.T + G @ self.Qc @ G.T * dt
        self.P = 0.5 * (self.P + self.P.T)

    def correct(self, y, H, R):
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        dx = K @ y
        I_KH = np.eye(self.n) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.q = multiply(self.q, qexp(dx[6:9]))
        self.q /= np.linalg.norm(self.q)
        self.ba += dx[9:12]
        self.bg += dx[12:15]
        if self.nb:
            self.bgn += dx[15:18]
        return float(y @ np.linalg.solve(S, y))

    # measurement helpers ----------------------------------------------------
    def gnss_pos(self, z, sigma_white):
        H = np.zeros((3, self.n)); H[:, 0:3] = np.eye(3)
        pred = self.p.copy()
        if self.nb:
            H[:, 15:18] = np.eye(3)
            pred = pred + self.bgn
        R = np.diag(np.broadcast_to(sigma_white, 3) ** 2)
        return self.correct(z - pred, H, R)

    def gnss_vel(self, z, sigma):
        H = np.zeros((3, self.n)); H[:, 3:6] = np.eye(3)
        return self.correct(z - self.v, H, np.eye(3) * sigma**2)

    def altimeter(self, z, h_offset, sigma):
        H = np.zeros((1, self.n)); H[0, 0] = 1.0
        return self.correct(np.array([z - (self.p[0] + h_offset)]), H, np.array([[sigma**2]]))
