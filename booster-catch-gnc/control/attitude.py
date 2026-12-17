"""Single-axis attitude control with a gimballed engine (Chapter 14, Sections 14.1, 14.2, 14.6).

Plant (pitch, small angles):   theta'' = b * delta + a * theta + d / J
  b = T l / J   control effectiveness (rad/s^2 per rad of gimbal)
  a = M_alpha / J  aerodynamic stiffness; a > 0 means statically unstable [A]
Actuator: first-order lag tau, position limit, rate limit; pure delay in the loop.
Controller: PID on the attitude error, derivative on the measured rate.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Actuator:
    tau: float
    pos_max: float
    rate_max: float
    x: float = 0.0

    def step(self, cmd: float, dt: float) -> float:
        cmd = float(np.clip(cmd, -self.pos_max, self.pos_max))
        rate = (cmd - self.x) / self.tau
        rate = float(np.clip(rate, -self.rate_max, self.rate_max))
        self.x = float(np.clip(self.x + rate * dt, -self.pos_max, self.pos_max))
        return self.x


def pid_gains(b: float, wn: float, zeta: float, a: float = 0.0, wi: float = 0.0):
    """Pole placement for theta'' = b*delta + a*theta with delta = -(Kp e + Kd q + Ki int e).
    Characteristic polynomial (s^2 + 2 zeta wn s + wn^2)(s + wi) = s^3 + b Kd s^2 + (b Kp - a) s + b Ki."""
    kd = (2 * zeta * wn + wi) / b
    kp = (wn**2 + 2 * zeta * wn * wi + a) / b
    ki = wn**2 * wi / b
    return kp, kd, ki


def loop_margins(b, kp, kd, ki, tau, delay, a=0.0, w=None):
    """Gain margin (dB) and phase margin (deg) of the loop broken at the actuator input.
    L(jw) = C(jw) * A(jw) * exp(-jw delay) * P(jw), with derivative on the rate."""
    w = np.logspace(-2, 3, 20000) if w is None else w
    s = 1j * w
    C = kp + kd * s + ki / s
    A = 1 / (tau * s + 1)
    P = b / (s**2 - a)
    L = C * A * np.exp(-s * delay) * P
    mag = np.abs(L)
    ph = np.unwrap(np.angle(L))
    # phase margin at the highest gain crossover
    ic = np.where(np.diff(np.sign(mag - 1)) != 0)[0]
    pm = np.inf
    wc = np.nan
    if len(ic):
        i = ic[-1]
        pm = np.degrees(ph[i]) + 180.0
        pm = (pm + 180) % 360 - 180
        wc = w[i]
    # gain margins at phase crossovers (-180 deg mod 360)
    g = (np.degrees(ph) + 360) % 360 - 180          # 0 when the phase is -180 (mod 360)
    ip = [i for i in np.where(np.diff(np.sign(g)) != 0)[0] if abs(g[i]) < 20]
    upper = [-20 * np.log10(mag[i]) for i in ip if mag[i] < 1]
    lower = [20 * np.log10(mag[i]) for i in ip if mag[i] > 1]
    gm = min(upper) if upper else np.inf            # how much the gain may grow
    gm_low = min(lower) if lower else np.inf        # how much the gain may shrink
    return gm, pm, wc, gm_low


@dataclass
class LoopSim:
    b: float
    kp: float
    kd: float
    ki: float
    act: Actuator
    delay: float
    a: float = 0.0
    dist: float = 0.0              # constant disturbance acceleration (rad/s^2)
    anti_windup: bool = False
    kaw: float = 0.0               # back-calculation gain (1/s)
    dt: float = 0.001

    def run(self, theta_cmd, T: float):
        n = int(round(T / self.dt))
        nd = max(1, int(round(self.delay / self.dt)))
        buf = [0.0] * nd
        th = q = integ = 0.0
        out = np.zeros((n, 5))
        for k in range(n):
            t = k * self.dt
            ref = theta_cmd(t)
            e = th - ref
            u_unsat = -(self.kp * e + self.kd * q + self.ki * integ)
            u = float(np.clip(u_unsat, -self.act.pos_max, self.act.pos_max))
            # integrator with optional back-calculation anti-windup
            de = e
            if self.anti_windup and self.ki > 0:
                # back-calculation: bleed the integrator so that the unsaturated
                # command moves back toward the limit, at rate kaw
                de = e + self.kaw * (u_unsat - u) / self.ki
            integ += de * self.dt
            buf.append(u)
            delta = self.act.step(buf.pop(0), self.dt)
            qd = self.b * delta + self.a * th + self.dist
            q += qd * self.dt
            th += q * self.dt
            out[k] = (t, th, ref, delta, u_unsat)
        return out
