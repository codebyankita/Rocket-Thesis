"""Inertial sensor error models (Chapter 11, Section 11.1).

Each axis of a gyro or accelerometer is modelled as

    measured = true + b_0 + b_GM(t) + n(t)

  b_0    turn-on bias, a random constant drawn once per run (sigma = bias);
  b_GM   bias instability, a first-order Gauss-Markov process (sigma, tau);
  n(t)   white noise; its density is the angle (velocity) random walk.

Units: gyro biases in deg/h, ARW in deg/sqrt(h); accelerometer biases in mg,
VRW in m/s/sqrt(h). Converted to SI inside.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from sim.constants import G0

DEG_H = np.pi / 180 / 3600          # 1 deg/h in rad/s
MG = 1e-3 * G0                       # 1 mg in m/s^2


@dataclass(frozen=True)
class IMUSpec:
    name: str
    gyro_bias: float          # deg/h, turn-on bias (1 sigma)
    gyro_arw: float           # deg/sqrt(h)
    gyro_instab: float        # deg/h, Gauss-Markov sigma
    acc_bias: float           # mg, turn-on bias (1 sigma)
    acc_vrw: float            # m/s/sqrt(h)
    acc_instab: float         # mg, Gauss-Markov sigma
    tau: float = 300.0        # s, Gauss-Markov correlation time [A]
    rate: float = 100.0       # Hz

    # SI conversions
    @property
    def bg(self): return self.gyro_bias * DEG_H                   # rad/s
    @property
    def ng(self): return self.gyro_arw * np.pi / 180 / 60          # rad/sqrt(s)
    @property
    def sg(self): return self.gyro_instab * DEG_H                 # rad/s
    @property
    def ba(self): return self.acc_bias * MG                       # m/s^2
    @property
    def na(self): return self.acc_vrw / 60                         # m/s/sqrt(s)
    @property
    def sa(self): return self.acc_instab * MG                     # m/s^2


# Tactical grade: Honeywell HG1700-AG58 as listed by NovAtel [P]. The datasheet
# gives one "bias drift" figure; we use it both as turn-on bias and, at half its
# size, as bias instability [A].
HG1700 = IMUSpec("Tactical (HG1700-AG58)", gyro_bias=1.0, gyro_arw=0.125, gyro_instab=0.5,
                 acc_bias=1.0, acc_vrw=0.02, acc_instab=0.5)
# Navigation grade: inside the ranges of El-Sheimy and Youssef (2020) [E]; values [A].
NAVGRADE = IMUSpec("Navigation", gyro_bias=0.01, gyro_arw=0.002, gyro_instab=0.005,
                   acc_bias=0.05, acc_vrw=0.002, acc_instab=0.025)
# Consumer MEMS: gyro bias 0.1 deg/s from El-Sheimy and Youssef (2020) [E]; others [A].
CONSUMER = IMUSpec("Consumer MEMS", gyro_bias=360.0, gyro_arw=0.3, gyro_instab=20.0,
                   acc_bias=10.0, acc_vrw=0.1, acc_instab=2.0)
GRADES = (NAVGRADE, HG1700, CONSUMER)


class IMUErrors:
    """Draws one run's sensor errors and corrupts true measurements step by step."""

    def __init__(self, spec: IMUSpec, rng: np.random.Generator, on: dict | None = None):
        on = on or {}
        self.s, self.rng = spec, rng
        self.dt = 1.0 / spec.rate
        self.f = {k: on.get(k, True) for k in ("acc_bias", "gyro_bias", "acc_noise", "gyro_noise")}
        self.b0a = rng.normal(0, spec.ba, 3) * self.f["acc_bias"]
        self.b0g = rng.normal(0, spec.bg, 3) * self.f["gyro_bias"]
        self.gma = rng.normal(0, spec.sa, 3) * self.f["acc_bias"]
        self.gmg = rng.normal(0, spec.sg, 3) * self.f["gyro_bias"]
        self.phi = np.exp(-self.dt / spec.tau)

    def _gm_step(self, b, sigma, on):
        return self.phi * b + on * sigma * np.sqrt(1 - self.phi**2) * self.rng.normal(size=3)

    @property
    def acc_bias(self): return self.b0a + self.gma
    @property
    def gyro_bias(self): return self.b0g + self.gmg

    def measure(self, f_true: np.ndarray, w_true: np.ndarray):
        s, dt = self.s, self.dt
        fm = f_true + self.acc_bias + self.f["acc_noise"] * s.na / np.sqrt(dt) * self.rng.normal(size=3)
        wm = w_true + self.gyro_bias + self.f["gyro_noise"] * s.ng / np.sqrt(dt) * self.rng.normal(size=3)
        self.gma = self._gm_step(self.gma, s.sa, self.f["acc_bias"])
        self.gmg = self._gm_step(self.gmg, s.sg, self.f["gyro_bias"])
        return fm, wm


def static_gyro_record(spec: IMUSpec, hours: float, rng: np.random.Generator) -> np.ndarray:
    """One axis of a gyro sitting still: white noise plus Gauss-Markov bias (rad/s).
    The turn-on bias is removed, as an Allan analysis does."""
    n = int(hours * 3600 * spec.rate)
    dt = 1.0 / spec.rate
    white = spec.ng / np.sqrt(dt) * rng.normal(size=n)
    phi = np.exp(-dt / spec.tau)
    e = spec.sg * np.sqrt(1 - phi**2) * rng.normal(size=n)
    gm = np.empty(n)
    b = rng.normal(0, spec.sg)
    for k in range(n):          # simple loop; ~1 s for 1e6 samples is acceptable here
        b = phi * b + e[k]
        gm[k] = b
    return white + gm


def allan_deviation(x: np.ndarray, rate: float, taus: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Overlapping Allan deviation of a rate signal x sampled at `rate` Hz (IEEE Std 952 form)."""
    dt = 1.0 / rate
    theta = np.concatenate(([0.0], np.cumsum(x) * dt))     # integrated signal
    n = len(x)
    out_t, out_s = [], []
    for tau in taus:
        m = int(round(tau / dt))
        if m < 1 or 2 * m >= n:
            continue
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        avar = np.sum(d**2) / (2 * (m * dt) ** 2 * (n - 2 * m + 1))
        out_t.append(m * dt)
        out_s.append(np.sqrt(avar))
    return np.array(out_t), np.array(out_s)
