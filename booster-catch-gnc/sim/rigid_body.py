"""Six-degree-of-freedom rigid-body dynamics of a rocket (Chapter 10).

State x (14) = [m, r_I (3), v_I (3), q_{B/I} (4), omega_B (3)]
  m        mass (kg)
  r_I      position of the centre of mass in the inertial frame (m)
  v_I      velocity in the inertial frame (m/s)
  q_{B/I}  attitude quaternion, scalar first (sim/quaternion.py)
  omega_B  angular velocity of the body relative to inertial, in body axes (rad/s)

Equations (Chapter 10, Section "The full 6-DoF model as coded"):
  m_dot     = -sum_i |T_i| / (Isp g0)
  r_dot     = v
  v_dot     = (1/m) C_{I/B} (sum_i T_i + F_aero,B) + g_I
  q_dot     = 0.5 Omega(omega) q
  J omega_dot = sum_i r_i x T_i + M_aero,B - omega x (J omega)

Assumptions [A], all stated in the chapter:
  * flat, non-rotating Earth frame for the landing phase (Up-East-North);
  * the centre of mass and inertia change slowly, so J_dot terms and jet
    damping are neglected (the same assumption as Szmuk and Acikmese 2018);
  * the engines are point thrusters at positions r_i in body axes.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from .constants import G0
from .quaternion import omega_matrix, rotation_matrix, skew


@dataclass
class RigidRocket:
    J: np.ndarray                       # 3x3 inertia about the CoM, body axes (kg m^2)
    isp: float                          # s
    engine_pos: np.ndarray              # (n, 3) engine positions, body axes (m)
    g_I: np.ndarray = field(default_factory=lambda: np.array([-G0, 0.0, 0.0]))
    aero: Callable | None = None        # (x) -> (F_B, M_B), optional

    def __post_init__(self):
        self.J = np.asarray(self.J, float)
        self.J_inv = np.linalg.inv(self.J)
        self.engine_pos = np.atleast_2d(np.asarray(self.engine_pos, float))

    def derivatives(self, x: np.ndarray, T_B: np.ndarray) -> np.ndarray:
        """x_dot for state x and per-engine thrust vectors T_B (n, 3) in body axes."""
        T_B = np.atleast_2d(T_B)
        m, r, v, q, w = x[0], x[1:4], x[4:7], x[7:11], x[11:14]
        F_B = T_B.sum(axis=0)
        M_B = np.cross(self.engine_pos, T_B).sum(axis=0)
        if self.aero is not None:
            Fa, Ma = self.aero(x)
            F_B = F_B + Fa
            M_B = M_B + Ma
        m_dot = -np.linalg.norm(T_B, axis=1).sum() / (self.isp * G0)
        v_dot = rotation_matrix(q) @ F_B / m + self.g_I
        q_dot = 0.5 * omega_matrix(w) @ q
        w_dot = self.J_inv @ (M_B - skew(w) @ (self.J @ w))
        return np.concatenate(([m_dot], v, v_dot, q_dot, w_dot))


def rk4_step(f, x, dt, normalize_quaternion: bool = True):
    k1 = f(x)
    k2 = f(x + 0.5 * dt * k1)
    k3 = f(x + 0.5 * dt * k2)
    k4 = f(x + dt * k3)
    xn = x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
    if normalize_quaternion:
        xn[7:11] /= np.linalg.norm(xn[7:11])
    return xn


def simulate(rocket: RigidRocket, x0: np.ndarray, thrust_fn, t_end: float, dt: float,
             normalize_quaternion: bool = True):
    """Fixed-step RK4 simulation. thrust_fn(t, x) -> (n, 3) body thrusts."""
    n = int(round(t_end / dt))
    t = np.linspace(0.0, n * dt, n + 1)
    X = np.zeros((n + 1, x0.size))
    X[0] = x0
    for k in range(n):
        tk = t[k]
        X[k + 1] = rk4_step(lambda x: rocket.derivatives(x, thrust_fn(tk, x)), X[k], dt,
                            normalize_quaternion)
    return t, X


def gimbaled_thrust(T: float, pitch: float, yaw: float) -> np.ndarray:
    """Thrust vector in body axes for an engine gimballed by pitch and yaw
    angles (rad) away from the body X axis."""
    v = np.array([np.cos(pitch) * np.cos(yaw), np.sin(yaw), np.sin(pitch) * np.cos(yaw)])
    return T * v / np.linalg.norm(v)


def cylinder_inertia(m: float, radius: float, length: float, thin_wall: bool = True) -> np.ndarray:
    """Inertia of a cylinder about its CoM, body X along the axis.
    Thin wall: Ixx = m R^2, Iyy = Izz = m (R^2/2 + L^2/12)."""
    if thin_wall:
        ixx = m * radius**2
        iyy = m * (radius**2 / 2 + length**2 / 12)
    else:
        ixx = 0.5 * m * radius**2
        iyy = m * (3 * radius**2 + length**2) / 12
    return np.diag([ixx, iyy, iyy])
