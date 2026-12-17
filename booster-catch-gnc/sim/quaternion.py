"""Unit-quaternion attitude utilities (Chapter 10).

Convention (same as Szmuk and Acikmese 2018 and Sola 2017):
  * scalar-first Hamilton quaternion q = [q0, q1, q2, q3] = [cos(a/2), sin(a/2) n]
  * q = q_{B/I}: rotation_matrix(q) = C_{I/B} maps body-frame vectors to the
    inertial frame, v_I = C_{I/B} v_B
  * kinematics with body rates omega_B:  q_dot = 0.5 * Omega(omega_B) q
"""
from __future__ import annotations

import numpy as np


def skew(v: np.ndarray) -> np.ndarray:
    """[v x]: skew(v) @ w == np.cross(v, w)."""
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def multiply(p: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Hamilton product p (x) q."""
    # explicit components (same arithmetic as np.cross, much faster for 3-vectors)
    p0, p1, p2, p3 = p[0], p[1], p[2], p[3]
    q0, q1, q2, q3 = q[0], q[1], q[2], q[3]
    return np.array([p0 * q0 - (p1 * q1 + p2 * q2 + p3 * q3),
                     p0 * q1 + q0 * p1 + (p2 * q3 - p3 * q2),
                     p0 * q2 + q0 * p2 + (p3 * q1 - p1 * q3),
                     p0 * q3 + q0 * p3 + (p1 * q2 - p2 * q1)])


def conjugate(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def from_axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    return np.concatenate(([np.cos(angle / 2)], np.sin(angle / 2) * axis))


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    """C_{I/B}(q): body-to-inertial direction cosine matrix."""
    q0, q1, q2, q3 = q
    return np.array([
        [1 - 2 * (q2**2 + q3**2), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)],
        [2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1**2 + q3**2), 2 * (q2 * q3 - q0 * q1)],
        [2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1**2 + q2**2)]])


def omega_matrix(w: np.ndarray) -> np.ndarray:
    """Omega(w) such that q_dot = 0.5 Omega(w) q  (equals q (x) [0, w])."""
    wx, wy, wz = w
    return np.array([[0.0, -wx, -wy, -wz],
                     [wx, 0.0, wz, -wy],
                     [wy, -wz, 0.0, wx],
                     [wz, wy, -wx, 0.0]])


def to_euler_321(q: np.ndarray) -> np.ndarray:
    """Yaw-pitch-roll (3-2-1) Euler angles [psi, theta, phi] of C_{I/B}."""
    q0, q1, q2, q3 = q
    phi = np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1**2 + q2**2))
    theta = np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1.0, 1.0))
    psi = np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2**2 + q3**2))
    return np.array([psi, theta, phi])


def tilt_angle(q: np.ndarray, axis: int = 0) -> float:
    """Angle between the body axis `axis` and the same inertial axis.
    For axis 0 (body X = vehicle long axis, inertial X = Up) this is the tilt
    from vertical: cos(tilt) = 1 - 2 (q2^2 + q3^2)."""
    return float(np.arccos(np.clip(rotation_matrix(q)[axis, axis], -1.0, 1.0)))
