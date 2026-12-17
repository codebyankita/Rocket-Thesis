"""Closed-loop 6-DoF landing simulator (Chapter 16).

One call of run_flight(cfg, seed) flies the last T seconds of a landing burn:

  truth (RK4, 200 Hz)  <-  engines (gimbal + throttle actuators)  <-  allocation
     |                                                                  ^
     v                                                                  |
  sensors: IMU 100 Hz, GNSS 10 Hz (correlated errors), altimeter 20 Hz  |
     |                                                                  |
     v                                                                  |
  navigation: error-state KF (15 or 18 states)  ->  guidance tracking  ->  attitude PID

All loops run at 100 Hz except GNSS and the altimeter. Commands reach the
actuators after a fixed delay. The run is fully determined by (cfg, seed).
"""
from __future__ import annotations

from collections import deque

import numpy as np

from control.allocation import W_ATT, allocate_pinv_clip, effectiveness
from control.attitude import Actuator, pid_gains
from nav.eskf_gnss_bias import ESKF
from nav.imu import IMUErrors
from nav.ins_gnss import attitude_from_thrust, qexp, qlog, quintic
from sim.atmosphere import atmosphere
from sim.constants import G0
from sim.quaternion import conjugate, multiply, rotation_matrix, skew
from sim.rigid_body import RigidRocket, cylinder_inertia, gimbaled_thrust, rk4_step
from simulator.config import SimConfig

G_I = np.array([-G0, 0.0, 0.0])


class Reference:
    """Quintic reference from the initial state to rest at the catch point (origin)."""

    def __init__(self, cfg: SimConfig):
        self.c = quintic(np.array(cfg.p0), np.array(cfg.v0), np.array(cfg.a0),
                         np.zeros(3), np.zeros(3), np.zeros(3), cfg.T)
        self.T = cfg.T

    def __call__(self, t):
        t = min(t, self.T)
        p = sum(self.c[i] * t**i for i in range(6))
        v = sum(i * self.c[i] * t ** (i - 1) for i in range(1, 6))
        a = sum(i * (i - 1) * self.c[i] * t ** (i - 2) for i in range(2, 6))
        return p, v, a


class Wind:
    def __init__(self, cfg: SimConfig, rng):
        self.steady = np.array(cfg.wind_steady, float)
        self.sigma, self.tau = cfg.gust_sigma, cfg.gust_tau
        self.g = rng.normal(0, self.sigma, 3) * np.array([0.3, 1, 1])   # vertical gusts weaker [A]
        self.rng = rng

    def step(self, dt):
        phi = np.exp(-dt / self.tau)
        self.g = phi * self.g + np.sqrt(1 - phi**2) * self.rng.normal(0, self.sigma, 3) * np.array([0.3, 1, 1])
        return self.steady + self.g


def make_aero(cfg: SimConfig, wind_ref: list):
    """Axial drag plus normal force of a slender body at angle of attack alpha:
    C_N = 2 sin(a) cos(a) (on the base area) + C_dc (A_plan / A_base) sin^2(a),
    the slender-body plus crossflow form of Jorgensen (NASA TR R-474) [E]; coefficients [A]."""
    A_ax = np.pi * (cfg.diameter / 2) ** 2
    A_plan = cfg.length * cfg.diameter
    r_cp = np.array([cfg.x_cp, 0.0, 0.0])

    def aero(x):
        r, v, q = x[1:4], x[4:7], x[7:11]
        rho = atmosphere(max(r[0] + cfg.h_catch, 0.0))[2]
        vr = rotation_matrix(q).T @ (v - wind_ref[0])
        V = np.linalg.norm(vr)
        if V < 1e-6:
            return np.zeros(3), np.zeros(3)
        qd = 0.5 * rho * V**2
        cos_a = abs(vr[0]) / V                     # angle between the flow and the body axis
        sin_a = np.sqrt(max(0.0, 1 - cos_a**2))
        Fx = -np.sign(vr[0]) * qd * cfg.cd_axial * A_ax * cos_a**2
        lat = vr[1:]
        nl = np.linalg.norm(lat)
        if nl > 1e-9:
            cn = 2 * sin_a * cos_a + cfg.cd_side * (A_plan / A_ax) * sin_a**2
            Fl = -qd * A_ax * cn * lat / nl
        else:
            Fl = np.zeros(2)
        F = np.array([Fx, Fl[0], Fl[1]])
        return F, np.cross(r_cp, F)
    return aero


def run_flight(cfg: SimConfig, seed: int, log_every: int = 5, debug: tuple = ()) -> dict:
    rng = np.random.default_rng(seed)
    dt, T = cfg.dt, cfg.T
    n_steps = int(round(T / dt))
    disp = 1.0 if cfg.dispersions else 0.0

    # --- vehicle (truth) -----------------------------------------------------
    ang = np.radians([90.0, 210.0, 330.0])
    yz = np.c_[cfg.r_center * np.cos(ang), cfg.r_center * np.sin(ang)]
    eng_pos = np.c_[np.full(3, -cfg.l_gimbal), yz]
    thrust_scale = 1 + disp * rng.normal(0, cfg.thrust_err, 3)
    isp_true = cfg.isp * (1 + disp * rng.normal(0, cfg.isp_err))
    m0_true = cfg.m0 * (1 + disp * rng.normal(0, cfg.mass_err))
    J = cylinder_inertia(cfg.m0, cfg.diameter / 2, cfg.length)
    wind_now = [np.array(cfg.wind_steady, float)]
    rocket = RigidRocket(J=J, isp=isp_true, engine_pos=eng_pos, aero=make_aero(cfg, wind_now))
    wind = Wind(cfg, rng) if cfg.dispersions else None

    ref = Reference(cfg)
    p_r, v_r, a_r = ref(0.0)

    def q_ref_at(tt):
        return attitude_from_thrust(ref(tt)[2] - G_I)

    def ref_rates(tt, h=0.01):
        """Body rate and angular acceleration of the reference attitude (finite differences)."""
        q0_, q1_, q2_ = q_ref_at(tt), q_ref_at(tt + h), q_ref_at(tt + 2 * h)
        w0 = qlog(multiply(conjugate(q0_), q1_)) / h
        w1 = qlog(multiply(conjugate(q1_), q2_)) / h
        return w0, (w1 - w0) / h
    q0 = attitude_from_thrust(a_r - G_I)
    x = np.concatenate(([m0_true], p_r, v_r, q0, np.zeros(3)))

    # --- sensors and navigation ---------------------------------------------------
    imu = IMUErrors(cfg.imu, rng, {} if cfg.dispersions else dict(acc_bias=False, gyro_bias=False,
                                                                   acc_noise=False, gyro_noise=False))
    gm = cfg.gnss
    sc = np.array(gm.sigma_corr) * disp
    e_g = rng.normal(0, 1, 3) * sc
    phi_g = np.exp(-1 / (gm.rate * gm.tau))
    k_g = int(round(1 / (gm.rate * dt)))
    k_a = int(round(1 / (20.0 * dt)))
    sp_, sv_, sth_ = cfg.init_sigma
    nav = ESKF(cfg.imu, p_r + disp * rng.normal(0, sp_, 3), v_r + disp * rng.normal(0, sv_, 3),
               multiply(q0, qexp(disp * rng.normal(0, sth_, 3))), init_sigma=cfg.init_sigma,
               gnss_bias=(float(np.sqrt(np.mean(np.square(gm.sigma_corr)))), gm.tau) if cfg.filter_gnss_bias else None)
    # a 15-state filter is told the total GNSS error as white noise (Chapter 11 practice)
    r_white = np.sqrt(gm.sigma_white**2 + (0 if cfg.filter_gnss_bias else 1) * np.square(gm.sigma_corr))

    # --- control -------------------------------------------------------------------
    Bm = effectiveness(yz, cfg.l_gimbal)
    kp, kd, ki = pid_gains(1.0, cfg.wn_att, cfg.zeta_att, wi=0.2 * cfg.wn_att)
    gh = pid_gains(1.0, cfg.wn_pos, cfg.zeta_pos, wi=cfg.wi_pos_frac * cfg.wn_pos)      # horizontal
    gv = pid_gains(1.0, cfg.wn_vert, cfg.zeta_vert, wi=cfg.wi_pos_frac * cfg.wn_vert)   # vertical
    kpt, kdt, kit = (np.array([gv[i], gh[i], gh[i]]) for i in range(3))
    integ_pos = np.zeros(3)
    Jd = np.diag(J)
    integ = np.zeros(3)
    gimb = [[Actuator(cfg.gimbal_tau, cfg.gimbal_max, cfg.gimbal_rate) for _ in range(2)] for _ in range(3)]
    thr = [Actuator(cfg.throttle_tau, 1.0, 10.0, x=0.0) for _ in range(3)]
    thr0 = np.linalg.norm(a_r - G_I) * cfg.m0 / (3 * cfg.T_engine)
    for a in thr:
        a.x = thr0
    cmd_buf = deque([(np.full(3, thr0), np.zeros((3, 2)))] * cfg.delay_steps)
    m_hat = cfg.m0
    m_dot_nom = 0.0
    q_des_prev, w_des = None, np.zeros(3)
    d_hat = np.zeros(3)

    log = {k: [] for k in ("t", "p", "v", "q", "w", "p_hat", "v_hat", "thr", "gimbal", "p_ref",
                           "nav_err", "nav_sig", "sat")}
    T_B = np.array([gimbaled_thrust(thr0 * cfg.T_engine * thrust_scale[i], 0, 0) for i in range(3)])
    sat_count = 0
    for k in range(n_steps):
        t = k * dt
        # ---- sensors (sampled at the start of the step) --------------------------
        m, r, v, q, w = x[0], x[1:4], x[4:7], x[7:11], x[11:14]
        Fa, _ = rocket.aero(x)
        f_B = (T_B.sum(axis=0) + Fa) / m
        fm, wm = imu.measure(f_B, w)
        # ---- navigation -------------------------------------------------------------
        nav.propagate(fm, wm, dt)
        if k % k_g == 0 and k > 0:
            e_g = phi_g * e_g + np.sqrt(1 - phi_g**2) * rng.normal(0, 1, 3) * sc
            zp = r + e_g + disp * rng.normal(0, gm.sigma_white, 3)
            zv = v + disp * rng.normal(0, gm.sigma_vel, 3)
            nav.gnss_pos(zp, r_white)
            nav.gnss_vel(zv, gm.sigma_vel)
        if k % k_a == 0 and k > 0:
            h = r[0] + cfg.h_catch
            sa = max(0.23, 0.01 * h)
            nav.altimeter(h + disp * rng.normal(0, sa), cfg.h_catch, sa)
        if cfg.nav_truth:
            p_h, v_h, q_h, w_h = r, v, q, w
        else:
            p_h, v_h, q_h, w_h = nav.p, nav.v, nav.q, wm - nav.bg
        # ---- guidance: track the reference ------------------------------------------
        p_r, v_r, a_r = ref(t)
        # disturbance observer: measured acceleration minus what our own engines explain
        # (aero, wind, thrust and mass errors); low-pass filtered [A]
        if cfg.dob_tau > 0:
            C_h = rotation_matrix(q_h)
            a_meas = C_h @ (fm - nav.ba) + G_I if not cfg.nav_truth else rotation_matrix(q) @ f_B + G_I
            a_eng = C_h @ T_B.sum(axis=0) / m_hat + G_I
            d_hat += (dt / (dt + cfg.dob_tau)) * ((a_meas - a_eng) - d_hat)
        a_cmd = a_r + kpt * (p_r - p_h) + kdt * (v_r - v_h) + kit * integ_pos - d_hat
        F_cmd = m_hat * (a_cmd - G_I)
        # tilt limit; the position integrator is frozen while it is active (anti-windup)
        up = F_cmd[0]
        lat = np.linalg.norm(F_cmd[1:])
        limited = lat > np.tan(cfg.tilt_max) * max(up, 1.0)
        if limited:
            F_cmd[1:] *= np.tan(cfg.tilt_max) * max(up, 1.0) / lat
        else:
            integ_pos += (p_r - p_h) * dt
        Fmag = np.linalg.norm(F_cmd)
        q_des = attitude_from_thrust(F_cmd)
        # slew-rate limit on the attitude command [A]
        if q_des_prev is not None:
            step = qlog(multiply(conjugate(q_des_prev), q_des))
            ns = np.linalg.norm(step)
            if ns > cfg.slew_max * dt:
                q_des = multiply(q_des_prev, qexp(step * cfg.slew_max * dt / ns))
        # desired body rate from the motion of q_des, low-pass filtered [A]
        if q_des_prev is not None:
            w_raw = qlog(multiply(conjugate(q_des_prev), q_des)) / dt
            w_des = w_des + (dt / (dt + cfg.ff_tau)) * (w_raw - w_des)
        q_des_prev = q_des
        # ---- attitude PID (on angular acceleration, then torque) --------------------
        e_att = qlog(multiply(conjugate(q_des), q_h))           # body-frame attitude error
        # feedforward from the reference alone (outside the feedback loop)
        w_ref, al_ref = ref_rates(t)
        alpha = cfg.ff_ref * al_ref - (kp * e_att + kd * (w_h - cfg.ff_ref * w_ref - cfg.ff_gain * w_des) + ki * integ)
        na = np.linalg.norm(alpha)
        if na > cfg.alpha_max:                      # angular-acceleration command limit [A]
            alpha *= cfg.alpha_max / na
        M_cmd = Jd * alpha + skew(w_h) @ (J @ w_h)
        d = np.array([Fmag, 0, 0, M_cmd[0], M_cmd[1], M_cmd[2]])
        xa = allocate_pinv_clip(Bm, d, cfg.throttle_min * cfg.T_engine, cfg.T_engine,
                                np.tan(cfg.gimbal_max), np.ones(3), W=W_ATT)
        M_got = (Bm @ xa)[3:]
        saturated = np.linalg.norm(M_got - M_cmd) > 0.1 * np.linalg.norm(M_cmd) + 1e3
        sat_count += saturated
        if not saturated:                    # conditional integration (anti-windup)
            integ += e_att * dt
        if k in debug:
            print(f"k={k} t={t:.2f} p_err={np.round(p_r-p_h,2)} v_err={np.round(v_r-v_h,2)} a_cmd={np.round(a_cmd,2)} "
                  f"e_att={np.round(e_att,4)} w={np.round(w_h,4)} M={np.round(M_cmd/1e6,2)} F={Fmag/1e6:.2f}")
        u, vv, ww = xa[:3], xa[3:6], xa[6:9]
        thr_cmd = np.sqrt(u**2 + vv**2 + ww**2) / cfg.T_engine
        gim_cmd = np.c_[np.arctan2(ww, u), np.arctan2(vv, u)]    # (pitch about y -> z force, yaw -> y force)
        cmd_buf.append((thr_cmd, gim_cmd))
        thr_d, gim_d = cmd_buf.popleft()
        # ---- truth integration with zero-order hold on actuator outputs --------------
        h = dt / cfg.substeps
        for _ in range(cfg.substeps):
            for i in range(3):
                ti = thr[i].step(float(np.clip(thr_d[i], cfg.throttle_min, 1.0)), h)
                pi = gimb[i][0].step(gim_d[i, 0], h)
                yi = gimb[i][1].step(gim_d[i, 1], h)
                T_B[i] = gimbaled_thrust(ti * cfg.T_engine * thrust_scale[i], pi, yi)
            if wind is not None:
                wind_now[0] = wind.step(h)
            x = rk4_step(lambda xx: rocket.derivatives(xx, T_B), x, h)
        m_dot_nom = np.sum([thr[i].x for i in range(3)]) * cfg.T_engine / (cfg.isp * G0)
        m_hat -= m_dot_nom * dt
        # ---- log --------------------------------------------------------------------------
        if k % log_every == 0 or k == n_steps - 1:
            dth = qlog(multiply(conjugate(x[7:11]), nav.q))
            log["t"].append(t + dt); log["p"].append(x[1:4].copy()); log["v"].append(x[4:7].copy())
            log["q"].append(x[7:11].copy()); log["w"].append(x[11:14].copy())
            log["p_hat"].append(nav.p.copy()); log["v_hat"].append(nav.v.copy())
            log["thr"].append([a.x for a in thr]); log["gimbal"].append([[g[0].x, g[1].x] for g in gimb])
            log["p_ref"].append(ref(t + dt)[0])
            log["nav_err"].append(np.r_[nav.p - x[1:4], nav.v - x[4:7], dth])
            log["nav_sig"].append(np.sqrt(np.diag(nav.P)[:9]))
            log["sat"].append(saturated)
    out = {k: np.array(v) for k, v in log.items()}
    # terminal metrics at the end of the reference (the catch time)
    m_, r_, v_, q_, w_ = x[0], x[1:4], x[4:7], x[7:11], x[11:14]
    tilt = np.degrees(np.arccos(np.clip(rotation_matrix(q_)[0, 0], -1, 1)))
    out["final"] = dict(pos_err=r_.tolist(), hor_err=float(np.linalg.norm(r_[1:])), vert_err=float(r_[0]),
                        vel=v_.tolist(), speed=float(np.linalg.norm(v_)), tilt_deg=float(tilt),
                        rate_deg=float(np.degrees(np.linalg.norm(w_))), prop_used=float(m0_true - m_),
                        nav_hor=float(np.linalg.norm(nav.p[1:] - r_[1:])),
                        nav_hor_sig=float(np.sqrt(nav.P[1, 1] + nav.P[2, 2])),
                        sat_frac=float(sat_count / n_steps), thr_min=float(np.min(out["thr"])))
    return out
