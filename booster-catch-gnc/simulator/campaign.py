"""Catch-campaign simulator (Chapters 18 and 19).

Implements, exactly as frozen in docs/preregistration.md (v1.0, 2026-10-28):
  * the dispersion model (Section 4),
  * common random numbers: world draws from default_rng([seed, 0]) and sensor noise from
    default_rng([seed, 1]) (Section 5), so a seed gives the same world to every guidance law,
  * the arm-closing trigger and the catch definition (Section 2).

Architecture (Chapter 16, unchanged below guidance):
  truth (simulator/fasttruth.py, RK4 at 1.6 kHz)  <- actuators <- allocation <- attitude PID
  sensors (IMU 100 Hz, RTK GNSS 10 Hz, altimeter 20 Hz) -> 18-state ESKF
  GUIDANCE (this is the only part that differs between methods):
      a reference trajectory (p, v, a) plus a translation tracker (PID + disturbance
      observer) that turns it into a thrust-acceleration command.

Frames. Simulation: Up, East, North (UEN), body x = booster axis. Tower frame of Chapter 17:
x = East (along the arms, away from the tower, which stands to the west of the catch point),
y = North (across the arms), z = Up. The pins point along body z (North when upright).
The simulation origin is the centre of mass when the pins rest on the rails, upright:
tower position = (E, N, U - l_pin).
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from capture.envelope import CONSTRAINTS, Geometry, margins
from control.allocation import W_ATT, effectiveness
from control.attitude import pid_gains
from nav.eskf_gnss_bias import ESKF
from nav.imu import IMUErrors
from nav.ins_gnss import attitude_from_thrust, qexp, qlog
from sim.constants import G0
from sim.quaternion import conjugate, multiply, rotation_matrix, skew
from sim.rigid_body import cylinder_inertia
from simulator import fasttruth as ft
from simulator.config import SimConfig

G_I = np.array([-G0, 0.0, 0.0])
M_T = np.array([[0.0, 1, 0], [0, 0, 1], [1, 0, 0]])     # UEN -> tower (E, N, U)
P_B = M_T.T                                            # envelope body axes -> simulation body axes


@dataclass(frozen=True)
class Dispersions:
    """Pre-registration Section 4 (1 sigma unless stated)."""
    wind_max: float = 10.0                 # m/s, steady horizontal wind speed ~ U(0, wind_max)
    start_pos: tuple = (10.0, 20.0, 20.0)  # m, Up, East, North
    start_vel: float = 2.0                 # m/s per axis
    start_tilt_deg: float = 1.0            # per tilt axis
    start_roll_deg: float = 1.0
    start_rate_deg: float = 0.2            # deg/s per axis
    cd_axial_rel: float = 0.10
    cd_side_rel: float = 0.20
    x_cp_sigma: float = 2.0                # m
    wind_fixed: float | None = None        # secondary condition: fixed wind speed (m/s), random direction


@dataclass
class World:
    thrust_scale: np.ndarray
    isp: float
    m0: float
    wind: np.ndarray
    p0: np.ndarray
    v0: np.ndarray
    q0: np.ndarray
    w0: np.ndarray
    cd_axial: float
    cd_side: float
    x_cp: float
    gust0: np.ndarray


def draw_world(cfg: SimConfig, d: Dispersions, rng) -> World:
    """All world draws, in a fixed order, from the world stream."""
    thrust_scale = 1 + rng.normal(0, cfg.thrust_err, 3)
    isp = cfg.isp * (1 + rng.normal(0, cfg.isp_err))
    m0 = cfg.m0 * (1 + rng.normal(0, cfg.mass_err))
    spd = rng.uniform(0, d.wind_max)
    if d.wind_fixed is not None:
        spd = d.wind_fixed
    az = rng.uniform(0, 2 * np.pi)
    wind = np.array([0.0, spd * np.cos(az), spd * np.sin(az)])
    p0 = np.array(cfg.p0) + rng.normal(0, 1, 3) * np.array(d.start_pos)
    v0 = np.array(cfg.v0) + rng.normal(0, d.start_vel, 3)
    tilt = np.radians(d.start_tilt_deg) * rng.normal(0, 1, 2)
    roll = np.radians(d.start_roll_deg) * rng.normal()
    q_nom = attitude_from_thrust(np.array(cfg.a0) - G_I)
    q0 = multiply(q_nom, qexp(np.array([roll, tilt[0], tilt[1]])))
    w0 = np.radians(d.start_rate_deg) * rng.normal(0, 1, 3)
    cd_axial = cfg.cd_axial * (1 + rng.normal(0, d.cd_axial_rel))
    cd_side = cfg.cd_side * (1 + rng.normal(0, d.cd_side_rel))
    x_cp = cfg.x_cp + rng.normal(0, d.x_cp_sigma)
    gust0 = rng.normal(0, cfg.gust_sigma, 3) * np.array([0.3, 1, 1])
    return World(thrust_scale, isp, m0, wind, p0, v0, q0, w0, cd_axial, cd_side, x_cp, gust0)


# ---- tower-frame mapping ----------------------------------------------------------------
def to_tower(p, v, q, w_B, geom: Geometry):
    """Simulation state -> envelope inputs (p, v, R, w) in the tower frame."""
    C = rotation_matrix(q)
    pt = M_T @ p - np.array([0.0, 0.0, geom.l_pin])
    vt = M_T @ v
    R = M_T @ C @ P_B
    wt = M_T @ (C @ w_B)
    return pt, vt, R, wt


def envelope_margins(p, v, q, w_B, geom: Geometry):
    pt, vt, R, wt = to_tower(p, v, q, w_B, geom)
    m = margins(geom, pt[None], vt[None], R[None], wt[None])
    return {k: float(m[k][0]) for k in CONSTRAINTS}


# ---- translation tracker (part of each guidance law; gains tuned per method) -----------
@dataclass
class TrackGains:
    wn_pos: float = 0.1
    zeta_pos: float = 0.7
    wi_frac: float = 0.15
    wn_vert: float = 0.6
    zeta_vert: float = 1.0
    dob_tau: float = 1.0
    tilt_max_deg: float = 10.0
    fb_scale: float = 1.0        # 0 = no position feedback: the plan's thrust is flown open-loop between
                                 # replans (pure MPC); the observer estimate is still removed


class Tracker:
    """Chapter 16 tracking law: a = a_ref + Kp e_p + Kd e_v + Ki int(e_p) - d_hat."""

    def __init__(self, g: TrackGains):
        self.g = g
        gh = pid_gains(1.0, g.wn_pos, g.zeta_pos, wi=g.wi_frac * g.wn_pos)
        gv = pid_gains(1.0, g.wn_vert, g.zeta_vert, wi=g.wi_frac * g.wn_vert)
        self.kp, self.kd, self.ki = (np.array([gv[i], gh[i], gh[i]]) for i in range(3))
        self.integ = np.zeros(3)
        self.d_hat = np.zeros(3)
        self.tan_tilt = np.tan(np.radians(g.tilt_max_deg))

    def update_dob(self, a_meas, a_eng, dt):
        if self.g.dob_tau > 0:
            self.d_hat += (dt / (dt + self.g.dob_tau)) * ((a_meas - a_eng) - self.d_hat)

    def command(self, p_r, v_r, a_r, p_h, v_h, m_hat, dt):
        e_p = p_r - p_h
        fb = self.kp * e_p + self.kd * (v_r - v_h) + self.ki * self.integ
        a_cmd = a_r + self.g.fb_scale * fb - self.d_hat
        F = m_hat * (a_cmd - G_I)
        up, lat = F[0], np.linalg.norm(F[1:])
        if lat > self.tan_tilt * max(up, 1.0):
            F[1:] *= self.tan_tilt * max(up, 1.0) / lat
        else:
            self.integ += e_p * dt
        return F


# ---- guidance interface ----------------------------------------------------------------------
@dataclass
class Est:
    t: float
    p: np.ndarray
    v: np.ndarray
    q: np.ndarray
    w: np.ndarray
    m: float
    d: np.ndarray          # disturbance-acceleration estimate (tracker DOB)


class Guidance:
    """Base class. Subclasses set self.track (TrackGains) and implement update/ref."""
    name = "base"

    def __init__(self, track: TrackGains):
        self.track = track
        self.n_solves = 0
        self.n_fail = 0
        self.solve_times: list = []

    def start(self, ctx: dict, est: Est):
        self.ctx = ctx

    def update(self, est: Est):
        """Called every control step before ref(); may replan."""

    def ref(self, t: float):
        """(p_r, v_r, a_r): kinematic reference acceleration (includes gravity and the
        disturbance the plan expects)."""
        raise NotImplementedError

    def att_ref(self, t: float):
        """Optional planned attitude (q_plan, planned thrust direction in the inertial frame). A
        guidance law that plans attitude (6-DoF) returns it; the attitude command is then the planned
        attitude, rotated by the small rotation that takes the planned thrust direction to the
        tracker's thrust command. Default None: attitude command = thrust direction (3-DoF laws)."""
        return None

    def att_ff(self, t: float, d_hat: np.ndarray):
        """Reference attitude for rate/acceleration feedforward; default: from the reference."""
        return attitude_from_thrust(self.ref(t)[2] - G_I - d_hat)


# ---- the flight ------------------------------------------------------------------------------
@dataclass
class CampaignConfig:
    sim: SimConfig = field(default_factory=SimConfig)
    disp: Dispersions = field(default_factory=Dispersions)
    geom: Geometry = field(default_factory=Geometry)
    window: tuple = (-5.0, 5.0)        # trigger window about the reference catch time T
    trigger_margin: float = 0.05


def run_catch(cc: CampaignConfig, guidance: Guidance, seed: int, log_every: int = 0) -> dict:
    cfg, geom = cc.sim, cc.geom
    rng_w = np.random.default_rng([seed, 0])
    rng_s = np.random.default_rng([seed, 1])
    W = draw_world(cfg, cc.disp, rng_w)
    dt, T = cfg.dt, cfg.T
    t_end = T + cc.window[1]
    n_steps = int(round(t_end / dt))
    k_win = int(round((T + cc.window[0]) / dt))

    # vehicle
    ang = np.radians([90.0, 210.0, 330.0])
    yz = np.c_[cfg.r_center * np.cos(ang), cfg.r_center * np.sin(ang)]
    eng = np.c_[np.full(3, -cfg.l_gimbal), yz]
    J = cylinder_inertia(cfg.m0, cfg.diameter / 2, cfg.length)
    Jinv = np.linalg.inv(J)
    Jd = np.diag(J)
    ap = np.array([W.cd_axial, W.cd_side, W.x_cp, np.pi * (cfg.diameter / 2) ** 2, cfg.length * cfg.diameter,
                   cfg.h_catch])
    gust = W.gust0.copy()
    gust_phi = np.exp(-(dt / cfg.substeps) / cfg.gust_tau)
    x = np.concatenate(([W.m0], W.p0, W.v0, W.q0, W.w0))

    # sensors and navigation (sensor stream)
    imu = IMUErrors(cfg.imu, rng_s)
    gm = cfg.gnss
    sc = np.array(gm.sigma_corr)
    e_g = rng_s.normal(0, 1, 3) * sc
    phi_g = np.exp(-1 / (gm.rate * gm.tau))
    k_g = int(round(1 / (gm.rate * dt)))
    k_a = int(round(1 / (20.0 * dt)))
    sp_, sv_, sth_ = cfg.init_sigma
    nav = ESKF(cfg.imu, W.p0 + rng_s.normal(0, sp_, 3), W.v0 + rng_s.normal(0, sv_, 3),
               multiply(W.q0, qexp(rng_s.normal(0, sth_, 3))), init_sigma=cfg.init_sigma,
               gnss_bias=(float(np.sqrt(np.mean(np.square(gm.sigma_corr)))), gm.tau))
    r_white = gm.sigma_white

    # attitude loop and allocation (common, Chapter 16 values)
    Bm = effectiveness(yz, cfg.l_gimbal)
    kp, kd, ki = pid_gains(1.0, cfg.wn_att, cfg.zeta_att, wi=0.2 * cfg.wn_att)
    rows = np.diag(W_ATT) >= 0.5
    S = np.diag([cfg.T_engine] * 3 + [cfg.T_engine * 25.0] * 3)
    Sinv = np.linalg.inv(S)[rows][:, rows]
    Apinv = np.linalg.pinv(Sinv @ Bm[rows])
    tan_d = np.tan(cfg.gimbal_max)
    integ_att = np.zeros(3)

    thr0 = np.linalg.norm(np.array(cfg.a0) - G_I) * cfg.m0 / (3 * cfg.T_engine)
    act = np.r_[np.full(3, thr0), np.zeros(6)]
    TB = np.array([ft.gimbaled(thr0 * cfg.T_engine * W.thrust_scale[i], 0.0, 0.0) for i in range(3)])
    cmd_buf = deque([(np.full(3, thr0), np.zeros((3, 2)))] * cfg.delay_steps)
    m_hat = cfg.m0
    q_des_prev = None
    tr = Tracker(guidance.track)
    ctx = dict(cfg=cfg, geom=geom, T=T, T_engine=cfg.T_engine, isp=cfg.isp, J=J, l_gimbal=cfg.l_gimbal,
               n_eng=3, thr_min=cfg.throttle_min, gimbal_max=cfg.gimbal_max)
    guidance.start(ctx, Est(0.0, nav.p.copy(), nav.v.copy(), nav.q.copy(), np.zeros(3), m_hat, tr.d_hat.copy()))

    log = {k: [] for k in ("t", "p", "v", "q", "w", "p_ref", "thr", "d_hat", "p_hat")} if log_every else None
    out = dict(caught=False, aborted=True, t_trigger=np.nan, seed=seed, guidance=guidance.name)
    best_true = -np.inf
    h_sub = cfg.substeps
    for k in range(n_steps):
        t = k * dt
        # sensors
        Fa, _ = ft.aero_force(x, W.wind + gust, ap)
        f_B = (TB.sum(axis=0) + Fa) / x[0]
        fm, wm = imu.measure(f_B, x[11:14])
        nav.propagate(fm, wm, dt)
        if k % k_g == 0 and k > 0:
            e_g = phi_g * e_g + np.sqrt(1 - phi_g**2) * rng_s.normal(0, 1, 3) * sc
            zp = x[1:4] + e_g + rng_s.normal(0, gm.sigma_white, 3)
            zv = x[4:7] + rng_s.normal(0, gm.sigma_vel, 3)
            nav.gnss_pos(zp, r_white)
            nav.gnss_vel(zv, gm.sigma_vel)
        if k % k_a == 0 and k > 0:
            h = x[1] + cfg.h_catch
            sa = max(0.23, 0.01 * h)
            nav.altimeter(h + rng_s.normal(0, sa), cfg.h_catch, sa)
        p_h, v_h, q_h, w_h = nav.p, nav.v, nav.q, wm - nav.bg

        # arm-closing trigger (estimated state), then catch check (true state)
        if k >= k_win:
            mt_now = envelope_margins(x[1:4], x[4:7], x[7:11], x[11:14], geom)    # diagnostic only
            best_true = max(best_true, min(mt_now.values()))
            me = envelope_margins(p_h, v_h, q_h, w_h, geom)
            if min(me.values()) >= cc.trigger_margin:
                mt = envelope_margins(x[1:4], x[4:7], x[7:11], x[11:14], geom)
                out.update(aborted=False, t_trigger=t, caught=bool(min(mt.values()) >= 0.0),
                           margins_true=mt, margins_est=me)
                break

        # disturbance observer and guidance
        C_h = rotation_matrix(q_h)
        tr.update_dob(C_h @ (fm - nav.ba) + G_I, C_h @ TB.sum(axis=0) / m_hat + G_I, dt)
        est = Est(t, p_h.copy(), v_h.copy(), q_h.copy(), w_h.copy(), m_hat, tr.d_hat.copy())
        guidance.update(est)
        p_r, v_r, a_r = guidance.ref(t)
        F_cmd = tr.command(p_r, v_r, a_r, p_h, v_h, m_hat, dt)
        Fmag = np.linalg.norm(F_cmd)
        ar = guidance.att_ref(t)
        if ar is None:
            q_des = attitude_from_thrust(F_cmd)
        else:
            q_plan, f_dir = ar
            fc = F_cmd / Fmag
            ax = np.cross(f_dir, fc)
            s_ = np.linalg.norm(ax)
            if s_ > 1e-12:
                ang_ = np.arctan2(s_, f_dir @ fc)
                dq = np.r_[np.cos(ang_ / 2), np.sin(ang_ / 2) * ax / s_]
                q_des = multiply(dq, q_plan)       # inertial-frame correction applied to the planned attitude
            else:
                q_des = q_plan
        if q_des_prev is not None:
            step = qlog(multiply(conjugate(q_des_prev), q_des))
            ns = np.linalg.norm(step)
            if ns > cfg.slew_max * dt:
                q_des = multiply(q_des_prev, qexp(step * cfg.slew_max * dt / ns))
        q_des_prev = q_des

        # attitude PID with reference feedforward (Chapter 16)
        e_att = qlog(multiply(conjugate(q_des), q_h))
        hh = 0.01
        qa = guidance.att_ff(t, tr.d_hat)
        qb = guidance.att_ff(t + hh, tr.d_hat)
        qc = guidance.att_ff(t + 2 * hh, tr.d_hat)
        w0r = qlog(multiply(conjugate(qa), qb)) / hh
        w1r = qlog(multiply(conjugate(qb), qc)) / hh
        al_r = (w1r - w0r) / hh
        alpha = cfg.ff_ref * al_r - (kp * e_att + kd * (w_h - cfg.ff_ref * w0r) + ki * integ_att)
        na = np.linalg.norm(alpha)
        if na > cfg.alpha_max:
            alpha *= cfg.alpha_max / na
        M_cmd = Jd * alpha + skew(w_h) @ (J @ w_h)
        dvec = np.array([Fmag, 0, 0, M_cmd[0], M_cmd[1], M_cmd[2]])
        xa = Apinv @ (Sinv @ dvec[rows])
        u = np.clip(xa[:3], cfg.throttle_min * cfg.T_engine, cfg.T_engine)
        vv = np.clip(xa[3:6], -tan_d * u, tan_d * u)
        ww = np.clip(xa[6:9], -tan_d * u, tan_d * u)
        M_got = (Bm @ np.r_[u, vv, ww])[3:]
        if np.linalg.norm(M_got - M_cmd) <= 0.1 * np.linalg.norm(M_cmd) + 1e3:
            integ_att += e_att * dt
        thr_cmd = np.sqrt(u**2 + vv**2 + ww**2) / cfg.T_engine
        gim_cmd = np.c_[np.arctan2(ww, u), np.arctan2(vv, u)]
        cmd_buf.append((thr_cmd, gim_cmd))
        thr_d, gim_d = cmd_buf.popleft()

        # truth
        noise = rng_w.normal(size=(h_sub, 3))
        x, TB = ft.control_step(x, act, thr_d, gim_d, eng, J, Jinv, W.isp, cfg.T_engine, W.thrust_scale,
                                cfg.throttle_min, cfg.throttle_tau, cfg.gimbal_tau, cfg.gimbal_max,
                                cfg.gimbal_rate, W.wind, gust, noise, gust_phi, cfg.gust_sigma, ap,
                                h_sub, dt)
        m_hat -= act[:3].sum() * cfg.T_engine / (cfg.isp * G0) * dt
        if log is not None and k % log_every == 0:
            log["t"].append(t + dt); log["p"].append(x[1:4].copy()); log["v"].append(x[4:7].copy())
            log["q"].append(x[7:11].copy()); log["w"].append(x[11:14].copy()); log["p_ref"].append(p_r.copy())
            log["thr"].append(act[:3].copy()); log["d_hat"].append(tr.d_hat.copy()); log["p_hat"].append(nav.p.copy())
        if not np.all(np.isfinite(x)):
            out["error"] = "non-finite state"
            break

    if out["aborted"]:
        out["margins_true"] = envelope_margins(x[1:4], x[4:7], x[7:11], x[11:14], geom)
    out.update(prop_used=float(W.m0 - x[0]), best_true_margin=float(best_true), wind=float(np.linalg.norm(W.wind)),
               final_p=x[1:4].tolist(), final_v=x[4:7].tolist(),
               tilt_deg=float(np.degrees(np.arccos(np.clip(rotation_matrix(x[7:11])[0, 0], -1, 1)))),
               n_solves=guidance.n_solves, n_fail=guidance.n_fail,
               solve_med=float(np.median(guidance.solve_times)) if guidance.solve_times else 0.0,
               solve_p99=float(np.percentile(guidance.solve_times, 99)) if guidance.solve_times else 0.0)
    if log is not None:
        out["log"] = {k: np.array(v) for k, v in log.items()}
    return out
