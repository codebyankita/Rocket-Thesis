"""Configuration of the closed-loop landing simulator (Chapter 16).

Every number carries a label: [P] primary source, [E] secondary, [A] assumption.
Defaults describe the last 25 s of a Super Heavy-class landing burn on the three
centre engines, ending at the catch point. The same object is what Chapter 19
disperses.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from nav.imu import HG1700, IMUSpec


@dataclass
class GNSSModel:
    sigma_corr: tuple = (0.02, 0.02, 0.02)   # m, 1 sigma per axis (Up, East, North), correlated part [A]
    tau: float = 30.0                         # s, correlation time [A]
    sigma_white: float = 0.005                # m, white part [A]
    sigma_vel: float = 0.03                   # m/s, white; RTK receiver spec [P]
    rate: float = 10.0                        # Hz [A]

    @staticmethod
    def rtk():
        """RTK with slowly varying multipath; total per-axis sigma about 2 cm [A]."""
        return GNSSModel()

    @staticmethod
    def sps():
        """Standard GPS: 8 m horizontal, 13 m vertical (95 %) [P]; mostly correlated, tau = 300 s [A]."""
        return GNSSModel(sigma_corr=(13 / 1.96, 8 / 2.45, 8 / 2.45), tau=300.0, sigma_white=0.3,
                         sigma_vel=0.05)


@dataclass
class SimConfig:
    # vehicle -----------------------------------------------------------------
    m_dry: float = 275_000.0          # kg, Block 1/2 empty mass [E]
    m_prop0: float = 80_000.0         # kg, propellant at the start of the segment [A]
    length: float = 71.0              # m [E]
    diameter: float = 9.0             # m [E]
    l_gimbal: float = 25.0            # m, CoM above the gimbal plane [A]
    r_center: float = 1.4             # m, radius of the three centre engines [A]
    T_engine: float = 2_452e3         # N, Raptor 3 nominal sea level [E]
    isp: float = 350.0                # s, Raptor 3 sea level [E]
    throttle_min: float = 0.40        # [E]
    throttle_tau: float = 0.10        # s, throttle response lag [A]
    gimbal_max: float = np.radians(15.0)   # [A]
    gimbal_rate: float = np.radians(30.0)  # [A]
    gimbal_tau: float = 0.05          # s [A]
    delay_steps: int = 3              # control steps of delay (30 ms at 100 Hz) [A]
    # aerodynamics and environment ------------------------------------------
    cd_axial: float = 1.2             # [A]
    cd_side: float = 1.0              # [A]
    x_cp: float = 10.0                # m, centre of pressure above the CoM [A]
    wind_steady: tuple = (0.0, 5.0, 0.0)    # m/s, Up, East, North [A]
    gust_sigma: float = 1.5           # m/s per axis [A]
    gust_tau: float = 5.0             # s [A]
    h_catch: float = 60.0             # m, catch point above the ground (altimeter offset) [A]
    # reference trajectory (same shape as Chapter 11) -------------------------
    # start nearly aligned with the airflow (small angle of attack) [A]
    p0: tuple = (1200.0, 150.0, 0.0)
    v0: tuple = (-110.0, -5.0, 0.0)
    a0: tuple = (8.0, 0.0, 0.0)
    T: float = 25.0
    # control ------------------------------------------------------------------
    wn_att: float = 1.0               # rad/s; Chapter 14 used 1.5, lowered here (Chapter 16) [A]
    zeta_att: float = 0.7
    wn_pos: float = 0.1               # rad/s, horizontal loop; limited by the tail-wag zero (Chapter 16) [A]
    zeta_pos: float = 0.7
    zeta_vert: float = 1.0
    wi_pos_frac: float = 0.15         # integral corner as a fraction of the loop bandwidth [A]
    wn_vert: float = 0.6              # rad/s, vertical loop (throttle; no tail-wag zero) [A]
    slew_max: float = np.radians(5.0) # rad/s, attitude-command slew limit [A]
    alpha_max: float = 0.15           # rad/s^2, angular-acceleration command limit [A]
    tilt_max: float = np.radians(10.0)   # [A]
    ff_tau: float = 0.2               # s, filter on the attitude-rate feedforward [A]
    dob_tau: float = 1.0              # s, disturbance-observer filter; 0 switches it off [A]
    ff_ref: float = 1.0               # feedforward of the reference attitude rate and acceleration
    ff_gain: float = 0.0              # 0 = no attitude-rate feedforward (destabilises, Section 16.4)
    # navigation -----------------------------------------------------------------
    imu: IMUSpec = HG1700
    gnss: GNSSModel = field(default_factory=GNSSModel.rtk)
    filter_gnss_bias: bool = True     # 18-state filter with GNSS bias states
    nav_truth: bool = False           # fly on the true state (navigation switched off)
    init_sigma: tuple = (2.0, 0.2, np.radians(0.5))   # [A]
    # dispersions (1 sigma) --------------------------------------------------------
    thrust_err: float = 0.01          # per-engine thrust scale [A]
    isp_err: float = 0.005            # [A]
    mass_err: float = 0.005           # initial mass knowledge [A]
    dispersions: bool = True
    # integration --------------------------------------------------------------------
    dt: float = 0.01                  # s, control, navigation and IMU rate (100 Hz)
    substeps: int = 8                 # RK4 truth steps per control step (800 Hz, 1.25 ms); chosen by gate 2 check V7

    @property
    def m0(self):
        return self.m_dry + self.m_prop0
