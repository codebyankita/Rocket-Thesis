# Chapter 11 plan: Navigation and State Estimation

Status: **adopted with the recommended defaults and written as Chapter 11 draft v0.1** (2026-10-27). Label: Core, writing phase 1.

**Why this chapter matters for the research question:** the research question names "navigation uncertainties". This chapter turns that phrase into numbers, an error model that Chapters 16 and 19 will use. The guidance flies on the *estimated* state, so the catch can only be as precise as the navigation.

## Research done (sources verified 2026-10-27)

| Fact | Value | Label | Source |
|---|---|---|---|
| GPS SPS accuracy, global average, 95% | ≤ 8 m horizontal, ≤ 13 m vertical | P | gps.gov, 2020 SPS Performance Standard |
| GNSS receiver (NovAtel OEM7720), RMS | 1.2 m single point L1/L2; 1 cm + 1 ppm RTK; velocity < 0.03 m/s; up to 100 Hz | P | product sheet |
| Tactical IMU (Honeywell HG1700-AG58) | gyro bias 1.0 °/h, ARW 0.125 °/√h; accel bias 1.0 mg, VRW 0.02 m/s/√h; 100 Hz | P | NovAtel docs |
| IMU grades (strategic to consumer) | table of bias ranges | E | El-Sheimy and Youssef 2020, *Satellite Navigation* 1:2 |
| Radar altimeter, typical | ±1.5 to 3 ft below 100 ft; ±2 to 3% at 100 to 500 ft; 10 to 60 Hz | P | Frick (Honeywell), AVSI, 2021 |
| Falcon 9 landing dispersion | 10 m or better (drone ship); 30 m or better (Cape) | P | Blackmore, NAE *Frontiers of Engineering* 2016 (published 2017) |
| Kalman filter | original paper | P | Kalman 1960, *J. Basic Eng.* 82:35-45 |
| From Kalman to the practical EKF | history (NASA Ames) | P | McGee and Schmidt 1985, NASA TM-86847 |
| Quaternion error-state (multiplicative) EKF | method | P | Markley and Bauer 2002, NASA NTRS 20020060647; Solà 2017 |
| Allan variance for IMU noise | method | E | Hou 2004, MSc thesis, University of Calgary |

**Not public:** the navigation sensors of Super Heavy, and how the booster measures its position relative to the tower. We will model a tower-referenced RTK GNSS plus IMU plus radar altimeter, and label it **[A]**.

## Sections and figures

**In plain words.** Walking in a dark room by counting steps (dead reckoning) drifts. A glance at a lamp (GNSS) resets you. A Kalman filter is the rule for how much to trust each one.

**11.1 Sensors: IMU, GNSS, radar altimeter, and their errors.** Error types: bias, scale factor, white noise (random walk), bias instability. Grade table. GNSS accuracy: standard, RTK, velocity. The radar altimeter. What is public about Falcon 9.
- Fig 11.1 *(Matplotlib)*: Allan deviation of a simulated HG1700-class gyro and accelerometer. The −1/2 slope gives the random walk; the flat bottom gives the bias instability. A unit test checks that we recover the input values.

**11.2 Dead reckoning and drift.** Simple drift laws: accelerometer bias gives ½ b t²; gyro bias tilts the thrust and gives about (1/6) g ε t³. Worked example: a 60 s return with tactical and consumer IMUs.
- Fig 11.2 *(Matplotlib)*: position drift versus time for three IMU grades, Monte Carlo plus the formulas.

**11.3 Kalman and extended Kalman filters.** Derivation in plain steps: predict, then update. Joseph form. Consistency checks (NEES and NIS). EKF linearisation. Why a quaternion needs an error-state filter.
- Fig 11.3 *(Matplotlib)*: 1-D falling booster with a radar altimeter; estimate, truth and 3σ band.
- Fig 11.4 *(Matplotlib)*: NEES over 100 runs inside the chi-square bounds, and a mistuned filter outside them.

**11.4 IMU and GNSS fusion.** Loosely coupled, 15-state error-state EKF: position, velocity, attitude error, accelerometer bias, gyro bias. Flown on a landing-burn trajectory. Cases: standard GNSS vs RTK; a GNSS outage near the ground [A]; radar-altimeter aiding.
- Fig 11.5 *(TikZ)*: block diagram of the loosely coupled filter.
- Fig 11.6 *(Matplotlib)*: estimation errors with 3σ bands.
- Fig 11.7 *(Matplotlib)*: effect of a last-seconds GNSS outage, with and without the altimeter.

**11.5 Error budget: from estimation error to catch error.** Guidance acts on the estimate, so catch error ≥ estimation error at the catch. RSS budget table: which sensor term dominates. Comparison with the catch envelopes found in the literature search (1 m vs 10 m).
- Fig 11.8 *(Matplotlib)*: 3σ position and velocity error at the catch for each sensor set, with the envelope limits.

**Output for later chapters:** a navigation-error model, with a parameter table in Appendix B, used by the Chapter 16 simulator and the Chapter 19 Monte Carlo.

**Try it yourself:** 5 exercises.

## Assumptions [A]

- Flat, non-rotating frame, as in Chapter 10. The INS mechanisation ignores Earth rate and Coriolis.
- No lever arm between the IMU and the antenna.
- GNSS errors are white. Real errors are time-correlated; we state this, and run one sensitivity case with correlated error.
- The booster is fixed to the tower via an RTK base station at the tower.

## Code and tests

- New code: `nav/imu.py`, `nav/kalman.py`, `nav/ins_gnss.py`; `thesis/ch11/figures/make_ch11.py`.
- New tests: Allan slopes recover the inputs within 10%; the drift simulation matches the formulas; NEES stays inside the 95% chi-square bounds for a correctly tuned filter.
- Claims ledger and Reviewer-2 note.

**Expected length:** 18 to 22 pages.
