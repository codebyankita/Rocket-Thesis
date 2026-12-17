# Claims ledger: Chapter 16, Simulator Design and Validation

Labels: P = primary source, E = secondary, M = our model result, A = assumption. Checked 2026-10-28.

## Sourced facts

| Claim | Label | Source |
|---|---|---|
| NASA 6-DoF check-cases: atmospheric and orbital cases, seven simulation tools, compared by over-plotting; data at NESC Academy | P | Murri, Jackson, Shelton 2015, NASA/TM-2015-218675 (NTRS 20150001263) |
| Check-case brick: 8 × 4 × 2.25 in, mass 0.155404754 slug, Ixx 0.001894220, Iyy 0.006211019, Izz 0.007194665 slug ft² | P | same, Vol. II, Tables 4 and 5 |
| Basilisk: modular astrodynamics framework; JAIS 17(9):496-507, 2020 | P | Kenneally, Piggott, Schaub 2020, DOI 10.2514/1.I010762 |
| Basilisk version used | M | pip package bsk 2.12.1 |
| Slender-body normal force = potential-theory crossflow + semi-empirical viscous-separation crossflow | P | Jorgensen 1977, NASA TR R-474 (abstract) |
| A loop cannot be much faster than about half of a right-half-plane zero | E | Åström and Murray, Feedback Systems |
| Vehicle numbers | E | see Chapter 14 ledger |

| Atmospheric case 2 data: five tools (sim 01, 02, 04, 05, 06), initial body rates 10/20/30 deg/s, 30 s; body rates from Atmos_02_TumblingBrickNoDamping.zip | P | NESC Academy case page acc02; copied at 1 s spacing to data/nasa_checkcases/atmos02_body_rates_1s.txt, checksum matched |
| V6 result: ours vs tools 01/04 ~1e-12 rad/s; vs 05 8.7e-7; vs 02 2.16e-5; vs 06 8.28e-5 (tolerance 1e-4); NASA inter-tool spread 8.28e-5 | M | thesis/ch16/figures/v6_nasa.py, out/gate2_v6.json |

## Not done

- Full-resolution (0.01 s) NASA files are not stored in the repository: the zip could not be saved to disk from the browser. Only the 1 s body-rate extract is stored. Attitude (Euler angles) was not compared.

## Assumptions (main ones; full list in simulator/config.py)

| Item | Value |
|---|---|
| Segment | last 25 s; start 1200 m up, 150 m east, −110 / −5 m/s |
| Propellant at segment start | 80 t (catch mass ≈ 320 t, hover throttle ≈ 43 %) |
| Aerodynamics | axial Cd 1.2; slender body + crossflow Cdc 1.0; CP 10 m above CoM |
| Wind | 5 m/s steady, gusts σ 1.5 m/s, τ 5 s (vertical gusts 0.3×) |
| RTK GNSS | correlated σ 2 cm, τ 30 s; white 0.5 cm; velocity 0.03 m/s; 10 Hz |
| SPS GNSS | correlated from 8 m / 13 m (95 %), τ 300 s; white 0.3 m |
| Control | attitude ωn 1.0 rad/s; horizontal 0.1; vertical 0.6; tilt limit 10°; slew 5°/s; α limit 0.15 rad/s² |
| Disturbance observer | 1 s low-pass |
| Dispersions | thrust 1 % per engine, Isp 0.5 %, mass 0.5 % (1σ) |
| Truth integration | RK4, 8 substeps per 10 ms (chosen by V7) |
| Allocation | pseudo-inverse + clipping at 100 Hz (QP too slow for Monte Carlo in Python) |

## Model results

Macros in `thesis/ch16/ch16_numbers.tex` (prefix `\Ns`); gate 2 report `thesis/ch16/figures/out/gate2_report.json`; Monte Carlo `ch16_mc.json`, `ch16_mc_stats.json`.
