# Claims ledger: Chapter 14, Control and Actuation

Labels: P = primary source, E = secondary (encyclopedia, with its own cited sources), M = our model result, A = our assumption. Checked 2026-10-28.

## Sourced facts

| Claim | Label | Source |
|---|---|---|
| Super Heavy: 33 Raptors; inner 13 gimbal; landing on the inner 3 | E | Wikipedia "SpaceX Super Heavy" (cites NASASpaceflight 2024, SpaceX 2024) |
| Block 1/2 empty mass 275 t; height 71 m; diameter 9 m | E | Wikipedia "SpaceX Super Heavy" (infobox) |
| Gimbal actuation moved from hydraulic to electric | E | Wikipedia, citing SpaceX (Feb 2025); timing ambiguous on the page |
| Block 3: three larger grid fins, electrically actuated, integrated with catch points | E | Wikipedia, citing SpaceX (Aug 2025) |
| Cold-gas thrusters fed with residual ullage gas | E | Wikipedia, citing NASASpaceflight |
| Raptor 3 nominal sea-level thrust 250 tf (2.45 MN) | E | Wikipedia "SpaceX Raptor", citing SpaceX (May 2026) |
| Raptor throttle 40 to 100 % | E | Wikipedia "SpaceX Raptor" infobox (family, not version-specific) |
| Falcon 9: four titanium grid fins since 2017, closed-loop hydraulics, replaced shielded aluminium | P | Spaceflight Now, 25 June 2017 (Musk quotes) |
| Falcon 9 flips with "pulses from cold gas thrusters"; final burn on the centre engine | P | Spaceflight Now, 16 Sep 2020 |
| Grid-fin normal force drops in transonic flow because cells choke | E | Hiroshima and Tatsumi, ICAS 2004 |
| SLS autopilot: PID with quaternion and rate commands, bending filters, scheduled gains, weighted least-squares allocator | P | Wall, Orr, VanZwieten, AAS GNC 2014 (slides, NTRS 20140008748) |
| Launch-vehicle margin best practice: 6 dB / 30° rigid body undispersed; 3 dB / 20° dispersed; 12 dB gain-stabilised flex | P | NESC Technical Bulletin 22-05 (2022) |
| Control allocation survey | P (title, pages) | Johansen and Fossen, Automatica 2013, pp. 1087-1103 |
| Inner/outer loop separation, margins, anti-windup | E | Åström and Murray, Feedback Systems, 2nd ed. |

## Not found

- Raptor gimbal range, gimbal rate and actuator bandwidth.
- Super Heavy grid-fin area, aerodynamic coefficients and deflection limits.
- Super Heavy cold-gas thruster size.
- Super Heavy descent trajectory (speed at landing-burn start).
- Positions of the inner 13 engines.

## Assumptions

| Assumption | Value |
|---|---|
| Propellant near the catch | 25 t (makes 3 engines at 40 % ≈ hover; this result depends on it) |
| CoM above gimbal plane; fins above CoM | 25 m; 43 m |
| Gimbal limit, rate, lag; loop delay | 15°, 30°/s, 50 ms; 30 ms |
| PID design | ω_n = 1.5 rad/s, ζ = 0.7, ω_i = 0.2 ω_n |
| Grid fins | 20 m² each, C_Nα = 2/rad, 20° limit, two fins in pitch, 40 % transonic loss |
| Descent | drag-only, Cd 1.2, from 40 km at 900 m/s; illustrative |
| RCS | 2 thrusters × 2 kN |
| Engine layout | 3 on a 1.4 m circle, 10 on a 3.4 m circle |
| Allocation weights | side forces 0.05, others 1 |
| CoM offset disturbance | 0.10 m |

## Model results

All are macros in `thesis/ch14/ch14_numbers.tex` (prefix `\Nc`), with a JSON copy in `thesis/ch14/figures/out/`.
