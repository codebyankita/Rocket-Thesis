# Claims ledger: Chapter 9, Systems and Control Basics

| Claim | Label | Source |
|---|---|---|
| State-space form, eigenvalue stability, gain/phase margin | P | Astrom and Murray, Feedback Systems, 2nd ed. 2021 |
| Launch-vehicle margin practice 6 dB / 30 deg | P | NESC Technical Bulletin 22-05 (2022) |
| LQR gain K = R^-1 B^T P, algebraic Riccati equation | P | Anderson and Moore, Optimal Control: Linear Quadratic Methods |
| MPC formulation | P | Rawlings, Mayne, Diehl 2017 |
| Raptor 3 thrust 2452 kN, throttle 40-100 % | E | Wikipedia "SpaceX Raptor" (Chapter 3 ledger) |

Model results (make_ch09.py, out/ch09_results.json): thrust acceleration range 9.20 to 22.99 m/s^2 at 320 t; maximum downward acceleration 0.61 m/s^2; PID without anti-windup undershoots 3.1 m, with anti-windup 1.0 m; LQR settles in 5.3 s; MPC no undershoot, median solve about 5 ms.

Assumptions: mass 320 t, throttle lag 0.1 s, start 15 m above at -3 m/s, 1 m/s^2 disturbance from 12 s, all gains and weights.
