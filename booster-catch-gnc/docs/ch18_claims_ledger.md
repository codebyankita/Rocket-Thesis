# Claims ledger: Chapter 18, Guidance for the Catch

Labels: P = primary source, E = secondary, M = our model result, A = assumption. Checked 2026-10-29.

## Sourced facts

| Claim | Label | Source |
|---|---|---|
| Lossless convexification of the minimum-thrust bound | P | Acikmese and Ploen 2007; Malyuta et al. 2021 (Chapter 13) |
| 6-DoF SCvx model, virtual control, trust region, exact ZOH discretisation | P | Szmuk and Acikmese 2018 (Chapter 13) |
| Flight 5: near hover, sideways slide; booster would divert to a sea splashdown if the catch was aborted early | E | Wikipedia "Starship flight test 5"; Weber, NASASpaceFlight 2024-10-12 (Chapter 17 ledger) |
| Prior open-source catch work uses 3-DoF convex MPC with a position/velocity box | P | DionisMuzenitov starship-catch-sim ADR-007; Aidenn8 booster-catch-guidance (lit search 2026-10-27) |

## Model results (thesis/ch18/tuning/*, thesis/ch18/figures/make_ch18.py, lessons.py)

Filled from the generated JSON files; see `thesis/ch18/figures/out/ch18_numbers_full.json` and `ch18_lessons.json`. All tuning-set numbers are biased upward by selection and are not the comparison.

| Claim | Label | Source |
|---|---|---|
| Selected configs: C #9, B #4, S #25 of 30 each | M | thesis/ch18/tuning/*_selected.json |
| Tuning-set catch: C 45.5 %, B 36.0 %, S 61.5 %; aborts 52 / 64 / 38.5 %; propellant 38.3 / 38.4 / 35.5 t | M | make_ch18.py |
| Most misses: trigger never fires; the along-arm pin position limit (pins on rails, x) is closest (C 91 %, B 94 %, S 52 % of misses) | M | make_ch18.py |
| S selected config is an outlier (second best < half) | M | fig18_tuning |
| Solve times: B median 6.6 ms / max p99 202 ms; S 213 ms / 4475 ms; S solver failures 34 | M | tuning logs |
| Lessons on 12 dev seeds: findings 1, 2, 4 reproduce; finding 3 (planning gimbal) does not | M | lessons.py |

## Assumptions

- All method parameters and search ranges in `thesis/ch18/tune.py` (SPACE, TRACK).
- The common inner loop (attitude PID, allocation) keeps its Chapter 16 values.
- Fixed final time T_arr for every method; arm-closing window and trigger as pre-registered.
- Roll-torque bound of S: 0.2 x total maximum thrust (N m) [A].
- Engine-out, divert decision, tower keep-out: not modelled.
- Engine-out arithmetic: two Raptor 3 at full thrust 4.9 MN vs weight about 3.2 MN near the catch (Chapter 14 numbers).
