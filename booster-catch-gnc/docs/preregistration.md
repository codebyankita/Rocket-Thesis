# Pre-registration: Monte Carlo comparison of catch guidance methods (Chapter 19)

**Version 1.0, frozen 2026-10-28, before any comparison run.** No guidance law of Chapter 18 exists yet, and no flight of the comparison campaign has been run. The SHA-256 hash of this file is recorded in `docs/03_progress_log.md` and in the project notes (PROGRESS.md). Any later change is an *amendment*: it is added to the log at the bottom with date, reason and whether any result had been seen. The original text above the log is never edited.

Authors: Mohit Kapadiya, Ankita Virani. Drafted with Claude.

---

## 1. Research question and hypotheses

**Research question.** Under the wind, propulsion and navigation uncertainties stated below, how does 6-DoF successive-convexification guidance that enforces the geometry-derived catch envelope (Chapter 17) compare with (a) a tuned classical baseline and (b) a 3-DoF convex MPC with a position-and-velocity box envelope, in delivering a simulated Super Heavy-class booster into a tower-catch envelope?

Methods (all built in Chapter 18, all flying in the same simulator, Chapter 16):

- **C**: tuned classical baseline (feedback tracking with replanning and wind estimation; exact design fixed in Chapter 18 before the campaign).
- **B**: 3-DoF lossless-convexification MPC with a terminal position-and-velocity box, the design used by prior open-source work. Box: the one-at-a-time position and velocity limits of Chapter 17 (x 1.60 m, y 2.00 m, descent 0.93 m/s, sideways 0.53 / 0.67 m/s), applied to the centre of mass target that puts the pins on target when upright.
- **S**: 6-DoF SCvx with the convex catch envelope of `capture.envelope.convex_constraints` (nominal geometry).

All three use the same simulator, vehicle, actuators, navigation filter, attitude controller and allocation. They differ only in guidance.

**H1 (can fail).** S raises the catch success rate over C by at least **X = 10 percentage points**, using no more than **Y = 5 %** extra propellant.

**H2 (can fail).** S raises the catch success rate over B by at least **Z = 5 percentage points**.

### Why these values

- **X = 10 pp.** The closest prior result (Aidenn8, 2026: 3-DoF convex MPC vs a braking law) found 13.3 pp. A 6-DoF method adds cost and complexity; we claim it is worth it over a well-tuned classical law only if the gain is at least of this order. Smaller gains would not justify the method for an engineer choosing guidance.
- **Y = 5 %.** Optimization guidance normally saves propellant. If S needs more than 5 % extra, the catch gain is bought with margin that a real booster may not have (Chapter 14: three engines at minimum throttle cannot hover with little propellant left).
- **Z = 5 pp.** H2 tests whether the full envelope (attitude, rate, roll, pin geometry) and 6-DoF dynamics matter beyond a centre-of-mass box. Chapter 17 shows that attitude and rate can use up the whole position budget, so we expect a gain, but a smaller one than over C. Below 5 pp, the extra complexity of 6-DoF guidance is not justified, and we will say so.

These numbers were chosen by the authors' judgement from the reasons above, not from any data of this study.

## 2. Catch definition (primary outcome)

1. **Envelope.** `capture.envelope.caught` with the nominal `Geometry()` of Chapter 17 (thesis v0.0.8), evaluated on the **true** state.
2. **When the arms close.** A common trigger, identical for all methods: the arms start to close at the first control step at which the **estimated** state (navigation filter output) satisfies the exact envelope check with every margin at least 0.05 (5 % of each limit). The trigger is evaluated from the nominal catch time T − 5 s to T + 5 s, where T is the reference catch time (25 s after segment start). If the trigger never fires, the flight is a **miss** (catch aborted).
3. **Success.** The flight is a catch if the true state at the trigger instant passes `caught` (all nine margins ≥ 0). Anything else, including an abort, a simulator failure, a non-finite state or a guidance solver failure that leaves no command, is a miss. There is no exclusion of flights for any reason.

## 3. Metrics

Primary: catch success rate per method.

Secondary (reported, no hypothesis):

- propellant used from segment start to the trigger instant (to the end of the window for misses);
- pin-point position error and each of the nine normalised margins at the trigger instant;
- abort rate (trigger never fires);
- guidance computation time per call: median and 99th percentile, with the hardware stated;
- number of solver failures.

## 4. Dispersion model

All independent, drawn per flight from the flight's seed, 1σ Gaussian unless stated. [A] = assumption.

| Quantity | Model |
|---|---|
| Steady wind | horizontal; speed uniform 0 to 10 m/s, direction uniform 0 to 360° [A] |
| Gusts | Gauss-Markov per axis, σ 1.5 m/s, τ 5 s, vertical scaled by 0.3 (Chapter 16) [A] |
| Start position (25 s before catch) | 20 m per horizontal axis, 10 m vertical, about the nominal start [A] |
| Start velocity | 2 m/s per axis [A] |
| Start attitude | 1° per tilt axis, 1° roll; start rate 0.2°/s per axis [A] |
| Engine thrust | 1 % per engine (scale) (Chapter 16) [A] |
| Isp | 0.5 % [A] |
| Initial mass knowledge | 0.5 % [A] |
| Aerodynamics | axial Cd × (1 + N(0, 0.10)); crossflow Cdc × (1 + N(0, 0.20)); centre of pressure + N(0, 2 m) [A] |
| IMU | HG1700 error model (Chapter 11) |
| GNSS | RTK model with correlated errors (Chapter 16); 18-state filter |
| Navigation initial error | Chapter 16 defaults |

Vehicle, actuator and controller parameters are the Chapter 16 defaults (`SimConfig`, thesis v0.0.7/v0.0.8), apart from changes made in Chapter 18 to build the guidance laws, which must be completed before the campaign.

The start position, start velocity, start attitude and aerodynamic dispersions do not exist in the Chapter 16 code yet. They will be implemented exactly as stated here, before the campaign.

## 5. Sample size and seeds

- **Test set:** seeds 0 to 999 (N = 1000 flights per method). Every method flies every seed.
- **Common random numbers:** dispersions are drawn from `np.random.default_rng([seed, 0])` and sensor noise from `np.random.default_rng([seed, 1])`, so a seed gives the same world to every method no matter how the guidance behaves. (Chapter 16 uses one stream; this is changed before the campaign.)
- **Tuning set:** seeds 100000 to 100199 (200 flights). All tuning of C, B and S uses only these seeds. Test seeds are never used for tuning, debugging or design decisions.
- **Equal tuning effort:** each method may evaluate at most 50 parameter configurations on the tuning set. The selected configuration is the one with the highest catch rate on the tuning set; ties broken by lower median propellant. All evaluated configurations and their tuning-set results are logged.
- **Why N = 1000.** For paired catch rates with 15 to 25 % discordant flights, the 97.5 % confidence interval half-width of the difference is about 3 pp at N = 1000 (about 4 to 5 pp at N = 500). If the true effect over C is 15 pp, the chance that the lower bound clears X = 10 pp is about 0.9 at N = 1000 and 0.6 at N = 500.
- If N = 1000 turns out to be too expensive to compute, N may be lowered to 500 **only before any test-set flight is run**, as a logged amendment.

## 6. Analysis plan

For each hypothesis, compute the paired difference in catch rate, d = p(S) − p(other), over the 1000 test seeds, with a **97.5 % two-sided confidence interval** (Bonferroni for two hypotheses) from a paired bootstrap over seeds (10,000 resamples, bootstrap seed 2027). For propellant, compute the median over seeds of the ratio m(S) / m(C), with the same bootstrap.

- **H1 supported** if the lower bound of d(S, C) ≥ 10 pp **and** the upper bound of the propellant ratio ≤ 1.05.
- **H1 refuted** if the upper bound of d(S, C) < 10 pp, **or** the lower bound of the propellant ratio > 1.05.
- **H2 supported** if the lower bound of d(S, B) ≥ 5 pp; **refuted** if its upper bound < 5 pp.
- Otherwise the hypothesis is **inconclusive** and is reported as such.

Ceiling rule: if p(C) > 0.90 (or p(B) > 0.95 for H2), the difference X (or Z) cannot be reached by construction. The hypothesis is then reported as *not testable at this difficulty*. The dispersion model is **not** made harder afterwards for the primary analysis; a harder condition may be reported only as a clearly labelled exploratory result.

All results are reported, including negative and inconclusive ones.

## 7. Secondary conditions (reported, not used for H1/H2)

1. **Geometry corners.** The three most sensitive dimensions of Chapter 17, each at its low and high end (stabilizer-pin range 0.05 / 0.3 m; shock stroke 0.5 / 2 m; arm closing time 1.5 / 5 s), one at a time. S is re-run with the matching geometry in its constraints; C and B are re-scored on their nominal flights with the new geometry (they do not use it).
2. **Standard GPS** (SPS model) instead of RTK, with the 18-state filter.
3. **Wind sweep:** steady wind fixed at 0, 5, 10, 15 m/s, 200 seeds each (seeds 0 to 199).

## 8. What is not pre-registered

The internal design of the three guidance laws (Chapter 18) is not fixed here, except the rules above: same simulator and lower-level software, guidance-only differences, equal tuning budget, tuning set only.

## 9. Known risks to validity (stated in advance)

- The catch envelope dimensions are assumptions (Chapter 17); results hold for this envelope and the geometry corners only.
- The simulator is validated for its equations (gate 2), not for Super Heavy aerodynamics or actuators.
- The authors build all three methods; despite the equal-effort rule, the method of interest may receive more care. The tuning logs are published so readers can judge.

---

## Amendment log

The text above this log is v1.0 as frozen on 2026-10-28 (SHA-256 of the whole file at that time: eeaf80bd64605ea348b14ef67695664124bd395be1f1f67feeb4df4dc7390864). Entries below are added in date order. **No test-set flight (seeds 0 to 999) had been run when any of them was written.**

**A1 (2026-10-29), tuning procedure.** Section 5 fixes the tuning set and the cap of 50 configurations but not how configurations are chosen. Procedure, identical for C, B and S (`thesis/ch18/tune.py`): 30 configurations per method (the hand-set default first, then 29 drawn at random with `numpy.random.default_rng([18, ord(method)])` from stated ranges); all 30 fly tuning seeds 100000 to 100049; the 8 best (catch rate, then median propellant) also fly 100050 to 100199; the selected configuration has the highest catch rate on all 200 tuning seeds (ties: lower median propellant). Every flight is logged in `thesis/ch18/tuning/`.

**A2 (2026-10-29), development seeds.** While building the guidance laws, debugging and design runs need flights. From 2026-10-29 these use *development seeds* 300000 to 300099, which are neither test nor tuning seeds. Before that rule was set, some early debugging runs used tuning seeds 100000 to 100003 (at most 4 configurations of C, 2 of B and 12 of S, several of them with the dispersions switched off). They are counted against the cap: at most 34, 32 and 42 configurations of C, B and S have seen tuning seeds, all within 50. The hand-set defaults (configuration 0 of each method) were chosen on development seeds.

**A3 (2026-10-29), clarification of "differ only in guidance".** Common to all methods: truth model, sensors, navigation filter, the attitude PID (Chapter 16 gains), thrust allocation and actuators. Part of each guidance law: the reference trajectory and the translation tracker that turns it into a thrust command (its gains are tuned per method, and may be zero for a pure MPC), and the attitude *command* given to the common attitude PID. The 3-DoF laws (C, B) command the attitude that points the booster along the thrust command; the 6-DoF law (S) commands its planned attitude, corrected by the tracker. This is the natural output of each kind of guidance.

**A4 (2026-10-29), secondary condition 3 (wind sweep).** "Steady wind fixed at 0, 5, 10, 15 m/s" is implemented as fixed speed with the direction still drawn at random (`Dispersions.wind_fixed`).

**A5 (2026-10-29), simulator speed, no model change.** The truth model was compiled with Numba (`simulator/fasttruth.py`). It reproduces the gate-2-validated Python code to 4e-16 (test in `tests/test_ch18.py`). Two small helpers (quaternion product, thrust-to-attitude) were rewritten without `np.cross`; all earlier results reproduce (Chapter 16 flight 100 to 1e-16, gate-2 V6 unchanged).

**A6 (2026-11-04), secondary conditions: sample size and re-scoring.** Section 7 gives 200 seeds for the wind sweep but no number for conditions 1 (geometry corners) and 2 (standard GPS). Both use seeds 0 to 199, the same as the wind sweep, so the secondary conditions are comparable with each other. "Re-scored on their nominal flights" (condition 1) cannot be done literally, because the arm-closing trigger itself depends on the geometry and stops the flight. C and B are therefore re-flown with their tuned guidance unchanged (the box of B stays at the nominal values fixed in Section 1), and only the trigger and the scoring use the corner geometry. S is re-flown with the corner geometry in its constraints, as pre-registered. This was decided while S was still being tuned and before any test-set flight.

**A7 (2026-11-04), no separate research paper.** The authors decided to complete the thesis first and not to write the short research paper for now. This changes no part of the analysis plan; results are reported in Chapter 19 of the thesis.

**A8 (2026-11-04), exploratory analysis after the results (not part of the pre-registered plan).** After the main test campaign had been run and analysed, an exploratory analysis was added: B and S re-flown on seeds 0 to 199 with each new plan applied after a fixed delay (B 0.17 s, S 0.6 s; and S 0.2 s), because the measured solve times showed that the zero-delay simulator could favour S. It does not change the pre-registered verdicts; it is reported in Chapter 19 as exploratory and labelled as such. **Results of the main campaign had been seen when this was written.**

**A9 (2026-11-05), second exploratory analysis after the results (not part of the pre-registered plan).** Faster S: S with 4 (selected), 2 and 1 SCvx iterations per re-plan flown on development seeds 300000-300049 to measure in-flight re-plan time; then on test seeds 0-199 the selected S with plans 0.15 s late and the 1-iteration S with 0 and 0.05 s delay (each delay near that variant's measured 99th-percentile re-plan time). Reported in Chapter 19 as exploratory. It does not change the pre-registered verdicts. **Results of the main campaign and of A8 had been seen when this was written.**

**A10 (2026-11-05), third exploratory analysis after the results (not part of the pre-registered plan).** S in strong wind: diagnosis of failed re-plans at 15 m/s on development seeds 300000-300029; one fix (soft tilt and rate limits in the planner, `SCvxParams.soft_state`, default off so the campaign is unchanged) tested on development seeds 300000-300039 and then on test seeds 0-199 at 15 m/s and under nominal conditions; plus a development-seed-only check of full tracker feedback and a 2 s freeze. Reported in Chapter 19 as exploratory. **All earlier results had been seen when this was written.**
