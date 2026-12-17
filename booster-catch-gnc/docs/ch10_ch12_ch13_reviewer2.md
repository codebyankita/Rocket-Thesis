# Reviewer-2 note: Chapters 10, 12 and 13, and gate 1

## Gate 1 verdict: passed with documented deviations (closed 2026-10-27)

History: gate 1a (2026-10-26) was "partly passed" (4 of 6 pre-stated checks). The follow-up below closed it. Full text: Chapter 13, Section 13.7.

**Gate 1a, reimplementation of Szmuk and Açıkmeşe (2018), still true:**
- All ten initial guesses converge to the same time of flight (spread 0.0003); re-propagation error about 1e-6; both thrust bounds active; tilt rides its 90° limit in the first half.
- With our first choice of the unstated inputs (v_up0 = 0, alpha_mdot = 0.01), the iteration count (up to 10 vs "by the 6th") and the rate-saturation extent (16% vs "most of the second half") fail.
- No run meets the formal exit test within 15 iterations (nu settles at solver noise, ~1e-10).

**Follow-up checks (`gate1_checks.py`, `make gate1-checks`):**
1. Solvers: Clarabel 10/10 runs, settle <= 10 iterations; ECOS 9/10, settle <= 8; CVXOPT 0/3 (fails on the first subproblem). Same solution, iteration count differs by about 2. SDPT3 (the paper's solver) is not available.
2. Unstated-input sweep (24 runs, v_up0 in -0.5..0.75, alpha_mdot in 0.005..0.05): t_f ranges 2.89 to 4.23. The tilt feature holds almost everywhere; tilt AND rate (>= 50%) hold together only at (-0.25, 0.05) and (-0.5, 0.05).
3. Best match (-0.25, 0.05), **exploratory, chosen after seeing the sweep**: every structural feature holds (tilt 60%, rate 56%), t_f = 3.019 from all guesses; settle in 4 to 7 iterations (Clarabel 5/10 by the 6th; ECOS 6/7 by the 6th, 7/10 runs succeed).

**Gate 1b, Malyuta et al. (2021) Problems 34-35, Figure 10 (`gate1b_malyuta.py`, `make gate1b`):** fully specified, so a clean quantitative test.
- LCvx (FOH, N = 50) matches an independent maximum-principle solution: max node position error 0.071 (a) and 0.011 (b); cost difference 0.05% and 0.03%.
- Free final time: relaxed cost minimum at t_f = 13.80 (a) and 13.30 (b); tutorial says about 13.8 and 13.3.
- Relaxation becomes lossy at (almost) all nodes from 13.80 (a) and 13.70 (b): matches "almost exactly past" (a) and "slightly past" (b).
- Difference: our single lossy node in (b) is at the +1 -> -1 switch (t = 6.94), a first-order-hold effect; the tutorial places its single violating node at t = 0.

**Decision rule** (written after gate 1a, which is a weakness; stated so readers can judge): pass with documented deviations if (i) no failed check traces to an implementation error, (ii) each deviation has a named, tested cause, (iii) a fully specified reference reproduces quantitatively. (i) yes; (ii) yes for rate saturation, partly for iteration count (last ~1 iteration unexplained without SDPT3); (iii) yes.

**Remaining weaknesses a reviewer will raise:**
- Gate 1b tests LCvx and FOH discretisation, not the 6-DoF SCvx code path. A fully specified 6-DoF benchmark with published numbers would be stronger; none found yet.
- The best-match inputs are fitted, not known. Do not quote them as the paper's values.
- Whether the paper's Delta penalty uses the per-node squared norm, as ours does, is still unknown.

**Optional, non-blocking:** email the authors (`docs/gate1_author_email_draft.md`); rerun Check 1 if SDPT3 or MOSEK becomes available.

## Chapter 10

- The inertia model (thin-walled cylinder, L = 40 m) is a teaching estimate. A real booster's inertia depends on propellant distribution. Chapter 16 must use a sourced or bounded range.
- Jet damping and CoM migration are neglected. For a 20 to 30 s landing burn with large propellant fractions, CoM motion could change the gimbal lever arm noticeably. Quantify it in Chapter 16.
- The engine-out example is a row of three engines. Real clusters are circular; the method generalises, but the angle does not.
- Aerodynamics appear only as a formula; no coefficients yet (Chapter 5).

## Chapter 12

- **Timing measurements** are on a shared cloud CPU with Python; they are not worst-case or embedded numbers. The claim is only "orders of magnitude".
- **ECOS failures** at N >= 120 are likely due to scaling, not to ECOS itself. We should test ECOS on the scaled problem before saying anything general about it.
- **Three-costs example:** the LP and QP solutions nearly coincide in this example. A reviewer may find the LP example weak; a minimum-peak LP is the honest simplest LP here.

## Chapter 13

- The LCvx example's problem data are the authors' choices. They look Mars-like, but they are not claimed to match any published case. To validate LCvx against a published figure, use a fully specified example (Malyuta et al. 2021 provides code).
- The losslessness check is numerical: max | ||u|| - sigma | / max sigma = 2e-5. The theory's conditions (controllability, transversality) are stated informally, not verified for this instance.
- The ZEM/ZEV law is derived, not cited. It is a standard result. Add a primary citation in v0.2, or keep the derivation self-contained as it is now.
- Boostback and entry guidance are deliberately only outlined; Chapter 13's scope note says so.
- **Replanning cost:** about 0.42 s per SCvx iteration in Python. The real-time claim depends on Chapter 20's code generation; it is not demonstrated here.
