# Reviewer-2 note: Chapter 18 (guidance for the catch)

## Verdict

The three laws are implemented, tested and tuned by one identical, logged procedure that respects the pre-registration (with amendments A1 to A5, all written before any test-set flight). The chapter reports tuning-set numbers only, and says plainly that they are biased upward by selection. The main threats to a fair comparison are design effort and the shared inner loop.

## Weak points

1. **Unequal design effort.** S went through more design iterations than C and B (planning gimbal limit, attitude command, running cost, cost scaling). Several fixes (blend beta, freeze, running cost, feedback scale) were offered to all methods, but the classical baseline was not redesigned beyond the Chapter 16 tracker plus replanning. A stronger classical law (for example a gain-scheduled LQR on the tail-wag model, or a dedicated hover-and-slide phase as reported for flight 5) could close part of any gap. Chapter 19 must state this when it reports H1.
2. **The shared inner loop was designed for the tracker (Chapter 16), not for S.** S benefits from commanding its planned attitude; C and B cannot, because they have no attitude plan. This is a real property of 6-DoF guidance, but the size of the benefit depends on the attitude loop's bandwidth, slew and acceleration limits, which are assumptions.
3. **Random search is coarse**: 30 configurations in up to 16 parameters. C has fewer parameters and is searched more densely. A second tuning round (for example local refinement around the best) was not pre-registered and was not done.
4. **Selection bias** in the tuning table: the best of 30 on the same 200 seeds. The Wilson intervals do not correct for it.
5. **Fixed final time** for B and S, and a fixed arm-closing window. Free final time (Szmuk 2018) and an adaptive trigger could change the ranking.
6. **Timing is Python on a shared cloud machine.** Only orders of magnitude are meaningful; the flight-relevant question is Chapter 20.
7. **Not modelled**: tower keep-out during the approach, divert decision, engine-out, grid fins, slosh. Every method is equally affected, but the absolute catch rates are model-specific.
8. **Development-seed evidence for the design findings is small** (12 seeds per variant). It shows direction, not size.

## Added after tuning (2026-11-04)
- S's selected configuration is far above its other configurations on the tuning set; expect a smaller gap on the test seeds (winner's curse).
- Finding 3 (planning gimbal limit) did not reproduce on 12 development seeds and is no longer claimed as a finding.
- The simulator applies plans with zero computation delay; S's worst solve (4.5 s) exceeds its 1 s re-plan period. This favours S.
