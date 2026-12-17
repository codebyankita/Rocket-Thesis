# Reviewer-2 note: Chapter 17 (catch envelope)

## Verdict

The method is sound and new in the sense found by the literature search (a derivation with a reason per limit, written as convex constraints, attitude/rate/roll included). The numbers are not. Every dimension except the diameter is an assumption, and the sensitivity study shows that P(catch) moves from 97 % to 47 % across the range of one of them. The chapter says this clearly; Part III must act on it.

## Weak points

1. **Unknown dimensions drive the result.** Stabilizer-pin range, shock stroke and arm closing time dominate. Chapter 19 must repeat the main comparison at the corners of these three, or H1/H2 can be an artefact of our guesses. Consider estimating closing time and arm gap from public flight-5/7/8 video (frame counting, known 9 m diameter as scale). Not done.
2. **Fixed closing time.** A real ground system can choose when to close the arms. A free closing time is a larger envelope and also a guidance variable. We keep it fixed for the comparison and say so.
3. **Kinematic model.** No contact dynamics, no arm compliance beyond a single number, no engine thrust during closing, no loads. The envelope is a necessary-condition model, not a structural one.
4. **Sampling, not proof.** The inner-approximation claim rests on 600,000 samples. A reviewer may ask for a proof; each bound is a standard inequality, so a written proof is feasible (appendix task).
5. **Illustrative budget.** The ranking of limits depends on the budget. It must be replaced by the real end-state distribution of each guidance law in Chapter 19.
6. **Prior-envelope comparison depends on a mapping assumption** (their position target = our pin point). If their target is the CoM, the comparison changes. Stated in the text.
7. **Secondary sources for the catch sequence.** The X post was read through a news site; the sequence comes from NSF and Wikipedia. No primary SpaceX technical document exists.
