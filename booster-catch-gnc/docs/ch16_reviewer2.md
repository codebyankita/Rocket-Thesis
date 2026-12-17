# Reviewer-2 note: Chapter 16 and gate 2

## Gate 2 verdict: passed fully (V6 closed 2026-10-28)

V1 to V4 and V7 pass with large margins; V5 carried over from gate 1; V6 passes against all five NASA tools, worst 8.28e-5 rad/s against a 1e-4 tolerance (17 % margin). The tolerance is about equal to the spread between NASA's own tools, so V6 cannot resolve differences smaller than that. Two changes were made after seeing results and are recorded in `docs/gate2_plan.md`: the V7 open-loop test design (input at RK4 stage times) and its fit range, and the default truth substeps (2 → 8) to meet the pre-stated 1 mm closed-loop criterion (0.98 mm: a marginal pass).

## Weak points

1. **Gate 2 validates the equations, not the models.** Aerodynamics, actuator numbers, wind and the GNSS error model are assumptions. No public Super Heavy flight data exist. Chapter 19 must vary them; conclusions must be stated as "in this model".
2. **V6 tests only torque-free rotation.** It adds a published reference but no physics beyond V2/V3. Only body rates at 1 s spacing were compared; attitude was not. A reviewer may ask for an atmospheric case with aerodynamics (e.g. NASA cases with a drag model) for the aero code path; none of the published cases matches a slender booster, so this stays a stated limit.
3. **The tracker is not the baseline.** It misses by metres in a 5 m/s wind. Chapter 18 must build and tune a real classical baseline (replanning, wind estimation, possibly grid fins) with the same effort as the optimization guidance, or H1 is a straw-man comparison.
4. **No grid fins in the simulator**, though they act strongly during this phase (Chapter 14). Their absence probably makes the wind result pessimistic.
5. **Crossflow aerodynamics are crude** (one Cdc, fixed centre of pressure, no plume interaction, no Mach effects). The wind sensitivity depends strongly on them.
6. **Rigid body, no slosh, no bending; CoM and inertia fixed** within the 25 s segment.
7. **Pseudo-inverse allocation** in the loop (Chapter 14 showed it loses ~10 % authority near saturation).
8. **Monte Carlo size** 30 per set-up: medians are fine, 90 % values are rough.
9. **The 18-state filter is matched to the true GNSS error model** (same τ and σ). A real filter would not know them exactly; test mismatched τ.
10. **Hover margin**: with 80 t of propellant at the start, the catch mass is ~320 t and hover throttle ~43 %; with much less propellant left, three engines at minimum throttle cannot hover (Chapter 14). This assumption shapes the end of every flight.
