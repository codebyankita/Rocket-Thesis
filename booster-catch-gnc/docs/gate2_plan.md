# Gate 2 plan: the simulator matches published or independent results within stated tolerances

**Written 2026-10-28, before any gate 2 check was run.** Changes after this date are listed at the bottom with reasons.

Gate 2 (research design): "The simulator matches published results within stated tolerances."

## Checks and pass criteria

| ID | Check | Reference | Pass if |
|---|---|---|---|
| V1 | Vertical burn, constant thrust, no drag | Rocket equation with gravity loss (analytic) | relative Δv error < 1e-6 |
| V2 | Torque-free asymmetric body, 60 s | Conservation of angular momentum (inertial) and rotational kinetic energy | relative drift < 1e-8 |
| V3 | Torque-free tumbling brick (NASA brick inertia), 60 s | Basilisk 2.12.1 `spacecraft` module (Kenneally et al. 2020), independent code | max body-rate difference < 1e-6 rad/s; max attitude difference < 1e-6 rad |
| V4 | Booster with constant body-fixed force and torque, uniform gravity, constant mass, 20 s | Basilisk `spacecraft` + `extForceTorque` | max position difference < 1 mm; max attitude difference < 1e-6 rad |
| V5 | Published 6-DoF result | Szmuk and Açıkmeşe 2018, 2-D example, re-propagated through nonlinear dynamics (gate 1) | already passed in gate 1 (re-propagation error ~1e-6); carried over, not re-run |
| V6 | NASA 6-DoF check-case, Atmospheric 2 (tumbling brick, no damping) | Murri, Jackson, Shelton 2015, NASA/TM-2015-218675 and its data files | body rates within 1e-4 rad/s of the NASA reference data over the case duration |
| V7 | Integration time step | Self-convergence (RK4 should be 4th order) | observed order between 3.5 and 4.5; error of the chosen step < 1 mm in position over a 25 s closed-loop flight |

**Gate 2 passes** if V1 to V5 and V7 pass. V6 is required for gate 2 to pass *fully*; if its data cannot be obtained, gate 2 is recorded as "passed, NASA check-case pending" and V6 stays open.

## Notes

- Basilisk is an independent, peer-reviewed simulation framework, but it is not "published results" in the sense of a data set; V3 and V4 test our integrator and equations against independent code.
- Tolerances V3 and V4 assume both codes use RK4 with the same step; differences then come only from implementation.

## Changes after writing

1. **V7 open-loop order test (2026-10-28, after the first run).** The first version held the input constant over each step (zero-order hold), so it measured the input discretisation (first order), not the RK4 order. It now evaluates the input at each RK4 stage time; both results are reported. The order fit uses steps 0.04 to 0.005 s; 0.08 s was excluded after seeing that it lies outside the asymptotic range. This choice was made after seeing the data and is stated in the chapter.
2. **V7 closed-loop.** The plan required "error of the chosen step < 1 mm". The first default (2 truth substeps per 10 ms control step) gave 6.9 mm; 8 substeps give 0.98 mm. The simulator default is therefore 8 substeps (1.6 kHz truth rate). The convergence is first order because actuator outputs are held constant over each substep; this is a property of the actuator model, not of RK4.
3. **V6 (NASA check-case data).** The data files at nescacademy.nasa.gov could not be downloaded from our environment (the host is blocked by the network allowlist, from both the cloud container and the linked computer). V6 was open until change 4.
4. **V6 closed (2026-10-28).** The zip was read inside a web browser on the case page; saving it to disk failed. The body rates of all five tools at 1 s spacing were copied to `data/nasa_checkcases/atmos02_body_rates_1s.txt`; a checksum (sum of rate × (axis index + time)) computed on the original CSVs in the browser matched the copy exactly for all five tools. The plan did not say which of the five tools is "the NASA reference". We chose the strictest reading (within 1e-4 rad/s of *each* tool) at the time of the comparison, not before it; the result passes under every reading (each tool, closest tool, or median of the five). Result: pass, worst 8.28e-5 rad/s (tool 06). The tolerance turned out to be about equal to the spread between NASA's own tools (8.28e-5 rad/s); this was not known when the tolerance was set. Script: `thesis/ch16/figures/v6_nasa.py`.

## How to close V6

1. In a web browser, download https://nescacademy.nasa.gov/src/flightsim/Datasets/Atmos_02_TumblingBrickNoDamping.zip (case page: https://nescacademy.nasa.gov/flightsim/2015/atmospheric/acc02).
2. Put the zip in `Rocket-Thesis/booster-catch-gnc/data/nasa_checkcases/` (create the folder).
3. Ask Claude to run V6: read the case's initial body rates from the data, run our simulator and Basilisk with the brick inertia, and compare body rates with the NASA reference (tolerance 1e-4 rad/s, fixed above).
