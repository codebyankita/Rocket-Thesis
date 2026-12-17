# Claims ledger: Chapter 17, The Capture Envelope

Labels: P = primary source, E = secondary, M = our model result, A = assumption. Checked 2026-10-28.

## Sourced facts

| Claim | Label | Source |
|---|---|---|
| Super Heavy diameter 9 m | E | Wikipedia "SpaceX Super Heavy", citing Ars Technica (Berger, 2024-04-08) |
| Booster caught by the tower on flights 5 (2024-10-13), 7 (2025-01-16), 8 (2025-03-06); flight 6 catch aborted; later flights to 2026-09 not caught | E | Wikipedia "List of Super Heavy boosters" (accessed 2026-10-28) |
| Flight 5: near hover, sideways slide to line up with the arms, arms closed before engine shutdown | E | Wikipedia "Starship flight test 5", citing NSF video and McDowell |
| Booster slides down bumpers until catch pins rest on landing rails; rails compress; jackscrews line it up with stabilizer pins; software auto-abort | E | Weber, NASASpaceFlight, 2024-10-12 |
| Block 3: catch point added and moved lower "to align with the tower catch arms", combined with grid fins | E | SpaceX post on X, 2025-08-13, read as quoted by TeslaNorth 2025-08-14 (X not reachable from our tools) |
| Flight 5 misconfigured abort "one second away" | E | Space.com, quoting SpaceX engineers in a Musk post |
| Catch saves mass and cost of legs (Musk, 2021) | E | Universe Today, 2021-01-11 |
| Prior open-source envelopes (Table 17.1) | P | READMEs/design notes of Aidenn8, Muzenitov, Hypnotic008 repos (see lit search, 2026-10-27) |
| Terminal-set and soft-capture convex methods | P/E | Eren 2015 (E), Lishkova 2024, Kamath 2025, Sow 2024 (P, read 2026-10-27) |
| Blue Origin capture window 100 x 60 ft | P | US 12,515,823 B2 |

## Not found (searched 2026-10-28)

Arm length, open-arm gap, rail length, pin size and position, arm closing time, shock stroke, any catch tolerance. SpaceX publishes none. The fandom wiki and news articles give none with sources.

## Assumptions

All dimensions in `capture/envelope.py` PARAMS except D (Table 17.2). The illustrative error budget in `make_ch17.py` (BUDGET). Constant velocity and angular velocity during arm closing. Arms close at a fixed time, symmetric about the nominal axis. Leg-landing comparison numbers (LegLanding).

## Model results (all from thesis/ch17/figures/make_ch17.py, out/ch17_report.json)

| Result | Value |
|---|---|
| One-at-a-time limits | x 1.60 m, y 2.00 m, descent 0.93 m/s, tilt 3.7 deg, pitch/yaw rate 0.76 deg/s, roll 1.7 deg, roll rate 0.57 deg/s |
| Descent limit is set by bumper band and closing time, not by the shock absorbers (6.26 m/s) | M |
| Convex inner set: 0 false accepts in 600,000 near-boundary samples (3 geometries); keeps 3,389 of 5,272 exact-feasible near-boundary samples; P(catch) 96.8 % convex vs 97.5 % exact under the budget | M |
| Under the budget: first failures are drop onto rails 33 %, pins below rail 32 %, roll 24 %, rail x 10 % | M |
| Most sensitive dimensions: stabilizer-pin range (P 97 % -> 47 % at low end), shock stroke / g-load (69 %), arm closing time | M |
| Derived envelope rejects 72 % / 78 % / 100 % of states inside the Aidenn8 / Hypnotic008 / Muzenitov envelopes (mapping assumption: their position = our pin point) | M |
