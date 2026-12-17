# Final review record (2026-11-06)

Three independent checks were run on draft v0.0.30 before the final release:

1. a cold read of the whole PDF text by a reviewer agent that had not seen how the thesis was written (55 findings);
2. a check of every cited web source (94 URLs) against the sentences that cite it, by two agents using only web fetch and web search;
3. a full rebuild of every number and figure from the saved logs (`make all` without the long simulations) and the unit tests.

This file records what was found and what was done. Items marked "kept" were judged acceptable and are explained.

## 1. Cold review: main findings and actions

| # | Finding | Action |
|---|---|---|
| 1 | Ch25 plain-words box said S's advantage "disappeared" at realistic delay; 19.7 says it shrank | Fixed: "shrank and was no longer clearly above zero; with longer delays it disappeared" |
| 2 | Mechanism (pin lever arm, pitch rate) stated as shown, but only inferred from failure counts | Abstract, Ch1, Ch19, Ch25 now say it is our reading [A], not isolated; split of the margin and a rate-controlled C listed as not done |
| 3 | Pre-registered propellant ratio is confounded by aborted flights burning to the window end | New analysis (review_extra.py): on the 382 flights both S and C caught, S/C = 1.061 (0.989-1.066). Reported in Ch19 next to the pre-registered 0.937; abstract and Ch1/Ch25 updated. The pre-registered verdict is unchanged |
| 4 | Realistic-delay result rests on 200 seeds | S with 0.15 s delay rerun on all 1000 test seeds (exploratory); reported in 19.7 |
| 5 | Exploratory analyses reuse test seeds 0-199 | Added as a threat to validity in 19.9 |
| 6 | "Re-plan time" means different things | 19.7 explains campaign vs quiet-machine times; abstract and summary reworded (median ~0.1 s, 0.15 s near the 99th percentile) |
| 7 | 19.5 said C and B change by at most a point or two | Corrected (true for stroke and stabilizer pin only; closing time lowers them too) |
| 8 | Ch1 omitted that S's lead is gone at 10 m/s; wind prior is arbitrary | Ch1 updated; wind-distribution threat added to 19.9 |
| 9 | Only S re-plans with changed geometry; S plans against the judging envelope | Added to 19.9 |
| 10 | S result rests on one outlier configuration | Added to 19.9; sensitivity to tuning listed as not known |
| 11 | Roll limit never binds in the campaign although Ch17 ranks it first | Explained in 19.5 with the median roll margin (review_extra.py): the Ch17 ranking used an illustrative error budget |
| 12 | Ch15 Liu-Layland claim used p99, not worst-case times | Fixed: S as measured fails the test; B passes |
| 13 | Booster mass differs between chapters (275/285/300/320/330 t) | Ch5 corrected to 275 t (empty); App B gives the masses in one place and why examples differ; App A answer and Ch3 now state their mass |
| 14 | Ch14 hover sentence was numerically garbled | Fixed: three engines hover the booster at 40 % throttle, which is the minimum |
| 15 | Ch10 said an engines-first booster tends to turn around | Fixed: it tends to stay engines-first (CoP above CoM), consistent with Ch5 |
| 16 | Ch13 convexity sentence | Rewritten |
| 17 | Thousands separators printed as decimal points inside \SI | Fixed at the source: macros now use a plain comma and siunitx ignores it on input (input-ignore) |
| 18 | Integrator rate: 8 substeps of 1.25 ms is 800 Hz, not 1.6 kHz | Fixed in Ch16, its figure and config.py |
| 19 | Propellant ratio not defined | Defined in the Table 19.1 caption |
| 20-21 | Leg-mass value differs between Ch2 and Ch21; Ch2 reuse penalty far below the real one | Both explained in the text |
| 22 | Lever arms (pins 40 m, fins 43 m, gimbal plane vs skirt) | Explained in App B |
| 23-24 | Promises not kept (Ch10 CoM motion and Coriolis, Ch2 Earth rotation, Ch11 outage, Ch12 embedded board, Ch13 warm start, Ch14 grid fins, Ch17 corners, Ch20 title) | Each sentence now says what was actually done |
| 25-27 | C re-plan rate in Ch20; two-engine throttle; Ch14 margins credited to the simulator | Fixed |
| 28 | Wrong cross-references (about ten) | Fixed |
| 29-30 | Ch1 "validated"; Ch25 overstatements | Reworded ("verified"; claims narrowed) |
| 31-32 | Label definitions differ; some labels misused | One definition in How to Read, Ch1 and Ch2; [E] for authors' inferences changed to [A]; repositories and news [E]; Blackmore 2017 [P] |
| 33 | AI statement said every citation was opened | Reworded to match what was checked (box still for the authors to confirm) |
| 34 | Claims without label | Labels or sources added (summary, Ch1, Ch3, Ch8, Ch10, Ch17) |
| 35 | Ch12 LP and QP rows identical | Correct (both give a constant acceleration here); now said in the text. The LP row is a true LP |
| 36-38 | Fig. 2.9 caption; sample-size assumption; X/Z symbol clash | Fixed |
| 39-41 | Gates undefined; leftover work plan in Ch13; stale ledger rows | Gates defined in Ch1; plan removed; ledgers updated |
| 42 | Garbled tables in App B, G, H | Generator fixed (regex, units, column order, full first sentence) |
| 43 | Greek glyphs missing in figures | Kept: checked visually, the glyphs are present; the text extractor drops them |
| 44 | Draft status lines and "licence to be decided" | Status lines no longer printed; licence stated (CC BY 4.0 text, MIT code) |
| 45-52 | Test count, flight run time, MPC wording, limit count in 17.4, demo lesson, tuning budget, "my", reader paths | Fixed |
| 53 | Repetition (delay caveat, "B is our B", design effort, Flight 5 sequence, hover) | Partly: "B is our B" in Ch19 now points to Ch18. The delay and wind caveats are deliberately repeated in the abstract, summary, Ch1 and Ch25 so the headline is never read without them |
| 54 | Unclear for beginners (parameter names in Table 18.3) | Glossary added to the table caption |
| 55 | Gate 1 decision rule written after results | Added to the list of post-hoc choices in 19.9 |

## 2. Source check: actions

All 94 cited web sources were reachable (the X post and two catalogue pages refused automated fetching; their content was confirmed through other pages). Changes made:

- novatel_hg1700: the values are for the base HG1700, not the AG58 variant; tables relabelled "HG1700".
- sfn2020timeline: quote corrected to "surpassing the speed of sound".
- blackmore2017: the 2016 paper only anticipated terrain-relative navigation on Mars; now cited to the Mars 2020 Lander Vision System flight-performance report (new entry jpl_lvs).
- nsf2024ift5: T+6:30 now also cited to Wikipedia's Flight 5 page; "abort at many points" changed to the one abort condition the article describes; "engines still running" removed; the Ch18 divert example now cites Flight 6 from the booster list.
- muzenitov2026: the design record (ADR) cited for "MPC does not model tilt and rate" could not be re-fetched; the bibliography note now says when it was read.
- wiki_falconheavy: the table column is width, so 12.2 m is correct; kept.
- sfn2020booster, wiki_falcon9: "nitrogen" thrusters not stated by the source; word removed.
- wiki_superheavy: "downcomer inside the oxygen tank" not stated; reworded.
- kamath2025: "lunar" not in the abstract; now "precision landing".
- sfn2024hls: weekly cadence was a NASA official's "would be great", not a SpaceX aim; reworded.
- tsiolkovsky1903: URL pointed to a Wikipedia article; removed, entry marked as cited by name.
- nist_sp330: the 2008 text does not show g_n; the value is attributed to the BIPM 1901 resolution.
- space2024nearabort: the misconfigured abort would have crashed the booster on the ground next to the tower, not in the sea; Ch15 and Ch17 corrected.
- wall2014aac: first author corrected (VanZwieten); the SLS control description now also cites the companion paper (new entry vanzwieten2014) and only says what the abstracts support.
- wiki_gridfin and hiroshima2004: "near Mach 1" changed to "transonic" (choking from about Mach 0.8 for the tested fins); the 2014 tests were on a demonstrator, not a Falcon 9 flight.
- nasa_ochmo_accel: "noise" removed (not covered); bibliography title clarified.
- astrom_murray: URL moved to fbsbook.org.
- Could only confirm the document, not the specific page content: szmuk2018, malyuta2021, acikmese2007, us76, sutton2017, coolprop, sutton1971, curtis2020, sola2017, elsheimy2020, klumpp1974, allen1958, murri2015. These are standard references; their use in the thesis was checked against the papers when the chapters were written.

## 3. Rebuild

See the progress log entry for the final release: unit tests pass, and every chapter script was rerun from the saved logs.
