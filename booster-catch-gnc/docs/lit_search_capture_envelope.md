# Literature and patent search: the capture envelope

**Date of search:** 2026-10-27. **Searched by:** Claude, for Mohit Kapadiya and Ankita Virani.
**Purpose:** test contribution 3 of the research design: "A capture envelope: the tower catch written as terminal constraints. Novelty is a hypothesis until the literature and patent search confirms it."

Labels: **[P]** primary source read by us; **[E]** secondary or partly read; **[I]** our inference.

---

## 1. Short answer

**The novelty hypothesis, as currently written, fails.**

- Writing a landing target as a *set* of allowed final states (a "terminal set") inside a convex guidance problem is standard. Peer-reviewed examples exist for planetary landing, lunar landing and spacecraft soft capture (Section 3.2).
- At least three open-source projects, all from 2026, already simulate a Super Heavy tower catch with an explicit catch envelope and Monte Carlo runs. Two compare convex guidance with a baseline. One already puts a position and velocity box inside a lossless-convexification MPC as a terminal constraint (Section 3.1).

**What we did not find** (so it is still a candidate gap):

1. A catch envelope **derived from the catch geometry** (arms, catch pins, tower clearance), with a written reason for every limit. Every envelope we found uses chosen numbers with no derivation.
2. The envelope's **attitude and angular-rate limits enforced inside a 6-DoF optimizer**. The closest project says in its own design note that tilt and rate limits are "NOT modelled" in its MPC.
3. A **pre-registered** comparison, with the envelope fixed before results.
4. A **peer-reviewed** paper on guidance for a tower catch. We found none.
5. A **robust (uncertainty-tightened) catch envelope**, using the controllable-set methods of Section 3.2.

So the thesis can still make a contribution, but it is narrower than "the first capture envelope". Section 5 proposes new wording.

---

## 2. How we searched

| Source | Terms (examples) | Result |
|---|---|---|
| Web and arXiv | "tower catch" guidance; Super Heavy catch simulation; capture by launch tower arms convex | 3 open-source projects; no peer-reviewed tower-catch guidance paper |
| arXiv (read with WebFetch) | boost-back SCvx; Starship flip landing; soft capture; set-based landing | 4 papers read, Section 3 |
| Chinese sources | 火箭 塔架 捕获 回收 制导; 筷子夹 火箭 轨迹优化 | News, one mechanism paper, one landing chance-constraint paper |
| Google Patents, USPTO | rocket catch cable, tower arms, capture device, recovery trajectory | 6 patents read, Section 4 |
| Justia, SpaceX assignee list | pages 1 to 5 (100 patents) | No booster-recovery patent |

**Limits of this search** (Reviewer-2 will ask):

- We had no access to Scopus, Web of Science, IEEE Xplore, AIAA ARC full text or CNKI. Conference papers behind paywalls may be missed.
- Crossref lookups were blocked from our environment, so some DOIs are missing.
- The patent search is a scientific novelty check, **not** a legal freedom-to-operate search. We are not lawyers.
- We read GitHub READMEs and design notes, not the full code.

---

## 3. Closest related work

### 3.1 Tower-catch simulations (open source, not peer reviewed)

| Work | Model | Catch envelope | Envelope inside the optimizer? | Comparison | Results |
|---|---|---|---|---|---|
| **Aidenn8, booster-catch-guidance** (GitHub, MIT, 2026) [P] | 3-DoF point mass; "thrust direction stands in for attitude" | within 1 m; descent < 1.5 m/s; sideways < 0.5 m/s; tilt < 3°. No angular-rate limit. "Tolerances are estimates" | Partly. The MPC plans to a gate 12 m above the arms with a glide-slope cone; the envelope is checked after flight [I, from its report] | LCvx MPC (Clarabel, re-solved every 1 s) vs a hand-tuned braking law. 300 dispersed flights, 40-flight tuning set | Caught 86.3% (MPC) vs 73.0% (baseline). Median miss 4 cm vs 38 cm |
| **DionisMuzenitov, starship-catch-sim** (GitHub, MIT, ADR dated 2026-07-04) [P] | 6-DoF simulator, but the MPC is 3-DoF LCvx | 10 m; vertical 5 m/s; horizontal 2 m/s; tilt 3°; rate 5°/s. No source given for the numbers | **Yes, for position and velocity only**: a soft terminal box (penalty 1e4). Tilt and rate "are NOT modelled" in the MPC. 6-DoF SCvx is deferred | PID vs convex MPC vs imitation-learned neural policy; 100 to 300 seeds | MPC 37 to 49% caught; neural policy 36 to 96%, depending on wind |
| **Hypnotic008, CatchSim** (GitHub, 2026, no licence shown) [P] | 6-DoF, quaternion | lateral and vertical error ≤ 1 m; horizontal speed ≤ 0.5 m/s; vertical ≤ 1 m/s; tilt ≤ 0.5°; rate ≤ 1°/s; fin roll ≤ 10° | No optimizer. Classical phase-by-phase guidance | 101 dispersed cases | 101 of 101 caught |

**What this means:** the setting of our research question (a simulated Super Heavy catch, a catch envelope, convex guidance vs a baseline, Monte Carlo) already exists in public. A reviewer will find these projects. We must cite them and say clearly what we add.

**Note:** the three envelopes disagree badly. For example, the position tolerance is 1 m in two projects and 10 m in the third, and the tilt limit ranges from 0.5° to 3°. None gives a derivation. **This disagreement is itself evidence for gap 1.**

### 3.2 Terminal sets and capture in convex guidance (peer reviewed or arXiv)

| Work | What it does | Relevance |
|---|---|---|
| Eren, Dueri, Açıkmeşe (2015), "Constrained reachability and controllability sets for planetary precision landing via convex optimization", *JGCD* 38(11):2067-2083 [E] | Computes the sets of states that can reach a landing target, using convex optimization | Method for a "capture basin": which ignition states can still reach the catch |
| Lishkova, Vinod, Di Cairano, Weiss (2024), "Divert-feasible lunar landing under navigational uncertainty", CDC 2024, MERL TR2024-174 [P] | Final state must lie in a convex landing region; chance constraints are tightened for navigation noise; stochastic controllable sets | The main tool for a robust catch envelope (gap 5) |
| Kamath, Vinod, Elango, Di Cairano, Weiss (2025), "Set-based optimal, robust, and resilient control with applications to autonomous precision landing", arXiv:2512.07043 [P] | Controllable tubes to a terminal set, with free final time and probabilistic robustness | Same family as above; newer |
| Sow, Gutow, Choset, Manchester (2024), "A convex formulation of the soft-capture problem", arXiv:2405.00867 [P] | Spacecraft capture of a tumbling object: terminal position tolerance 0.35 m, relative velocity 0.03 m/s, approach cone 30° | Closest *methodological* analogue: capture tolerances written as convex constraints |
| Szmuk and Açıkmeşe (2018), arXiv:1802.03827 [P] | 6-DoF SCvx with fixed final attitude and zero final rate | Our base method. Its final state is a point, not a set |
| Kim, Kang, Lee, Jo (2026), "Fuel-optimal boost-back guidance via successive convexification with a terminal constraint for reusable launch vehicles", arXiv:2609.28759 [P] | SCvx for a Falcon 9 boost-back. The terminal constraint is the impact point | Boost-back phase only; no catch |
| Chen et al. (2025), "Optimization of flip-landing trajectories for Starship based on a deep learned simulator", arXiv:2508.06520 [P] | 3-DoF planar flip and landing, neural aerodynamics | No catch; point terminal state |
| He, Zhang, Li, Bao (2026), "Stochastic optimal control based powered descent guidance with landing chance constraints", *Acta Aeronautica et Astronautica Sinica*, DOI 10.7527/S1000-6893.2026.33338 [E] | Chance constraints on quantiles of the landing state for reusable rockets | Probabilistic landing envelope; landing, not catch |

### 3.3 Other catch systems (context for Chapter 17.1)

- **Long March 10B net catch** (China, 2026-07-10) [E]. Hooks on the booster catch cables stretched over the ship *Linghangzhe*. CASC says the net tolerates more landing error than legs. No public tolerance numbers. Source: Astronomy.com, 2026-07-27.
- **Ground arresting mechanism** (深空探测学报 / *Journal of Deep Space Exploration*, 2022, DOI 10.15982/j.issn.2096-9287.2022.20210109) [E]. A cable-and-damper mechanism arrests a vertically landing rocket under offset and rotation. It covers the mechanism only, not guidance.
- **Fixed-wing UAV net recovery** (Klausen et al., NTNU) [E]. Two multirotors carry a net to meet a UAV. This is an analogue of a moving capture point. Venue not verified.

---

## 4. Patents

| Patent | Owner | Dates | What it claims | Guidance or tolerance? |
|---|---|---|---|---|
| US 10,800,545 B2 (pub. US 2018/0044035 A1), "Rocket landing system" [P] | Advanced Aerospace Technologies (inventor W. R. McDonnell) | priority 2015-02-23; granted 2020-10-13 | Rocket with capture devices that engage an elevated line between towers on a ship | Apparatus claims. Differential GPS appears in a dependent claim. Geometric guidelines appear in the description only |
| US 12,515,823 B2, "Rocket including rotatable arm for engaging a cable during descent" [P] | Blue Origin Manufacturing | priority 2022-04-26; granted 2026-01-06 | Hooked boom arm on a descending rocket catches a cable on a semisubmersible | Simulated **capture window 100 ft × 60 ft** on a −45° glide path; engagement speed up to 25 ft/s; winds 10 to 50 kt. No guidance method claimed |
| US 12,617,557 B2, "System for receiving a descending rocket on a semisubmersible vessel using a suspended cable" [P] | Blue Origin Manufacturing | priority 2022-04-26; granted 2026-05-05 | Same family; vessel, cable and straps | Same numbers as above |
| US 12,103,716 B2, "Systems and methods for securing an upright rocket" [P] | Blue Origin | filed 2021-12-21; granted 2024-10-01 | Cables tighten around a rocket after it lands on a ship | After landing; no capture guidance |
| US 11,932,424, rockets with spreadable arms hanging on movable gantries [P, partly read] | not stated in the text read | not stated | Rocket arms land on damping wagons on gantries (ship or land) | No numbers; no guidance |
| CN114117631B, "A rocket recovery trajectory optimization method with optimal terminal time estimation" [P] | Beijing Institute of Technology | filed 2021-11-16; granted 2024-06-28 | Convexification plus homotopy for a vertical landing, with free final time | Point terminal state (r = 0, v = 0); no capture |
| SpaceX (Justia assignee list, pages 1 to 5 of about 100 patents) [P] | SpaceX | to 2026-07 | Antennas, communications, spacecraft structures | **No booster-recovery or tower-catch patent found** |

**What this means:** the patents protect catch *hardware* (hooks, cables, arms, gantries). None that we read claims a *guidance method* that turns catch tolerances into optimizer constraints. The Blue Origin "capture window" is the closest patent idea to an envelope, but it is a simulation target in the description, not a claim. [I] This is not legal advice.

---

## 5. What this changes in the thesis (proposal, needs your approval)

**Contribution 3, current wording:**
"A capture envelope: the tower catch written as terminal constraints."

**Proposed wording:**
"A catch envelope derived from the public catch geometry, with a stated reason and source for every limit (position, velocity, attitude, angular rate, roll alignment), enforced as convex or convexified constraints in 6-DoF successive-convexification guidance, together with a sensitivity study of which limit binds first."

**Proposed change to the comparison (research question and H1):**

- Keep the tuned classical baseline.
- **Add a second baseline: 3-DoF LCvx MPC with a position and velocity box**, which is what the prior open-source work does.
- The research question then becomes sharper: *does enforcing the full geometry-derived envelope in 6-DoF guidance raise catch success over (a) a classical law and (b) a 3-DoF box-envelope MPC?*

If (b) performs as well as our method, that is still a useful, publishable negative result.

**Optional extension, the strongest research angle [I]:** tighten the catch envelope for navigation and wind uncertainty using the stochastic controllable-set approach of Lishkova et al. (2024) and Kamath et al. (2025). We found nobody doing this for a tower catch.

**Related work that Chapter 17.1 must cite:** the three repositories, Eren 2015, Lishkova 2024, Kamath 2025, Sow 2024, the Blue Origin and McDonnell patents, and the Long March 10B net catch.

---

## 6. Reviewer-2 questions to prepare for

1. "Why is this not just Aidenn8's project in 6-DoF?" Answer with gaps 1 to 3 and the second baseline.
2. "Your envelope numbers are guesses too." Every limit needs a derivation from published geometry, or a bounded range plus a sensitivity sweep. SpaceX publishes no tolerances.
3. "Is 6-DoF needed?" Test it: the second baseline is exactly this test.
4. "Search coverage?" State the limits listed in Section 2. Before submission, repeat the search in Scopus and IEEE Xplore through a university library.

---

## 7. Sources

- Aidenn8, booster-catch-guidance: https://github.com/Aidenn8/booster-catch-guidance (README and REPORT.md)
- DionisMuzenitov, starship-catch-sim: https://github.com/DionisMuzenitov/starship-catch-sim (ADR-007: docs/adr/007-convex-mpc-guidance.md; docs/catch-provenance.md)
- Hypnotic008, CatchSim: https://github.com/Hypnotic008/CatchSim
- Eren, Dueri, Açıkmeşe 2015: https://bibbase.org/network/publication/eren-dueri-akmee-constrainedreachabilityandcontrollabilitysetsforplanetaryprecisionlandingviaconvexoptimization-2015
- Lishkova et al. 2024: https://merl.com/publications/docs/TR2024-174.pdf
- Kamath et al. 2025: https://arxiv.org/abs/2512.07043
- Sow et al. 2024: https://arxiv.org/abs/2405.00867
- Kim et al. 2026: https://arxiv.org/abs/2609.28759
- Chen et al. 2025: https://arxiv.org/abs/2508.06520
- He et al. 2026: https://hkxb.buaa.edu.cn/EN/abstract/article/1000-6893/21396
- Long March 10B catch: https://www.astronomy.com/space-exploration/china-catches-its-first-reusable-booster/
- Ground arresting mechanism: https://jdse.bit.edu.cn/sktcxb/article/doi/10.15982/j.issn.2096-9287.2022.20210109
- US 10,800,545: https://patents.google.com/patent/US20180044035A1/en
- US 12,515,823: https://patents.google.com/patent/US12515823B2/en
- US 12,617,557: https://patents.google.com/patent/US12617557B2/en
- US 12,103,716: https://patents.google.com/patent/US12103716B2/en
- US 11,932,424: https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11932424
- CN114117631B: https://patents.google.com/patent/CN114117631B/en
- SpaceX patents (Justia): https://patents.justia.com/assignee/space-exploration-technologies-corp
- Klausen et al., UAV net recovery: https://ntnuopen.ntnu.no/ntnu-xmlui/handle/11250/2579691
