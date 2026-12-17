# Claims ledger: Chapter 19, Evaluation under Uncertainty

| Claim | Label | Source |
|---|---|---|
| Pre-registration v1.0 frozen 2026-10-28 (SHA eeaf80bd...), amendments A1-A7, none after a test flight | M (record) | docs/preregistration.md; progress log |
| Dispersion model, trigger, catch definition, seeds, CRN, bootstrap settings, decision rules | A (design) | docs/preregistration.md Sections 2-6 |
| Main result, 1000 paired seeds: C 47.5 % (44.4-50.6), B 33.7 % (30.8-36.7), S 63.4 % (60.4-66.3) | M | thesis/ch19/runs/main.jsonl; make_ch19.py |
| d(S,C) = 15.9 pp (97.5 % CI 11.9-20.0); propellant ratio 0.937 (0.922-0.962): H1 supported | M | make_ch19.py |
| d(S,B) = 29.7 pp (25.9-33.5): H2 supported | M | make_ch19.py |
| Discordant pairs S/C 252 vs 93; S/B 343 vs 46; C/B 198 vs 60 | M | make_ch19.py |
| Aborts 518 / 662 / 361; arms closed on bad true state 7 / 1 / 5 | M | make_ch19.py |
| Binding limit in misses: along-arm pin position (C 478, B 607, S 180); S also vertical "pins above rail while closing" | M | make_ch19.py |
| Solve times B 5/168 ms, S 186/577 ms (median/p99); S solver failures 185/19000 | M | campaign logs (cloud machine, 2 cores) |
| Tuning-set rates predicted test rates (45.5/36.0/61.5 vs 47.5/33.7/63.4) | M | Ch18 and Ch19 outputs |
| Simulator applies plans without computation delay; favours S | A (stated limitation) | simulator/campaign.py |
| Exploratory (not pre-registered, A8): seeds 0-199, plans delayed. B 0.17 s: 33.0 vs 32.0 %. S 0.6 s: 44.5 vs 61.0 %; S-C = -5.0 pp (97.5 % CI -13.5 to 3.5). S 0.2 s: 55.0 vs 61.0 %; S-C = 5.5 pp (-3.5 to 14.0) | M | thesis/ch19/explore_delay.py; figures/explore_summary.py |
| Secondary (seeds 0-199): wind 0/5/10/15 m/s C 54.0/53.0/39.5/17.0, B 32.5/38.0/33.5/14.5, S 73.0/75.5/37.0/4.0; S solver failures 11/22/95/266 (nominal 25) | M | make_ch19.py |
| Arm closing 1.5 s: C 50.0, B 33.0, S 70.5; 5 s: C 45.5, B 26.0, S 29.5 | M | make_ch19.py |
| SPS: C 13.5, B 8.5, S 25.0; stroke and stabilizer-pin range: small effects | M | make_ch19.py |
| Stale plans after solver failures explain S's strong-wind collapse | A, then rejected | tested in A10: soft limits removed most failures but not the weakness |
| Exploratory A9, dev seeds 300000-300049: in-flight re-plan time med/p99 105/140 ms (4 iters), 53/83 (2), 26/42 (1); all 58 % caught | M | thesis/ch19/explore_fast.py; figures/explore_fast_summary.py |
| A9, test seeds 0-199 (C 49.5 %, S 61.0 %): S 0.15 s late 58.0 %, S-C 8.5 pp (-1.0 to 17.5); 1-iter S no delay 55.0 %, 5.5 pp (-3.5 to 14.5); 1-iter 0.05 s late 52.0 %, 2.5 pp (-6.0 to 11.0) | M | same |
| Campaign solve times higher than A9 times because they include each flight's first plan and a busier machine | M / A | comparison of logs; machine load not measured |
| A10 diagnosis (dev 300000-300029, 15 m/s): 33 of 570 re-plans failed; 21 infeasible, all with the start state beyond a hard planner limit (20 tilt); no successful re-plan started beyond a limit | M | thesis/ch19/diag_wind.py |
| A10 fix (soft tilt/rate limits): dev 15 m/s fails 47 -> 15, caught 7.5 -> 5.0 %; nominal 55.0 -> 52.5 % | M | thesis/ch19/explore_wind.py |
| A10 test seeds 0-199: 15 m/s soft S 5.0 % vs S 4.0 % vs C 17.0 %, fails 266 -> 84; nominal 62.0 vs 61.0 % | M | figures/explore_wind_summary.py |
| A10 dev-only check at 15 m/s: freeze 2 s 17.5 %, fb_scale 1 7.5 % (vs 7.5 %) | M | thesis/ch19/diag_wind_fb.py |
| "Frozen final plan" explanation of the strong-wind weakness | A | inference from dev seeds only |
| Final review: on the 382 flights both S and C caught, S/C propellant median ratio 1.061 (0.989-1.066); the pre-registered 0.937 reflects C's extra aborts | M | thesis/ch19/figures/review_extra.py |
| Roll margin rarely binds in flight (median margin about 96 %); the Ch17 ranking used an illustrative error budget | M / A | review_extra.py; Chapter 17 |
| Observed disagreement S/C 34.5 %, S/B 38.9 %; d(S,C) interval half-width about 4 pp (planned 3) | M | review_extra.py |
| Final review (exploratory): selected S with plans 0.15 s late on all 1000 test seeds: 56.3 % vs C 47.5 %; S-C = 8.8 pp (97.5 % CI 4.9-12.8); delay costs S 7.1 pp (4.8-9.5) | M | thesis/ch19/explore_fast.py; figures/explore_fast_summary.py |
