# Claims ledger: Chapter 20, Real-Time Implementation and Interactive Demo

| Claim | Label | Source |
|---|---|---|
| C++ core (quintic, tracker + DOB, 3-engine pinv allocation) matches Python to < 1e-12 relative over 900 cases; bit-identical repeat runs; 26 KB binary | M | cpp/, make_ch20.py |
| 100 Hz law-C cycle: C++ median well under 1 us, p99 about 1 us, max up to milliseconds (OS jitter); Python median on the order of 100-200 us (exact values: thesis/ch20/ch20_numbers.tex, last run) | M | make_ch20.py on the shared 2-core cloud machine (values vary run to run) |
| B and S solve times from the Chapter 18 tuning logs (S: median about 0.2 s, worst several seconds against a 1 s re-plan) | M | Chapter 18 tuning logs via Chapter 15 |
| pinv = A^T (A A^T)^-1 for full row rank | P (linear algebra) | standard |
| Code-generated solvers avoid problem-building cost | P | Mattingley & Boyd 2012; Malyuta et al. 2021 |
| Flight processors slower than server cores; RTOS reduces jitter; WCET needs static analysis or target measurement | A | general engineering knowledge, not measured |
| Demo success rates (200 seeds): calm 100, nominal 81, windy 77.5, 3 m nav 10, engine out 12 s 0, 22 s 81 % | M | demo_batch.py running web/catch_demo.html; simplified model, not thesis results |
