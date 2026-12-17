# Reviewer-2 note: Chapter 20

1. No embedded hardware: timings are from a shared cloud machine with other jobs running. The chapter title's "embedded board" section reports this gap instead of filling it.
2. Only law C was ported to C++. B and S are timed in Python with CVXPY; a fair real-time comparison would code-generate their solvers.
3. The measured maximum is dominated by OS jitter, so it is not a WCET. The p99.99 is given for context only.
4. The demo is a simplified planar point-mass model with a simplified catch box; its success rates are illustrative and must not be compared with Chapter 19.
5. Engine-out result depends on the assumed mass and reference profile (Chapter 16 values) and ignores relighting other engines, which the real vehicle may do.
