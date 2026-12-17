# Reviewer-2 note: Chapter 11

**Verdict:** sound as a teaching chapter, and it delivers what Part III needs: a navigation error model with numbers. The weak points are listed so that they are fixed before Chapter 19 relies on them.

1. **White GNSS errors in the main cases.** Real RTK errors are also time-correlated (multipath near a steel tower is a prime suspect). The SPS correlated case shows that this can make the filter overconfident by a factor of about 15. Chapter 16 must use correlated GNSS errors for every case, and tune the filter for them (for example with GNSS error states, or by inflating R).
2. **Missing IMU error terms.** Scale factor, misalignment, g-sensitivity and vibration rectification are left out. During a landing burn (high vibration, specific force up to 2 to 3 g), scale factor can matter: 300 ppm × 20 m/s² = 6 mg, larger than the 1 mg bias. Add them before Chapter 19.
3. **Lever arms.** The IMU, the GNSS antenna and the catch pins are tens of metres apart on a 70 m booster. A rotating vehicle with a lever arm sees extra acceleration and velocity. This must be modelled, because the catch condition is about the catch pins, not the centre of mass.
4. **The catch point moves.** The tower arms move, and the catch point is relative to the arms. "Navigation" for a catch is relative navigation. GNSS with a base at the tower gives the tower base, not the arm position.
5. **Monte Carlo size.** 50 runs per case gives about ±10% on an RMS, and nothing reliable on 99th percentiles. That is why the text uses 3×RMS. Chapter 19 needs about 1000 runs per cell for tail statistics.
6. **The 1-D NEES result depends on the random seeds** (88% to 100% of time steps inside the band across three seed sets). The text reports this.
7. **The trajectory is kinematic**, not flown by guidance. Closed-loop effects (guidance reacting to navigation errors) come in Chapter 16.
8. **Observability.** With a nearly vertical, steady thrust, heading about the long axis is weakly observable. Roll matters for a catch (the catch pins must face the arms). Add a roll sensor or heading aid, or show that roll errors stay small.
