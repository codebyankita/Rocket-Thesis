# Reviewer-2 note: Chapter 14

**Verdict:** a sound single-axis control chapter with the right warnings. It is not yet a validated booster controller. Fix before Chapter 19 relies on it:

1. **Rigid body only.** No bending, no slosh, no tail-wags-dog (the engine's inertia reacting on the vehicle when it gimbals fast). On a 70 m booster these limit the bandwidth. At least one bending mode and a slosh pendulum should be added in Chapter 16, with a bending filter, and the 12 dB flex margin checked.
2. **Single-axis design.** Roll is not designed; it matters for a catch (the catch points must face the arms). Roll authority with 3 engines comes only from differential gimbal; quantify it.
3. **Most actuator numbers are assumed.** Gimbal range, rate and bandwidth, fin size and coefficients, thruster size are not public. Chapter 19 must vary them and report sensitivity.
4. **Hover at minimum throttle depends on one assumption** (25 t of propellant). With more propellant the booster cannot hover on 3 engines at all; with less, it must hover above minimum. State this wherever the result is used.
5. **Fixed gains.** Mass and inertia change during the burn; the gains should be scheduled. The margins are computed at one condition only.
6. **The descent profile is crude** (no lift, no fin drag, no entry burn). Fig. 14.3 shows the trend, not Super Heavy's real dynamic pressure.
7. **Allocation uses a box approximation** of the gimbal cone and small angles. Fine for the trend; check against the exact cone (an SOCP) in Chapter 16.
8. **Pulse modulation of thrusters, throttle lag, and engine start/stop transients** are not modelled.
