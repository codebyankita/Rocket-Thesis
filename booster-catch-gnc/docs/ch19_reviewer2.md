# Reviewer-2 note: Chapter 19

1. Zero computation delay in the simulator favours S. The exploratory delayed-plan rerun (not pre-registered) shows S's advantage shrinks at 0.2 s and vanishes at 0.6 s; the headline must be read as conditional on fast re-planning.
2. Design effort was unequal (S got more design iterations; commanding planned attitude favours S by construction). A classical law with explicit pitch-rate control at the trigger was not built.
3. B is the authors' implementation of a box-envelope MPC, not the prior open-source projects themselves.
4. Envelope and vehicle are assumptions; only three envelope dimensions are varied.
5. One simulator, validated for its equations only.
6. The trigger margin (5 %) and window are fixed; a different trigger would change all rates.
7. Secondary conditions show S's lead is condition-dependent: reversed at 15 m/s wind and with a 5 s arm closing. The main campaign's uniform 0-10 m/s wind averages over this. The cause in strong wind (solver failures) is inferred from counts, not tested.
8. A9 (exploratory): at a delay equal to its measured re-plan time, S keeps a smaller lead whose 97.5 % interval includes zero on 200 seeds. Cutting iterations costs catches; dev seeds (50) did not reveal this, a reminder that small development sets mislead. Machine load during timing was not controlled.
9. A10: the soft-limit fix removed most solver failures but not the strong-wind weakness. The freeze-time lead comes from 40 development flights and is untested on test seeds.
