# Claims ledger: Chapter 15, Flight Software Architecture and Engineering

| Claim | Label | Source |
|---|---|---|
| Rate-monotonic utilisation bound n(2^(1/n)-1) | P | Liu and Layland 1973, JACM 20(1) |
| Power of Ten rules | P | Holzmann 2006, IEEE Computer 39(6):95-99 (rule list read via SciTools copy) |
| NPR 7150.2 classes A-F, quoted definitions; safety-critical at least Class D | P | NASA SWEHB, SWE-020 page |
| NASA-STD-8739.8 software assurance/safety | E | cited by name only |
| cFS: generic framework, cFE+OSAL+PSP+apps, Apache 2.0, Linux/RTEMS/VxWorks builds | P | github.com/nasa/cFS |
| F Prime: multi-mission framework, open source 2017, Ingenuity, CubeSats | P | JPL news 2021-07-08 |
| SpaceX: C++ for vehicle control, Python tools, JS/HTML/CSS displays; own Linux kernel copy "mostly unmodified" (June 2020 AMA) | E | The New Stack 2020-10-11 |
| Falcon 9 three dual-core x86 processors, disagreements discarded | E | same article, unattributed |
| Falcon 9 triple-redundant computers | E | Wikipedia Falcon 9 |
| 2017 convex-optimisation landing guidance | E | Nextgov 2017 |
| Flight 5 misconfigured abort | E | Space.com 2024 |

Model results (make_ch15.py): voting experiment (average max error 32 mrad/s; median 21; naive FDIR isolates healthy channel at 14.3 s; with model tie-breaker the drifting channel is isolated at 19.2 s); Python timing: navigation ~50-180 us, allocation ~150-290 us, trigger ~340-470 us per 10 ms step; guidance re-plan times from Chapter 18 logs.

Assumptions: sensor noise, failure modes, thresholds, persistence 20 samples, model-estimate noise (5x); security discussion is general practice, not sourced to a specific standard.
