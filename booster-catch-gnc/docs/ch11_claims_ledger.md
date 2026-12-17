# Claims ledger: Chapter 11, Navigation and State Estimation

Labels: P = primary source, E = secondary or partly verified, M = our model result, A = our assumption. Checked 2026-10-27.

## Sourced facts

| Claim | Label | Source |
|---|---|---|
| GPS SPS accuracy ≤ 8 m horizontal, ≤ 13 m vertical (95%, global average) | P | gps.gov, 2020 SPS Performance Standard: https://gps.gov/systems/gps/performance |
| HG1700-AG58: gyro bias drift 1.0 °/h, ARW 0.125 °/√h, accel bias 1.0 mg, VRW 0.02 m/s/√h, 100 Hz | P | NovAtel OEM7 docs: https://docs.novatel.com/OEM7/Content/Technical_Specs_IMU/HG1700_IMU_Performance.htm |
| GNSS receiver: 1.2 m single point L1/L2, RTK 1 cm + 1 ppm (RMS), velocity < 0.03 m/s, up to 100 Hz | P | NovAtel OEM7720 product sheet: https://www.gnss.ca/brochures/oem7720-product-sheet.html |
| Radar altimeter: ±1.5 to 3 ft below 100 ft; ±2 to 3% from 100 to 500 ft; 10 to 60 Hz | P | Frick (Honeywell), AVSI 2021 |
| IMU grade ranges; consumer gyro bias 0.1 °/s | E | El-Sheimy and Youssef 2020, Satellite Navigation 1:2 (table read through the journal site; values partly garbled there) |
| Falcon 9 landing dispersions: "10 meters or better" (drone ship), "30 meters or better" (Cape) | P | Blackmore 2017, NAE Frontiers of Engineering, pp. 33-42 |
| GPS "a great asset for Earth landing"; terrain-relative navigation for Mars landings | P | Blackmore 2017 |
| Kalman 1960, J. Basic Eng. 82:35-45 | P | first page checked |
| NASA Ames turned the Kalman filter into a practical tool, including the EKF and square-root forms | P | McGee and Schmidt 1985, NASA TM-86847 (abstract) |
| Multiplicative EKF: quaternion nominal estimate plus three-component error | P | Markley and Bauer 2002, NTRS 20020060647 (abstract) |
| Error-state equations | P | Solà 2017, arXiv:1711.02508 |
| Allan variance for IMU errors | E | Hou 2004, MSc thesis, University of Calgary (abstract) |
| Catch tolerances of 1 m and 10 m used by public simulators | P | GitHub READMEs (Aidenn8, Hypnotic008, DionisMuzenitov), read 2026-10-27 |

## Not found (stated as such in the text)

- The navigation sensors of Super Heavy, and how it measures its position relative to the tower.
- Any data on GNSS signal loss near the catch tower.

## Assumptions

| Assumption | Value | Why / effect |
|---|---|---|
| Sensor suite | tactical IMU, RTK with base at the tower, radar altimeter | Plausible and documented; not confirmed for Super Heavy |
| Bias instability | Gauss-Markov, τ = 300 s; σ = half the datasheet bias drift | Datasheet gives one "bias drift" number |
| Navigation-grade and consumer values | Table 11.1 | Inside or near published ranges |
| Altimeter ± figures read as 2σ | σ = max(0.23 m, 1% of height) | Datasheets do not state the confidence level |
| SPS per-axis 1σ | 8/2.45 m horizontal, 13/1.96 m vertical | Conversion assumes Gaussian errors |
| GNSS rates | 10 Hz GNSS, 20 Hz altimeter | Inside the published ranges |
| GNSS errors | white in the main cases; one case with τ = 300 s correlation | Real errors are correlated; this case shows the effect |
| Trajectory | last 25 s, from 1200 m up and 300 m to the side, quintic path, tilt ≤ 7.8° | Teaching case, not a Super Heavy trajectory |
| Initial errors | 2 m, 0.2 m/s, 0.5° (1σ) | Typical after a GNSS-aided coast |
| GNSS outage | last 10 s | Stress test; no data on real outages |
| Model simplifications | flat non-rotating Earth; no lever arm, scale factor, misalignment or vibration; IMU at the CoM | See the limitation note |

## Model results quoted in the text

All are macros in `thesis/ch11/ch11_numbers.tex` (prefix `\Nn`), with a JSON copy in `thesis/ch11/figures/out/`. The error-budget runs are in `thesis/ch11/figures/out/ch11_budget.json`.
