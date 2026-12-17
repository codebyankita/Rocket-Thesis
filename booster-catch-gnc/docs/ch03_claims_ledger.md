# Claims ledger: Chapter 3, Rocket Engines and Propulsion

Labels: P = primary, E = secondary, M = our model result, A = assumption. Checked 2026-11-04.

| Claim | Label | Source |
|---|---|---|
| Thrust equation, choked mass flow, exit conditions | P | NASA Glenn, Rocket Thrust Summary (updated 2021-05-13); Sutton and Biblarz 2017 |
| Raptor: full-flow staged combustion, two preburners (O-rich, F-rich), subcooled CH4/LOX | E | Wikipedia "SpaceX Raptor" (accessed 2026-11-04) |
| Raptor chamber pressure 250 / 300 / 330 bar (350 in tests) | E | same |
| Raptor 2: 230 tf SL, 258 tf vac, 1630 kg; Raptor 3: 250 tf SL (2452 kN), 275 tf vac, 1525 kg (May 2026 SpaceX update; Aug 2024 post said 280 tf) | E | same |
| Raptor 3 Isp 350 s; expansion ratio 34.34 (SL), 80 (vac); throttle 40-100 % | E | same |
| Methane reasons: cleaner burning, cost, Mars Sabatier production | E | same, citing Musk 2012 and NASA 2015 |
| Raptor 2 welds instead of flanges; Raptor 3 internal plumbing, no heat shield | E | same |
| >50 chambers melted, >20 engines exploded in tests; >1 Raptor/day by Nov 2022 | E | same |
| Torch igniters in preburners; no main-chamber igniter on Raptor 2 | E | same |
| Starship Flight 1: three booster engines shut down before liftoff | E | same |
| Merlin 1D: gas generator, fuel-rich, pintle injector, single-shaft turbopump, 9.7 MPa, 845/981 kN, Isp 282 s SL, MVac 348 s, MVac expansion 165, niobium radiatively cooled extension, throttle to ~40 %, TEA-TEB ignition, turbopump-powered hydraulic actuators | E | Wikipedia "SpaceX Merlin" (Isp flagged needs update) |
| Falcon 9 thrust values | P | SpaceX Falcon 9 page |
| RS-25: staged combustion, 2994 psia, 452.3 s vac, MR 6.03, expansion 69 | P | L3Harris RS-25 spec sheet (2024) |
| Draco 400 N, MMH/NTO, 300 s, 16 on Dragon | E | Wikipedia "SpaceX Draco", citing SpaceX |
| SuperDraco: 8 on Crew Dragon, ~71 kN, 20-100 % throttle, 6.9 MPa, printed Inconel regeneratively cooled chamber | E | Wikipedia "SuperDraco", citing SpaceX 2014 |
| Super Heavy electric TVC removes two hydraulic power units; methane leaks caused fires on Flight 1 | E | NASASpaceFlight, Sep 2023 |
| CRS-1 engine shutdown ~1:19 into flight, Dragon reached orbit, secondary payload low orbit | E | NASASpaceFlight, Oct 2012 |
| Falcon 9 cold-gas flip; Super Heavy thrusters on leftover tank gas | E | Spaceflight Now 2020; Wikipedia Super Heavy |

## Model results (make_ch03.py)

NASA CEA (RocketCEA, shifting equilibrium, ideal) and CoolProp. CH4/LOX 330 bar MR 3.6: Tc 3775 K, c* 1852 m/s, ideal Isp 368 s vac, 348 s SL (eps 34.34); max over MR 3.2-3.8 and 300-350 bar: 349 s SL; matched expansion ratio 35; mass flow at 2452 kN: 718 kg/s; throat ~23 cm. Propellant comparison at 100 bar, eps 40.

## Assumptions

Mixture ratios RP-1 2.36, CH4 3.6, H2 6.0; RP-1 density 810 kg/m3 [E typical]; fixed-volume stage example (1000 m3, 100 t dry); Summerfield separation criterion pe < 0.4 pa as a rough indicator.

## Not verified

Draco/SuperDraco engine cycle (removed from text); Raptor gimbal range and rate (not public).
