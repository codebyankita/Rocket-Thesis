# Claims ledger: Chapter 5, Atmosphere, Aerodynamics and Heating

| Claim | Label | Source |
|---|---|---|
| US76 layer structure, base pressures 22632.06 / 5474.889 / 868.0187 / 110.9063 Pa at 11/20/32/47 km geopotential | P | US Standard Atmosphere 1976 |
| Falcon 9 max-Q at T+1:13, "a few seconds after passing the speed of sound"; "entry burn to slow down for landing" | E | Spaceflight Now Starlink timeline, 2020-01-06 |
| Slender-body + crossflow normal force | P/E | Jorgensen 1977 (Chapter 16 ledger) |
| Grid fins: Soviet 1950s (Belotserkovskiy), Soyuz LES, short chord/low hinge moment, poor transonic, Falcon 9 2014 tests and Dec 2015 landing | E | Wikipedia "Grid fin" (many statements uncited) |
| Titanium grid fins June 2017: aluminium replaced each flight, caught fire; cast single piece; heavier; more control authority; reusable indefinitely | E | Spaceflight Now 2017-06-25 quoting Musk |
| Super Heavy Block 3: three grid fins, 1.5x larger | E | Wikipedia Super Heavy citing SpaceX (Chapter 17 ledger) |
| Stagnation heating proportional to sqrt(rho/rn) v^3 | P | Sutton and Graves 1971, NASA TR R-376 |
| k = 1.7415e-4 SI for air | E | commonly quoted value; not checked in the report itself |
| Dryden/von Karman turbulence in MIL-F-8785C | E | cited by name only |

Model results (make_ch05.py): US76 check error 0.0005 %; ascent model max-Q 40 kPa at 65 s, 10.9 km, Mach 1.56; Mach 1 at 51 s; empty-booster terminal speed 244 m/s at sea level; vertical fall from 70 km: peak heat 41 / 91 / 256 kW/m^2 and 4.7 / 7.6 / 14.6 g for 0.6 / 1.2 / 2.0 km/s starts.

Assumptions: booster 275 t, Cd 1.2, rn 4.5 m, vertical path; gust sigma 1.5 m/s, tau 5 s; CP above CoM argument is qualitative.
