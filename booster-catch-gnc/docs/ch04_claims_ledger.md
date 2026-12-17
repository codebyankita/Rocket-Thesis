# Claims ledger: Chapter 4, Anatomy, Structures and Manufacturing

| Claim | Label | Source |
|---|---|---|
| Super Heavy section order (engines, LOX, CH4, interstage); single methane downcomer installed in LOX tank; common dome single part, more elliptical after Flight 2; LOX header tank for inner 13 engines; four chines with batteries, spin-start COPVs, CO2 tanks, aerodynamic lift | E | Wikipedia "SpaceX Super Heavy" (accessed 2026-11-04) |
| Starship rings 1.83 m tall, 3.97 mm wall, 9 m diameter; change to stainless Dec 2018 (cost, manufacture, heat, cryogenic strength); 30X alloy, a little over 3.6 EUR/kg; header tanks; hot staging from Flight 2 (18 Nov 2023); vented interstage integrated with forward dome on Block 3; >$3 billion invested Jul 2014-May 2023 | E | Wikipedia "SpaceX Starship" |
| Falcon 9: Al-Li tank walls and domes; all friction-stir welded tank; interstage carbon fibre aluminium-core with collets and pneumatic pusher; legs carbon fibre/aluminium honeycomb; nitrogen cold-gas thrusters; 12 separation attachment points reduced to 3 on v1.1 (2013); triple-redundant flight computers, triad stage computers, three voting computers per engine | E | Wikipedia "Falcon 9" |
| CRS-7: strut certified for 10,000 lb failed at about one-fifth; NASA review: industrial-grade cast part in critical load path | E | GovExec/Nextgov March 2018 |
| AMOS-6 (1 Sep 2016): COPV inside second-stage LOX tank burst; liner buckle, LOX in void, ignition by fibre breakage or friction; helium loaded warmer | E | Spaceflight Now 2017-01-06 |
| Thin-cylinder membrane stresses | P | standard result (Sutton and Biblarz 2017 for tank context) |

Model (make_ch04.py): 37 MN assumed axial load; 328 MPa compression unpressurised; 5.8 bar cancels it; hoop 453 / 680 MPa at 4 / 6 bar.

Assumptions: 2500 t above the LOX tank base, 1.5 g; pressures 2-6 bar illustrative; the downcomer drawn in the figure is schematic.
