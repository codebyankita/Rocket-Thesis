# Claims ledger: Chapter 6, Flight in Space

| Claim | Label | Source |
|---|---|---|
| GM of Earth, Moon, Mars, Sun; AU | P | JPL SSD Astrodynamic Parameters (DE440) |
| Kepler's laws, vis-viva, orbital elements, Hohmann (better than bi-elliptic below radius ratio ~12), plane change 2v sin(i/2), Clohessy-Wiltshire, patched conics, entry corridor concept | P (textbook) | Curtis 2020 |
| LEO 400 km: 7.67 km/s, 92.6 min; LEO-GEO 2.40+1.46 = 3.85 km/s; with 28.5 deg combined 4.22 km/s; pure LEO plane change 3.78 km/s | M | make_ch06.py |
| TLI 3.08 km/s, 4.98 days; LOI 0.82 km/s (100 km); ideal landing 1.63 km/s; TMI 3.57 km/s, v_inf 2.94 km/s, C3 8.67; 259 days; Mars entry 5.60 km/s at 125 km; synodic period 26 months | M | make_ch06.py (ideal coplanar circular orbits) |
| Deorbit from 400 km to 50 km perigee: 102 m/s; speed at 120 km 7.89 km/s | M | make_ch06.py |
| Refill example: ship 120 t dry, 100 t payload, Isp 380 s, 1500 t prop, 50 t left, 100 t per tanker -> 0.76 km/s left, 7.66 km/s full, 353 t for TMI, 4 tankers; 15 for a full refill | A (inputs) / M | authors' round numbers, not SpaceX data |
| ISS altitude about 400 km; GEO radius 42164 km; Cape Canaveral latitude 28.5 deg; Moon distance 384400 km; Mars a = 1.5237 AU; mean radii | E | standard values |
| Crew Dragon first American spacecraft to dock autonomously with ISS, 3 Mar 2019; crew can take manual control | E | Military & Aerospace Electronics 2019-03-05 |
| HLS plan: tanker aggregation in LEO, ship-to-ship hoped first half 2025, ~1 launch/week/pad "great", Flight 3 internal transfer ~5 %, boil-off unknown, ship-to-ship needs docking and fluid coupling | E (reported, dated Nov 2024) | Spaceflight Now 2024-11-01 (K. Chojnacki, NASA) |
| Settling thrust, boil-off, gauging difficulty; thermal attitude | A | general explanation, unsourced detail avoided |
