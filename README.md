# Catching a Falling Rocket

**The Physics, Engineering and Software of Reusable Launch Vehicles, with Convex-Optimization Guidance for Tower-Caught Boosters**

Ankita Virani and Mohit Kapadiya · November 2026

[![Thesis PDF](https://img.shields.io/badge/thesis-PDF-blue)](Catching_a_Falling_Rocket.pdf)
[![Code: MIT](https://img.shields.io/badge/code-MIT-green)](LICENSE)
[![Text: CC BY 4.0](https://img.shields.io/badge/text-CC%20BY%204.0-lightgrey)](LICENSE-text)
<!-- After the Zenodo record exists, paste its DOI badge here. -->

An independent technical thesis with fully open code. It explains how reusable rockets work, from first principles to flight software, and then answers one research question with a simulator built for it:

> Under realistic wind, engine and navigation uncertainty, which guidance approach most reliably delivers a large booster into a tower-catch envelope, and at what propellant and computing cost?

**Read the thesis:** [`Catching_a_Falling_Rocket.pdf`](Catching_a_Falling_Rocket.pdf)

## Main result

Three guidance laws were compared in a campaign of 1000 paired simulated flights of a Super Heavy-class booster. The question, hypotheses, catch definition, dispersions, seeds and analysis were pre-registered before the laws existed ([`preregistration.md`](booster-catch-gnc/docs/preregistration.md)).

| Guidance law | Catch rate |
|---|---|
| S: 6-DoF successive convexification enforcing the full catch envelope | 63.4 % |
| C: tuned classical law with re-planning and wind estimation | 47.5 % |
| B: 3-DoF convex MPC aiming at a position-and-velocity box | 33.7 % |

S beats C by 15.9 percentage points (97.5 % interval 11.9 to 20.0) and B by 29.7 points; both pre-registered hypotheses are supported. Exploratory tests, reported in full, make the conclusion conditional: S's lead shrinks when its plans arrive after a realistic computation delay, disappears at 0.6 s, and is gone in a steady 10 m/s wind and reversed at 15 m/s. All results are for an assumed vehicle and envelope; SpaceX's real vehicle data and flight software are proprietary and are not reproduced.

## What is inside the thesis

25 chapters in five parts:

1. **How a rocket works:** physics of rocket flight, engines and propulsion, structures and manufacturing, atmosphere and heating, flight in space, the SpaceX fleet (Falcon 9, Falcon Heavy, Dragon, Starship), a complete mission from launch to catch.
2. **Guidance, navigation, control and flight software:** control basics, rigid-body dynamics, navigation and state estimation, optimization, guidance algorithms (lossless convexification, successive convexification), control and actuation, flight software architecture.
3. **Contribution:** simulator design and validation (including NASA 6-DoF check cases), the capture envelope, the guidance laws, the pre-registered campaign, real-time C++ implementation and a browser demo.
4. **Beyond recovery:** ground systems, scaling up and rocket transport, safety, reliability, regulation and environment.
5. **Conclusions:** limitations, future work and summary.

Every number computed by the thesis is written into the text by the code, and every factual claim is labelled [P] primary source, [E] secondary source or estimate, [M] computed here, or [A] assumption.

## Repository layout

```
Catching_a_Falling_Rocket.pdf   the thesis
booster-catch-gnc/              all code, data, logs and the LaTeX source
  sim/ nav/ control/ guidance/ capture/ simulator/   Python models and guidance laws
  cpp/                          header-only C++ guidance core (Chapter 20)
  web/catch_demo.html           interactive browser demo
  tests/                        unit tests
  docs/                         pre-registration, literature search, claims ledgers and review notes per chapter
  thesis/                       LaTeX source, one folder per chapter, saved simulation logs
LICENSE                         MIT (code)
LICENSE-text                    CC BY 4.0 (thesis text, figures, documents)
CITATION.cff                    how to cite
```

## Reproduce

```bash
cd booster-catch-gnc
pip install -r requirements.txt
make test     # unit tests
make all      # every number, figure, table and the PDF, from the saved logs
```

Details, optional dependencies and the long simulation commands are in [`booster-catch-gnc/README.md`](booster-catch-gnc/README.md).

## Cite

Use the "Cite this repository" button on GitHub, or:

> Virani, A. and Kapadiya, M. (2026). *Catching a Falling Rocket: The Physics, Engineering and Software of Reusable Launch Vehicles, with Convex-Optimization Guidance for Tower-Caught Boosters.* https://github.com/codebyankita/Rocket-Thesis

## Licence

Code: [MIT](LICENSE). Thesis text, figures and documentation: [CC BY 4.0](LICENSE-text).
