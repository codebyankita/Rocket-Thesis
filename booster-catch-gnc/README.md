# booster-catch-gnc

Code, data and LaTeX source for the thesis

**Catching a Falling Rocket: The Physics, Engineering and Software of Reusable Launch Vehicles, with Convex-Optimization Guidance for Tower-Caught Boosters**

Authors: **Ankita Virani** and **Mohit Kapadiya** · November 2026 · Text CC BY 4.0, code MIT

The compiled thesis is `thesis/main.pdf`. Every number in it that the thesis computes is written into the text by the code in this repository, and every factual claim carries a label: [P] primary source, [E] secondary source or estimate, [M] computed here, [A] assumption or argument. The claims ledgers and Reviewer-2 notes for each chapter are in `docs/`.

## What the thesis asks and finds

**Question.** Under wind, engine and navigation uncertainty, does a 6-DoF successive-convexification guidance law (S) that enforces a catch envelope derived from the tower geometry catch a simulated Super Heavy-class booster more often than a tuned classical law (C) and a 3-DoF convex MPC aiming at a position-and-velocity box (B)? The question, hypotheses and analysis were pre-registered in `docs/preregistration.md` before the laws existed.

**Answer (Chapter 19).** In 1000 paired test flights: S 63.4 %, C 47.5 %, B 33.7 %. Both pre-registered hypotheses are supported. Exploratory analyses added afterwards (amendments A8 to A10) qualify this: S's lead shrinks when its plans are delayed by their real computation time and disappears with longer delays, it is gone at a steady 10 m/s wind and reversed at 15 m/s, and on flights that both S and C caught the two use about the same propellant. The thesis states the answer as conditional on fast re-planning and light to moderate wind.

## Layout

```
sim/          physics: constants, US76 atmosphere, rocket formulas, 2-D ascent model, quaternions,
              6-DoF rigid-body dynamics, figure style and the macro writer (report.py)
nav/          IMU and GNSS models, Allan deviation, Kalman and error-state filters (Ch. 11)
control/      vehicle, PID attitude control and margins, actuator authority, thrust allocation (Ch. 14)
guidance/     LCvx and SCvx solvers (Ch. 13); catch guidance laws C, B and S (Ch. 18)
capture/      catch envelope: geometry, exact margins, convex constraints (Ch. 17)
simulator/    config.py (all parameters), flight.py (6-DoF closed loop, Ch. 16),
              fasttruth.py (Numba truth model) and campaign.py (dispersions, trigger, scoring, Ch. 18-19)
cpp/          header-only C++ core of law C and its benchmark (Ch. 20)
web/          catch_demo.html, the browser demo (Ch. 20)
data/         NASA 6-DoF check-case data used in gate 2 (Ch. 16)
tests/        pytest unit tests
notebooks/    Chapter 2 worked-example notebook
tools/        thesis structure generator and appendix generator (make_appendices.py)
docs/         pre-registration, literature search, claims ledgers, Reviewer-2 notes, release notes
thesis/
  main.tex, structure.tex, references.bib, main.pdf
  frontmatter/, appendices/
  chNN/       one folder per chapter: chNN.tex, chNN_numbers.tex (generated macros),
              figures/ (the chapter's script and its out/ folder), tikz/ (drawn figures)
  ch18/tuning/   tuning logs of Chapter 18 (resumable)
  ch19/runs/     flight logs of the Chapter 19 campaign and exploratory runs (resumable)
```

## Install

Python 3.11 or later (tested with 3.13), a TeX distribution with `latexmk`, `pdflatex` and BibTeX, and `g++` for Chapter 20.

```bash
pip install -r requirements.txt
# rocketcea needs a Fortran compiler (e.g. apt install gfortran) to build.
# gate 2 of Chapter 16 also uses Basilisk (bsk); the Chapter 20 demo batch uses Playwright:
python -m playwright install chromium
```

## Reproduce the thesis

```bash
make test          # unit tests (under a minute)
make all           # every number, figure, appendix table and the PDF, from the saved logs
```

`make all` reruns every chapter script, but not the two long simulations; it uses their saved logs in `thesis/ch18/tuning/` and `thesis/ch19/runs/`. On a two-core machine it takes about an hour, most of it the Chapter 16 Monte Carlo and the Chapter 13 gate-1 checks. Single chapters: `make ch05`, `make ch19`, and so on (see the `Makefile`).

The long simulations can be rerun from scratch (several hours each on two cores; both resume where they stopped):

```bash
make ch18-tune       # tuning of laws C, B and S on tuning seeds 100000-100199
make ch19-campaign   # pre-registered campaign: test seeds 0-999 and the secondary conditions
```

The exploratory analyses of Chapter 19 are separate scripts: `thesis/ch19/explore_delay.py`, `explore_fast.py`, `explore_wind.py`, `diag_wind.py` and `diag_wind_fb.py`, each documented at the top of the file.

## Demo

Open `web/catch_demo.html` in any browser: fly the last 25 seconds of a catch with your own wind, gusts, navigation error and engine failure. It is a simplified teaching model, not the thesis simulator.

## Licence and citation

- Code: MIT (`LICENSE`).
- Thesis text, figures and documents: CC BY 4.0 (`LICENSE-text`).
- Please cite using `CITATION.cff` (GitHub shows a "Cite this repository" button).

## Status

Complete. Known limitations of the model and the comparison are listed in Chapters 19 and 24. How to make a public release is described in `docs/RELEASE.md`.
