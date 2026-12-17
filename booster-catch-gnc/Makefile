PY ?= python3

.PHONY: all skeleton numbers figures ch03 ch04 ch05 ch06 ch07 ch08 ch09 ch10 ch11 ch12 ch13 ch14 ch15 gate2 ch16 ch17 ch18 ch18-tune ch19 ch19-campaign ch20 ch21 ch22 ch23 answers appendices gate1 gate1-checks gate1b gate1-summary notebook test thesis clean

# 'all' rebuilds every number and figure from saved logs. The long computations (Chapter 18 tuning,
# Chapter 19 campaign, several hours on 2 cores) are separate: make ch18-tune ch19-campaign.
all: test numbers figures ch03 ch04 ch05 ch06 ch07 ch08 ch09 ch10 ch11 ch12 ch13 ch14 ch15 gate2 ch16 ch17 ch18 ch19 ch20 ch21 ch22 ch23 answers appendices notebook thesis

skeleton:
	$(PY) tools/make_skeleton.py

numbers:
	$(PY) -m sim.ch02_results

figures:
	$(PY) -m thesis.ch02.figures.make_figures

ch10:
	$(PY) -m thesis.ch10.figures.make_ch10

# Chapter 11: navigation (about 4 minutes)
ch11:
	$(PY) -m thesis.ch11.figures.make_ch11

ch12:
	$(PY) -m thesis.ch12.figures.make_ch12

# Chapter 13 includes gate 1 (reproduction of Szmuk and Acikmese 2018), about 3 minutes
ch13 gate1:
	$(PY) -m thesis.ch13.figures.make_ch13

# Gate 1 follow-up (Section 13.7): solver check (~6 min), unstated-input sweep (~3 min),
# best-match rerun (~3 min), then the summary macros and sweep figure
gate1-checks:
	$(PY) -m thesis.ch13.figures.gate1_checks solvers
	$(PY) -m thesis.ch13.figures.gate1_checks sweep
	$(PY) -m thesis.ch13.figures.gate1_checks bestmatch
	$(MAKE) gate1-summary

# Gate 1b: Malyuta et al. (2021) Figure 10, about 1 minute
gate1b:
	$(PY) -m thesis.ch13.figures.gate1b_malyuta

gate1-summary:
	$(PY) -m thesis.ch13.figures.gate1_summary

# Chapter 14: control and actuation (about 10 seconds)
ch14:
	$(PY) -m thesis.ch14.figures.make_ch14

# Chapter 16: gate 2 checks (needs Basilisk: pip install bsk; ~3 min), then figures and Monte Carlo (~30 min)
ch17:
	$(PY) -m thesis.ch17.figures.make_ch17

gate2:
	$(PY) -m thesis.ch16.figures.gate2
	$(PY) -m thesis.ch16.figures.v6_nasa

ch16:
	$(PY) -m thesis.ch16.figures.make_ch16
	$(PY) -m thesis.ch16.figures.extra_ch16

ch03:
	$(PY) -m thesis.ch03.figures.make_ch03
ch04:
	$(PY) -m thesis.ch04.figures.make_ch04
ch05:
	$(PY) -m thesis.ch05.figures.make_ch05
ch06:
	$(PY) -m thesis.ch06.figures.make_ch06
ch07:
	$(PY) -m thesis.ch07.figures.make_ch07
ch08:
	$(PY) -m thesis.ch08.figures.make_ch08
ch09:
	$(PY) -m thesis.ch09.figures.make_ch09
ch15:
	$(PY) -m thesis.ch15.figures.make_ch15

# Chapter 18: tuning (hours; resumable) and figures/numbers from the logs
ch18-tune:
	$(PY) -m thesis.ch18.tune C
	$(PY) -m thesis.ch18.tune B
	$(PY) -m thesis.ch18.tune S
ch18:
	$(PY) -m thesis.ch18.figures.lessons
	$(PY) -m thesis.ch18.figures.make_ch18

# Chapter 19: pre-registered campaign (hours; resumable), then the pre-registered analysis
ch19-campaign:
	$(PY) -m thesis.ch19.campaign main
	$(PY) -m thesis.ch19.campaign secondary
ch19:
	$(PY) -m thesis.ch19.figures.make_ch19
	$(PY) -m thesis.ch19.figures.explore_summary
	$(PY) -m thesis.ch19.figures.explore_fast_summary
	$(PY) -m thesis.ch19.figures.explore_wind_summary
	$(PY) -m thesis.ch19.figures.review_extra

ch20:
	$(PY) -m thesis.ch20.figures.make_ch20
	$(PY) -m thesis.ch20.figures.demo_batch
ch21:
	$(PY) -m thesis.ch21.figures.make_ch21
ch22:
	$(PY) -m thesis.ch22.figures.make_ch22
ch23:
	$(PY) -m thesis.ch23.figures.make_ch23
answers:
	$(PY) -m thesis.appendices.answers
appendices:
	$(PY) tools/make_appendices.py

notebook:
	$(PY) notebooks/build_ch02_notebook.py
	$(PY) -m jupyter nbconvert --to notebook --execute --inplace notebooks/ch02_physics.ipynb

test:
	$(PY) -m pytest -q tests

thesis:
	cd thesis && latexmk -g -pdf -interaction=nonstopmode main.tex

clean:
	cd thesis && latexmk -C
