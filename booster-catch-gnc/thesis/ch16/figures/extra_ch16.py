"""Chapter 16: tracker miss with no air at all (separates the tail-wag effect from aerodynamics).
Run: python -m thesis.ch16.figures.extra_ch16   (about 20 s)"""
from sim.report import write_macros
from simulator.config import SimConfig
from simulator.flight import run_flight

f = run_flight(SimConfig(dispersions=False, nav_truth=True, cd_axial=0.0, cd_side=0.0,
                         wind_steady=(0.0, 0.0, 0.0)), 1)["final"]
N = dict(vacHor=f["hor_err"], vacSpeed=f["speed"])
write_macros(16, "Nx", N, [("vacHor", "vacHor", 1, 1), ("vacSpeed", "vacSpeed", 1, 2)], stem="ch16_extra_numbers")
print(N)
