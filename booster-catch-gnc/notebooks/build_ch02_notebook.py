"""Builds notebooks/ch02_physics.ipynb (run from repo root:
python notebooks/build_ch02_notebook.py). The notebook walks through every
worked example of Chapter 2 step by step."""
import nbformat as nbf

nb = nbf.v4.new_notebook()
md, code = nbf.v4.new_markdown_cell, nbf.v4.new_code_cell
cells = [
    md("# Chapter 2: The Physics of Rocket Flight, worked examples\n\n"
       "Each section matches a worked example (W1 to W8) in `thesis/ch02/ch02.tex`.\n"
       "Labels: **[P]** public, **[E]** public estimate, **[M]** model, **[A]** assumption.\n\n"
       "The reference vehicle is *Falcon 9-class*: close to public figures, not a model of the real Falcon 9."),
    code("import sys, json, pathlib\n"
         "ROOT = pathlib.Path.cwd().parent if pathlib.Path.cwd().name == 'notebooks' else pathlib.Path.cwd()\n"
         "sys.path.insert(0, str(ROOT))\n"
         "import numpy as np\n"
         "from sim.constants import G0, R_EARTH, MU_EARTH, OMEGA_EARTH, LAT_LC39A_DEG, LAT_STARBASE_DEG\n"
         "from sim.atmosphere import atmosphere\n"
         "from sim.rocket import *\n"
         "from sim.vehicles import falcon9_class, AREA\n"
         "s1, s2 = falcon9_class()"),
    md("## W1: one first-stage engine\n"
       "Given: sea-level thrust 845 kN [P]; Isp 282 s sea level, 311 s vacuum [E].\n\n"
       "Mass flow from $F_{SL} = \\dot m\\, c_{SL}$, vacuum thrust from $c_{vac}$, exit area from "
       "$A_e = (F_{vac}-F_{SL})/p_{SL}$ (Eq. 2.thrust_alt)."),
    code("c_sl, c_vac = c_from_isp(282), c_from_isp(311)\n"
         "mdot = 845e3 / c_sl\n"
         "F_vac = mdot * c_vac\n"
         "A_e = (F_vac - 845e3) / 101325\n"
         "print(f'mdot = {mdot:.1f} kg/s, F_vac = {F_vac/1e3:.0f} kN, A_e = {A_e:.3f} m^2, D_e = {2*np.sqrt(A_e/np.pi):.2f} m')\n"
         "for z in (0, 10e3, 30e3):\n"
         "    print(f'  thrust at {z/1e3:4.0f} km: {thrust_at_pressure(F_vac, A_e, atmosphere(z)[1])/1e3:.0f} kN')"),
    md("## W2: the first stage alone\n$\\Delta v = c\\ln(m_0/m_f)$ with dry 22.2 t and propellant 410.9 t [E]."),
    code("m0, mf = s1.m_dry + s1.m_prop, s1.m_dry\n"
         "print(f'mass ratio {m0/mf:.2f}; dv(vac c) = {delta_v(c_vac, m0, mf):.0f} m/s; dv(SL c) = {delta_v(c_sl, m0, mf):.0f} m/s')"),
    md("## W3: why single-stage-to-orbit is hard"),
    code("frac = propellant_fraction_for(9300, c_vac)\n"
         "print(f'propellant fraction needed: {100*frac:.1f}%  -> everything else must fit in {100*(1-frac):.1f}%')\n"
         "print(f'stage-1 dry fraction: {100*s1.m_dry/(s1.m_dry+s1.m_prop):.1f}%')"),
    md("## W4: two stages to orbit (full ascent model)\n"
       "The full payload-optimised solve takes a few minutes, so we load its saved results "
       "(regenerate with `python -m sim.ch02_results`). Then we re-fly the trajectory to check the loss identity."),
    code("N = json.loads((ROOT / 'thesis/ch02/figures/out/ch02_numbers.json').read_text())\n"
         "print(f\"payload {N['payloadExp']/1e3:.2f} t; ideal dv {N['dvIdealOne']:.0f} + {N['dvIdealTwo']:.0f} = {N['dvIdealTotal']:.0f} m/s; losses {N['lossTotal']:.0f} m/s\")\n"
         "from sim.point_mass_2d import fly_two_stage\n"
         "from sim.ch02_results import KICK\n"
         "b1, b2 = fly_two_stage(s1, s2, N['payloadExp'], N['ltA'], N['ltB'], kick=dict(KICK, alpha_kick_deg=N['kickDeg']))\n"
         "f1, f2 = b1.final, b2.final\n"
         "print(f\"MECO: {f1['v']:.0f} m/s, {f1['h']/1e3:.1f} km, gamma {np.degrees(f1['gamma']):.1f} deg\")\n"
         "print(f\"orbit insertion: {f2['v']:.1f} m/s at {f2['h']/1e3:.2f} km (target {v_circular(R_EARTH+200e3):.1f} m/s)\")\n"
         "for name, f, b in (('stage 1', f1, b1), ('stage 2', f2, b2)):\n"
         "    ideal = delta_v(s1.c_vac if name=='stage 1' else s2.c_vac, b.y[4,0], f['m'])\n"
         "    gained = f['v'] - b.y[0,0]\n"
         "    losses = f['L_grav'] + f['L_drag'] + f['L_steer'] + f['L_press']\n"
         "    print(f'{name}: ideal {ideal:.2f} = gained {gained:.2f} + losses {losses:.2f}  (error {ideal-gained-losses:+.3f} m/s)')"),
    md("## W5: can the booster hover?"),
    code("m_land = s1.m_dry + 2000  # [A]\n"
         "print(f'hover flow {hover_mass_flow(m_land, c_sl):.1f} kg/s = {100*hover_mass_flow(m_land, c_sl)/s1.mdot_engine:.0f}% of one engine')\n"
         "print(f'min thrust (40% [E]) / weight = {0.4*845e3/(m_land*G0):.2f}  -> cannot hover')"),
    md("## W6: landing-burn timing"),
    code("_, _, rho, _ = atmosphere(0)\n"
         "v_t = np.sqrt(2*m_land*G0/(rho*1.0*AREA))   # Cd = 1.0 [A]\n"
         "for n in (1, 3):\n"
         "    a = n*845e3/m_land\n"
         "    print(f'{n} engine(s): ignite at {stopping_distance(v_t, a):.0f} m, burn {stopping_time(v_t, a):.2f} s, decel {(a-G0)/G0:.1f} g')\n"
         "print(f'terminal speed {v_t:.0f} m/s; 0.5 s late = {0.5*v_t:.0f} m lower')"),
    md("## W7: Earth's rotation"),
    code("for name, lat in (('equator', 0), ('Starbase', LAT_STARBASE_DEG), ('LC-39A', LAT_LC39A_DEG)):\n"
         "    print(f'{name:9s} {earth_rotation_speed(lat):6.1f} m/s')"),
    md("## W8: the price of reuse\nReserve from Eq. (2.reserve); payloads from the saved full solve."),
    code("for k in ('Ship', 'Rtls', 'Catch'):\n"
         "    print(f\"{k:6s} reserve {N['reserve'+k]/1e3:5.1f} t  payload {N['payload'+k]/1e3:5.2f} t  penalty {N['penalty'+k]:4.1f}%\")\n"
         "print('check: reserve for a 745 m/s return with dry 22.2 t ->', round(s1.m_dry*(np.exp(245/c_sl)*np.exp(500/c_vac)-1)), 'kg')"),
]
nb["cells"] = cells
nbf.write(nb, "notebooks/ch02_physics.ipynb")
print("wrote notebooks/ch02_physics.ipynb")
