"""Single source of truth for the thesis structure (parts, chapters, sections).

Used by tools/make_skeleton.py to generate chapter stubs, and mirrored in
docs/01_thesis_index.md. Edit here, then regenerate.
"""

TITLE = "Catching a Falling Rocket"
SUBTITLE = ("The Physics, Engineering and Software of Reusable Launch Vehicles, "
            "with Convex-Optimization Guidance for Tower-Caught Boosters")
AUTHORS = ["Mohit Kapadiya", "Ankita Virani"]

PARTS = [
    ("I", "How a Rocket Works", [
        (1, "Introduction", "Core", 2, [
            "Why reusability matters: cost, cadence and access to space",
            "Two ways to bring a booster home: Falcon 9 on its legs, Super Heavy into the tower",
            "The research question and why it is open",
            "Contributions",
            "What is public, what is modelled, what is assumed",
            "Map of the thesis and reader paths"]),
        (2, "The Physics of Rocket Flight", "Core", 1, None),  # written
        (3, "Rocket Engines and Propulsion", "Supporting", 2, [
            "What an engine must do: chamber, throat, nozzle",
            "Propellants: kerosene, methane and hydrogen with liquid oxygen; why methane suits reuse",
            "Combustion and nozzle physics: expansion ratio, sea-level and vacuum nozzles",
            "Turbopumps and engine cycles: pressure-fed, gas generator, staged combustion, full-flow staged combustion",
            "Case study: the Merlin engine family",
            "Case study: the Raptor engine family",
            "Ignition, restart and deep throttling",
            "Thrust vector control: gimbals and actuators",
            "Small thrusters: cold gas, Draco and SuperDraco, reaction control",
            "Engine health monitoring and engine-out behaviour"]),
        (4, "Anatomy, Structures and Manufacturing", "Supporting", 2, [
            "Parts of a launch vehicle, named and explained",
            "Tanks, domes, common bulkheads and load paths",
            "Materials: aluminium-lithium, carbon composites, stainless steel",
            "Pressurisation, feed lines, header tanks and propellant settling",
            "Stage separation, including hot staging",
            "Landing hardware: legs, grid fins, catch pins",
            "Avionics, wiring and telemetry",
            "How rockets are built: welding, additive manufacturing, production rate (Context)"]),
        (5, "Atmosphere, Aerodynamics and Heating", "Supporting", 2, [
            "The standard atmosphere",
            "Mach number, dynamic pressure and max-Q",
            "Drag, lift, centre of pressure and centre of mass",
            "How grid fins steer a falling booster",
            "Re-entry heating and thermal protection",
            "Wind and gust models"]),
        (6, "Flight in Space", "Context", 3, [
            "Orbits: Kepler, vis-viva, orbital elements",
            "Manoeuvres: Hohmann transfers, plane changes",
            "Rendezvous and docking: Dragon and the ISS",
            "Attitude in space: reaction control and thermal attitude",
            "Propellant transfer in orbit and why Starship needs it",
            "Deorbit, re-entry corridor, splashdown and landing",
            "Beyond Earth orbit: Moon and Mars delta-v budgets"]),
        (7, "The SpaceX Fleet: An Engineering Comparison", "Context", 3, [
            "Falcon 9: two stages, nine engines, legs and grid fins",
            "Falcon Heavy: three cores, side-booster double landing, centre core",
            "Dragon: capsule, heat shield, abort system, parachutes",
            "Starship and Super Heavy: full reuse, flaps, heat shield, booster and ship catch",
            "Sourced, dated comparison table of all vehicles",
            "Design lessons: what changed from Falcon to Starship, and why"]),
        (8, "A Complete Mission, Launch to Catch", "Supporting", 2, [
            "Launch and ascent",
            "Engine cutoff and stage separation",
            "Boostback burn",
            "Coast and entry",
            "Aerodynamic descent on grid fins",
            "Landing burn and engine shutdown sequence",
            "The catch: arms, catch pins, timing",
            "Meanwhile, the upper stage",
            "Annotated timeline of a real flight"]),
    ]),
    ("II", "Guidance, Navigation, Control and Flight Software", [
        (9, "Systems and Control Basics", "Supporting", 2, [
            "State-space models", "Feedback, stability and robustness",
            "PID control, with a hovering-vehicle example", "LQR", "Model predictive control"]),
        (10, "Rigid-Body Dynamics", "Core", 1, [
            "Reference frames: inertial, Earth-fixed, body",
            "Euler angles, rotation matrices and quaternions",
            "Variable-mass translational dynamics",
            "Rotational dynamics and gimbal torques",
            "Aerodynamic forces and moments",
            "Engine-out and asymmetric thrust",
            "The full 6-DoF model as coded"]),
        (11, "Navigation and State Estimation", "Core", 1, [
            "Sensors: IMU, GNSS, radar altimeter, and their errors",
            "Dead reckoning and drift",
            "Kalman and extended Kalman filters",
            "IMU and GNSS fusion",
            "Error budget: from estimation error to landing error"]),
        (12, "Optimization for Engineers", "Core", 1, [
            "Cost, constraints and feasibility",
            "Convex sets and convex functions",
            "LP, QP and SOCP",
            "Interior-point solvers and code generation",
            "CVXPY in practice",
            "Solving fast enough to fly"]),
        (13, "Guidance Algorithms", "Core", 1, [
            "Gravity turn and polynomial guidance",
            "Powered descent as an optimal control problem",
            "Lossless convexification (3-DoF)",
            "Successive convexification (6-DoF)",
            "Boostback and entry targeting",
            "In-flight replanning",
            "Reproduced published figures (gate 1)"]),
        (14, "Control and Actuation", "Core", 1, [
            "Attitude control loops", "Thrust vector control and throttling",
            "Grid-fin control", "Reaction control thrusters",
            "Thrust allocation across many engines", "Actuator saturation and rate limits"]),
        (15, "Flight Software Architecture and Engineering", "Supporting", 2, [
            "Anatomy of a flight software stack",
            "Real-time scheduling and deterministic execution",
            "Redundancy and voting",
            "Fault detection, isolation and recovery",
            "Safety-critical coding rules: JPL Power of Ten, NASA NPR 7150.2, NASA-STD-8739.8",
            "Testing: unit, software-in-the-loop, hardware-in-the-loop",
            "Open frameworks: NASA F Prime and core Flight System",
            "What SpaceX has said publicly about its software (dated, sourced)",
            "Security of flight and ground software"]),
    ]),
    ("III", "Contribution: Guiding a Booster into the Tower", [
        (16, "Simulator Design and Validation", "Core", 1, [
            "Requirements", "Software architecture",
            "Sourced parameter table", "Numerical integration and time-step study",
            "Validation against published results and Basilisk (gate 2)",
            "Testing strategy and continuous integration"]),
        (17, "The Capture Envelope", "Core", 1, [
            "Related work: landing pads, drone ships, mid-air capture, tower catch",
            "Catch geometry: tower, arms, catch pins, booster",
            "From geometry to limits: position, velocity, attitude, angular rate, timing",
            "Writing the limits as convex or convexifiable constraints",
            "Sensitivity: which limit binds first",
            "Comparison with a landing-pad envelope"]),
        (18, "Guidance for the Catch", "Core", 1, [
            "The campaign simulator: pre-registered dispersions, common random numbers, arm-closing trigger",
            "Classical baseline, tuned with the same effort as the optimizer",
            "Second baseline: 3-DoF convex MPC with a position-and-velocity box",
            "Optimization guidance with the full catch envelope (6-DoF SCvx)",
            "What building the three laws taught us",
            "Tuning with the same budget",
            "Divert and abort logic",
            "Engine-out during the landing burn",
            "Solver failure and safe fallback"]),
        (19, "Evaluation under Uncertainty", "Core", 1, [
            "Dispersion model: wind, thrust, specific impulse, mass, sensor noise, actuator lag",
            "Monte Carlo design: pre-registered criteria and H1, seeds, sample size, confidence intervals",
            "Metrics: capture success rate, terminal-state error, propellant use, computation time",
            "Results: baseline versus optimization guidance",
            "Failure analysis",
            "Threats to validity (gate 3)"]),
        (20, "Real-Time Implementation and Interactive Demo", "Core", 2, [
            "C++ guidance core", "Solver timing on a laptop and an embedded board",
            "Determinism, memory and worst-case execution time",
            "Browser demo: rerun a catch with your own wind and engine failure"]),
    ]),
    ("IV", "Beyond Recovery", [
        (21, "Ground Systems and Operations", "Context", 3, [
            "The launch tower and catch arms",
            "Launch mount, flame deflection and propellant loading",
            "Ground control software and range safety",
            "From catch to next flight: inspection and turnaround",
            "Why a tower catch can save time and mass"]),
        (22, "Scaling Up and Rocket Transport", "Context", 3, [
            "What changes as rockets grow",
            "Full reuse: catching the upper stage",
            "Point-to-point transport on Earth: public concepts and military cargo research",
            "Flight time, altitude and g-loads for city pairs (my computation)",
            "Human limits: acceleration, vibration, noise, safety",
            "Open problems"]),
        (23, "Safety, Reliability, Regulation and Environment", "Context", 3, [
            "Iterative flight testing as an engineering method",
            "Reliability of many-engine vehicles",
            "Launch and re-entry licensing",
            "Range, airspace and debris constraints",
            "Environmental reviews, noise and emissions"]),
    ]),
    ("V", "Conclusions", [
        (24, "Limitations and Future Work", "Core", 2, [
            "Model limits", "What only flight data could confirm",
            "Future work: learned guidance with safety guarantees, ship catch, sensor-fusion attacks and defences"]),
        (25, "Conclusion", "Core", 2, [
            "Answer to the research question", "What a reader should remember from each part"]),
    ]),
]

APPENDICES = [
    ("A", "Derivations and Answers to Exercises"),
    ("B", "Parameter Tables"),
    ("C", "Flight History"),
    ("D", "Code Guide"),
    ("E", "Reproducing Every Figure"),
    ("F", "Glossary"),
    ("G", "Index of Demos and Notebooks"),
    ("H", "Claims Ledger"),
]
