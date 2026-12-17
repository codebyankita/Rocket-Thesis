"""Physical constants used across the thesis.

Every value carries its source. SI units throughout.
"""

# Standard acceleration of gravity, exact by definition.
# Source: 3rd CGPM (1901), Resolution 2; BIPM SI Brochure.
G0 = 9.80665  # m/s^2

# WGS 84 defining parameters.
# Source: NGA, "World Geodetic System 1984" (WGS 84 reference frame summary).
MU_EARTH = 3.986004418e14  # m^3/s^2, geocentric gravitational constant GM
R_EARTH = 6378137.0  # m, equatorial radius (semi-major axis a)
OMEGA_EARTH = 7.292115e-5  # rad/s, nominal mean angular velocity

# Sea-level standard pressure and density (US Standard Atmosphere 1976).
P_SL = 101325.0  # Pa
RHO_SL = 1.225  # kg/m^3

# Launch-site latitudes (degrees north). Source: Wikipedia site pages,
# accessed 2026-10-23. Starbase value is for the site as a whole.
LAT_STARBASE_DEG = 25.9875
LAT_LC39A_DEG = 28.60833
