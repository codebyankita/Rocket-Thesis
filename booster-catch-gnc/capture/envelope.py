"""Catch envelope derived from the tower-catch geometry (Chapter 17).

The catch, as SpaceX and NASASpaceFlight describe it [P/E, see docs/ch17_claims_ledger.md]:
the booster slows to a near hover beside the tower, slides sideways between the two arms,
the arms close around it while the engines still run, the engines stop, the booster slides
down the arm bumpers until its catch pins rest on shock-absorbing rails on top of the arms,
and jackscrews then move it along the arms to line it up with stabilizer pins.

SpaceX publishes no dimensions or tolerances for any of this. Every dimension below is
therefore an assumption [A] with a low / nominal / high range, except the booster diameter.
The point of this module is the *derivation*: each limit follows from a named geometric or
physical reason, so the reader can replace our numbers with better ones.

Frames and symbols (tower frame, origin on the nominal booster axis at rail-top height):
    x  along the arms, pointing away from the tower (the tower is on the -x side)
    y  across, from one arm to the other
    z  up
State at the moment the arms start to close (time t0), all in the tower frame:
    p  centre of mass position (m), v velocity (m/s)
    R  attitude (body to tower); body axis b3 = R e3 is the booster axis, b2 = R e2 points
       at the +y pin
    w  angular velocity (rad/s, tower frame)
The arms take t_c seconds to close; over that time the booster is assumed to keep its
velocity and angular velocity (engines hold it near hover) [A].
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

G = 9.80665

# name: (nominal, low, high, unit, label, meaning)
PARAMS = {
    "D":      (9.0, 9.0, 9.0, "m", "E", "booster diameter"),
    "l_pin":  (40.0, 30.0, 45.0, "m", "A", "catch pins above the centre of mass"),
    "l_base": (62.0, 55.0, 66.0, "m", "A", "catch pins above the engine skirt (base)"),
    "pin_out": (1.0, 0.6, 1.5, "m", "A", "pin length outside the tank wall"),
    "pin_w":  (0.8, 0.5, 1.2, "m", "A", "pin width along the arm"),
    "rail_L": (4.0, 2.5, 6.0, "m", "A", "usable rail length along each arm"),
    "gap":    (14.0, 12.0, 18.0, "m", "A", "distance between open arms at pin level"),
    "c_y":    (0.5, 0.25, 1.0, "m", "A", "side clearance kept to an open arm"),
    "t_c":    (3.0, 1.5, 5.0, "s", "A", "arm closing time"),
    "v_side": (1.0, 0.5, 2.0, "m/s", "A", "largest sideways speed into the arm bumpers"),
    "c_z":    (0.2, 0.1, 0.5, "m", "A", "pin clearance above the rail while the arms close"),
    "band":   (3.0, 2.0, 5.0, "m", "A", "height of the bumper band (pins may be at most this high)"),
    "stroke": (1.0, 0.5, 2.0, "m", "A", "rail shock-absorber stroke"),
    "n_load": (3.0, 2.0, 5.0, "g", "A", "allowed deceleration while the rails absorb the drop"),
    "comply": (0.3, 0.15, 0.6, "m", "A", "bumper compliance (how much a tilted body can push in)"),
    "c_T":    (4.0, 2.0, 8.0, "m", "A", "clearance between the engine skirt and the tower at nominal"),
    "e_stab": (0.15, 0.05, 0.3, "m", "A", "stabilizer-pin capture range (roll alignment)"),
}


@dataclass(frozen=True)
class Geometry:
    D: float = PARAMS["D"][0]
    l_pin: float = PARAMS["l_pin"][0]
    l_base: float = PARAMS["l_base"][0]
    pin_out: float = PARAMS["pin_out"][0]
    pin_w: float = PARAMS["pin_w"][0]
    rail_L: float = PARAMS["rail_L"][0]
    gap: float = PARAMS["gap"][0]
    c_y: float = PARAMS["c_y"][0]
    t_c: float = PARAMS["t_c"][0]
    v_side: float = PARAMS["v_side"][0]
    c_z: float = PARAMS["c_z"][0]
    band: float = PARAMS["band"][0]
    stroke: float = PARAMS["stroke"][0]
    n_load: float = PARAMS["n_load"][0]
    comply: float = PARAMS["comply"][0]
    c_T: float = PARAMS["c_T"][0]
    e_stab: float = PARAMS["e_stab"][0]

    def with_(self, **kw):
        return replace(self, **kw)

    # ---- derived limits (each with its reason) -------------------------------------------
    @property
    def r_pin(self):
        """Radius of the pin centre from the booster axis."""
        return self.D / 2 + self.pin_out / 2

    @property
    def X_rail(self):
        """Pins must land on the rail and stay within jackscrew travel: half the free rail."""
        return (self.rail_L - self.pin_w) / 2

    @property
    def Y_gap(self):
        """Body must fit between the open arms with clearance."""
        return (self.gap - self.D) / 2 - self.c_y

    @property
    def v_impact(self):
        """Largest pin-to-rail impact speed the shock absorbers can stop within their stroke
        at n_load g: v^2 = 2 * stroke * g * (n_load - 1) (gravity still pulls during the stroke)."""
        return np.sqrt(2 * self.stroke * G * (self.n_load - 1))

    @property
    def h_drop(self):
        """Highest pin height above the rail from which a booster at rest may drop: the rails
        must stop it, v^2 = 2 g h <= v_impact^2."""
        return self.v_impact**2 / (2 * G)

    def h_start_max(self, v_down):
        """Highest pin height when the arms start to close, for a descent speed v_down: below
        the top of the bumper band, and low enough that after t_c seconds of descent the drop
        onto the rails is survivable: v_down^2 + 2 g (h - t_c v_down) <= v_impact^2."""
        return min(self.band, (self.v_impact**2 - v_down**2) / (2 * G) + self.t_c * v_down)

    def h_start_min(self, v_down):
        """Lowest pin height when the arms start to close: still c_z above the rail at the end."""
        return self.c_z + self.t_c * v_down

    @property
    def v_down(self):
        """Largest descent speed for which the height window [h_start_min, h_start_max] is not
        empty (no other errors)."""
        lo, hi = 0.0, self.v_impact
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if self.h_start_min(mid) <= self.h_start_max(mid) else (lo, mid)
        return lo

    @property
    def tilt_bumper(self):
        """A tilted body pushes into the bumper band; compliance limits the tilt."""
        return np.arcsin(min(1.0, self.comply / self.band))

    @property
    def tilt_tower(self):
        """The engine skirt is l_base below the pins; a lean of the top away from the tower
        swings the skirt toward it."""
        return np.arcsin(min(1.0, self.c_T / self.l_base))

    @property
    def roll_max(self):
        """Jackscrews move the booster only along the arms; roll error must be inside the
        stabilizer-pin capture range."""
        return np.arcsin(min(1.0, self.e_stab / self.r_pin))

    def limits(self):
        """One-at-a-time limits (all other errors zero). Angles in degrees."""
        ell = self.l_pin
        return dict(
            x=self.X_rail, y=self.Y_gap,
            v_x=self.X_rail / self.t_c, v_y=min(self.v_side, self.Y_gap / self.t_c),
            v_down=self.v_down, h_drop=self.h_drop, v_impact=self.v_impact,
            tilt=np.degrees(min(self.tilt_bumper, self.tilt_tower)),
            tilt_bumper=np.degrees(self.tilt_bumper), tilt_tower=np.degrees(self.tilt_tower),
            rate_xy=np.degrees(min(self.X_rail / (ell * self.t_c),
                                   min(self.v_side, self.Y_gap / self.t_c) / ell,
                                   min(self.tilt_bumper, self.tilt_tower) / self.t_c)),
            roll=np.degrees(self.roll_max), rate_z=np.degrees(self.roll_max / self.t_c),
            pin_shift_per_deg=ell * np.radians(1.0))


CONSTRAINTS = ("rail_x", "gap_y", "side_speed", "above_rail", "band", "impact",
               "tilt_bumper", "skirt_tower", "roll")
NICE = {"rail_x": "pins on rails (x)", "gap_y": "inside open arms (y)", "side_speed": "side speed into bumpers",
        "above_rail": "pins above rail while closing", "band": "pins inside bumper band",
        "impact": "drop onto rails", "tilt_bumper": "tilt vs bumper", "skirt_tower": "skirt clears tower",
        "roll": "roll alignment"}


# ---- exact (nonlinear) evaluation ----------------------------------------------------------
def _skew_cross(w, r):
    return np.cross(w, r)


def margins(g: Geometry, p, v, R, w):
    """Exact margins (>= 0 means satisfied), normalised by each limit so they are comparable.
    Arrays: p, v, w shape (N, 3); R shape (N, 3, 3). Returns dict name -> (N,) margins."""
    p, v, w, R = np.atleast_2d(p), np.atleast_2d(v), np.atleast_2d(w), np.asarray(R).reshape(-1, 3, 3)
    b2, b3 = R[:, :, 1], R[:, :, 2]
    rs = g.l_pin * b3                       # CoM -> pin-axis point
    s = p + rs                              # pin-axis point
    vs = v + _skew_cross(w, rs)
    tc = g.t_c
    out = {}
    # pins (centres) at tau = 0 and tc
    pins = []
    for sign in (+1, -1):
        rp = rs + sign * g.r_pin * b2
        P0 = p + rp
        Pv = v + _skew_cross(w, rp)
        pins.append((P0, P0 + tc * Pv, Pv))
    xs = np.stack([np.abs(P[k][:, 0]) for P in pins for k in (0, 1)])
    out["rail_x"] = (g.X_rail - xs.max(0)) / g.X_rail
    ys = np.maximum(np.abs(s[:, 1]), np.abs(s[:, 1] + tc * vs[:, 1]))
    out["gap_y"] = (g.Y_gap - ys) / g.Y_gap
    out["side_speed"] = (g.v_side - np.linalg.norm(vs[:, :2], axis=1)) / g.v_side
    z_end = np.minimum(pins[0][1][:, 2], pins[1][1][:, 2])
    out["above_rail"] = (z_end - g.c_z) / g.h_drop
    z_top0 = np.maximum(pins[0][0][:, 2], pins[1][0][:, 2])
    out["band"] = (g.band - z_top0) / g.band
    z_top_end = np.maximum(pins[0][1][:, 2], pins[1][1][:, 2])
    vdn = np.maximum(0.0, -np.minimum(pins[0][2][:, 2], pins[1][2][:, 2]))
    v_hit = np.sqrt(vdn**2 + 2 * G * np.maximum(z_top_end, 0.0))
    out["impact"] = (g.v_impact - v_hit) / g.v_impact
    tilt0 = np.arccos(np.clip(b3[:, 2], -1, 1))
    wxy = np.linalg.norm(w[:, :2], axis=1)
    out["tilt_bumper"] = (g.tilt_bumper - (tilt0 + tc * wxy)) / g.tilt_bumper
    # engine skirt x position relative to its nominal (tower at -x)
    skirt0 = s[:, 0] - g.l_base * b3[:, 0]
    skirt_v = vs[:, 0] - g.l_base * _skew_cross(w, b3)[:, 0]
    skirt = np.minimum(skirt0, skirt0 + tc * skirt_v)
    out["skirt_tower"] = (g.c_T + skirt) / g.c_T
    # roll: angle of b2 about the booster axis relative to +y (projected on the horizontal)
    roll = np.abs(np.arctan2(-b2[:, 0], b2[:, 1]))
    wz = np.abs(np.einsum("ij,ij->i", w, b3))
    out["roll"] = (g.roll_max - (roll + tc * wz)) / g.roll_max
    return out


def caught(g, p, v, R, w):
    m = margins(g, p, v, R, w)
    return np.all(np.stack([m[k] for k in CONSTRAINTS]) >= 0, axis=0), m


# ---- convex (small-angle) form for the optimizer ------------------------------------------
def convex_constraints(g: Geometry, p, v, th, phi, w, cp=None):
    """Convex constraints on cvxpy expressions, small-angle model:
        b3 ~ (th_y, -th_x, 1), b2 ~ (-phi, 1, th_x), w x (l e3) ~ l (w_y, -w_x, 0).
    p, v, w: 3-vectors; th: 2-vector (rotations about x and y); phi: roll.
    Second-order terms that the small-angle model drops are added back as convex upper
    bounds, using T = |th| + tc |w_xy| (largest tilt while the arms close) and
    ROLL = |phi| + tc |w_z|:
      vertical: l (1 - cos T) <= l T^2 / 2, plus the vertical motion from tilt times tilt
                rate, l tc |w||th| <= l T^2 / 4; the pins: r (1 - cos ROLL) <= r ROLL^2 / 2;
      horizontal: tilt times roll terms <= l ROLL T, bounded by a convex quadratic that is
                exact at the limits; two tilt axes twist the pins by at most T^2 / 2;
      side speed: roll rate times tilt adds at most l |w_z| T, bounded the same way;
      impact: the falling speed of the lower pin includes r |w_x|.
    These terms are convex, so the set stays convex. The result is checked against the
    exact margins by sampling (make_ch17.inner_check and tests)."""
    import cvxpy as cp_
    cp = cp or cp_
    ell, tc, rp = g.l_pin, g.t_c, g.r_pin
    Tm, Rm = g.tilt_bumper, g.roll_max

    def prod(a, b, am, bm):
        """Convex upper bound on a*b for a, b >= 0, exact at (am, bm)."""
        return 0.5 * (bm / am * cp.square(a) + am / bm * cp.square(b))

    s = cp.hstack([p[0] + ell * th[1], p[1] - ell * th[0], p[2] + ell])
    vs = cp.hstack([v[0] + ell * w[1], v[1] - ell * w[0], v[2]])
    T = cp.norm(th) + tc * cp.norm(w[:2])               # largest tilt while closing
    ROLL = cp.abs(phi) + tc * cp.abs(w[2])              # largest roll while closing
    twist = 0.5 * cp.square(T)                          # roll-like twist from two tilt axes
    hor2 = ell * prod(ROLL, T, Rm, Tm)                  # second-order horizontal shift of the pin point
    ver2 = 0.75 * ell * cp.square(T)                    # l(1-cos T) + l*tc*|w||th| <= l T^2/2 + l T^2/4
    vpin = -vs[2] + rp * cp.abs(w[0])                   # fastest-falling pin
    C = []
    for tau in (0.0, tc):
        C += [cp.abs(s[0] + tau * vs[0]) + rp * (cp.abs(phi + tau * w[2]) + twist) + hor2 <= g.X_rail,
              cp.abs(s[1] + tau * vs[1]) + hor2 <= g.Y_gap,
              g.c_T + (s[0] + tau * vs[0]) - g.l_base * (th[1] + tau * w[1]) - hor2 >= 0]
    C += [cp.norm(vs[:2]) + ell * prod(cp.abs(w[2]), T, Rm / tc, Tm) <= g.v_side,
          s[2] + tc * vs[2] - rp * cp.abs(th[0] + tc * w[0]) - ver2 - 0.5 * rp * cp.square(ROLL) >= g.c_z,
          s[2] + rp * cp.abs(th[0]) <= g.band,
          # (v_pin)^2 <= vs_z^2 + 2 v_down_max r|w_x| + r^2 w_x^2, all convex
          cp.square(vs[2]) + 2 * g.v_down * rp * cp.abs(w[0]) + rp**2 * cp.square(w[0])
          + 2 * G * (s[2] + tc * vs[2] + rp * cp.abs(th[0] + tc * w[0]) + ver2) <= g.v_impact**2,
          vs[2] <= 0, -vs[2] <= g.v_down,
          T <= Tm,
          ROLL + twist <= Rm]
    return C


# ---- a legged landing for comparison ------------------------------------------------------
@dataclass(frozen=True)
class LegLanding:
    """The same booster on hypothetical legs on a pad (all [A])."""
    pad_radius: float = 40.0     # m
    foot_radius: float = 10.0    # m, leg footprint radius
    h_cg: float = 25.0           # m, CoM height above the feet at touchdown
    leg_stroke: float = 0.5      # m
    n_load: float = 3.0

    def limits(self):
        v_imp = np.sqrt(2 * self.leg_stroke * G * (self.n_load - 1))
        # rigid tip-over by energy: (1/2) v^2 <= g (sqrt(r^2 + h^2) - h)
        v_tip = np.sqrt(2 * G * (np.hypot(self.foot_radius, self.h_cg) - self.h_cg))
        return dict(x=self.pad_radius - self.foot_radius, y=self.pad_radius - self.foot_radius,
                    v_down=v_imp, v_side=v_tip,
                    tilt=np.degrees(np.arctan(self.foot_radius / self.h_cg)))


def convex_ok_np(g: Geometry, p, v, th, phi, w):
    """Vectorised NumPy copy of convex_constraints (same formulas), for fast sampling.
    p, v, w: (N, 3); th: (N, 2); phi: (N,). Returns a boolean (N,) array.
    tests/test_ch17.py checks that it agrees with the cvxpy version."""
    p, v, w, th = (np.atleast_2d(a) for a in (p, v, w, th))
    phi = np.atleast_1d(phi)
    ell, tc, rp = g.l_pin, g.t_c, g.r_pin
    Tm, Rm = g.tilt_bumper, g.roll_max

    def prod(a, b, am, bm):
        return 0.5 * (bm / am * a**2 + am / bm * b**2)

    s = np.c_[p[:, 0] + ell * th[:, 1], p[:, 1] - ell * th[:, 0], p[:, 2] + ell]
    vs = np.c_[v[:, 0] + ell * w[:, 1], v[:, 1] - ell * w[:, 0], v[:, 2]]
    T = np.linalg.norm(th, axis=1) + tc * np.linalg.norm(w[:, :2], axis=1)
    ROLL = np.abs(phi) + tc * np.abs(w[:, 2])
    twist = 0.5 * T**2
    hor2 = ell * prod(ROLL, T, Rm, Tm)
    ver2 = 0.75 * ell * T**2
    tol = 1e-12
    ok = np.ones(len(p), bool)
    for tau in (0.0, tc):
        ok &= np.abs(s[:, 0] + tau * vs[:, 0]) + rp * (np.abs(phi + tau * w[:, 2]) + twist) + hor2 <= g.X_rail + tol
        ok &= np.abs(s[:, 1] + tau * vs[:, 1]) + hor2 <= g.Y_gap + tol
        ok &= g.c_T + (s[:, 0] + tau * vs[:, 0]) - g.l_base * (th[:, 1] + tau * w[:, 1]) - hor2 >= -tol
    ok &= np.linalg.norm(vs[:, :2], axis=1) + ell * prod(np.abs(w[:, 2]), T, Rm / tc, Tm) <= g.v_side + tol
    ok &= s[:, 2] + tc * vs[:, 2] - rp * np.abs(th[:, 0] + tc * w[:, 0]) - ver2 - 0.5 * rp * ROLL**2 >= g.c_z - tol
    ok &= s[:, 2] + rp * np.abs(th[:, 0]) <= g.band + tol
    ok &= (vs[:, 2]**2 + 2 * g.v_down * rp * np.abs(w[:, 0]) + rp**2 * w[:, 0]**2
           + 2 * G * (s[:, 2] + tc * vs[:, 2] + rp * np.abs(th[:, 0] + tc * w[:, 0]) + ver2) <= g.v_impact**2 + tol)
    ok &= (vs[:, 2] <= tol) & (-vs[:, 2] <= g.v_down + tol)
    ok &= T <= Tm + tol
    ok &= ROLL + twist <= Rm + tol
    return ok
