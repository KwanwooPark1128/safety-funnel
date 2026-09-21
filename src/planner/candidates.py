"""Candidate trajectories -- path-speed decomposition (design doc v5.0 Section 3.2a).

The planner does not solve anything. It writes down a finite set of trajectories
in closed form, throws away the ones the car cannot drive, and picks the cheapest
survivor. This module is the "writes down" half.

Following the industry decomposition (Fan et al., Apollo EM planner), a candidate
is a PATH and a SPEED PROFILE, generated independently:

    path    d(s)   lateral offset as a function of reference arc length,
                   a quintic from the current lateral state to a lane centre
                   over a transition length L. Geometry only -- no time in it.

    speed   s(t)   arc length as a function of time, a quartic from the current
                   longitudinal state to a target speed over a horizon T. The
                   end POSITION is free (speed-keeping form); a stop candidate
                   pins the end speed to zero instead.

Composing them gives the trajectory. The coefficients come out of 3x3 and 2x2
linear systems -- `numpy.linalg.solve`, no iteration and no convergence to
diagnose. That is the whole point of the cheap side of the comparison.

Curvature of a composed path is exact for our piecewise-constant road curvature:
with sigma = 1 - kappa_r * d,

    kappa_path = (sigma^2 kappa_r + sigma d'' + 2 kappa_r d'^2)
                 / (sigma^2 + d'^2)^(3/2)

which collapses to the offset-curve formula kappa_r / sigma when d' = d'' = 0.
That degeneracy is a unit test, not a comment.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..road.road import Lane, MergeRoad


# --------------------------------------------------------------------- #
# Closed-form coefficient solves
# --------------------------------------------------------------------- #
def lateral_quintic(d0: float, dd0: float, ddd0: float, d_f: float, L: float) -> np.ndarray:
    """Quintic d(u), u in [0, L], from [d0, d', d''] to [d_f, 0, 0].

    Returns coefficients [a0..a5] of a0 + a1 u + ... + a5 u^5.
    """
    if L <= 0.0:
        raise ValueError(f"transition length must be positive, got {L}")

    a0, a1, a2 = d0, dd0, 0.5 * ddd0
    # Remaining three conditions at u = L.
    A = np.array(
        [
            [L**3, L**4, L**5],
            [3 * L**2, 4 * L**3, 5 * L**4],
            [6 * L, 12 * L**2, 20 * L**3],
        ]
    )
    b = np.array(
        [
            d_f - (a0 + a1 * L + a2 * L**2),
            -(a1 + 2 * a2 * L),
            -(2 * a2),
        ]
    )
    return np.concatenate(([a0, a1, a2], np.linalg.solve(A, b)))


def longitudinal_quartic(v0: float, acc0: float, v_f: float, T: float) -> np.ndarray:
    """Quartic s(t) - s0, t in [0, T], from [0, v0, acc0] to [free, v_f, 0].

    Speed-keeping form: the end position is deliberately not constrained, because
    on a merge what matters is the speed we arrive at, not where we land.
    Returns coefficients [b0..b4] of b0 + b1 t + ... + b4 t^4, with b0 = 0.
    """
    if T <= 0.0:
        raise ValueError(f"horizon must be positive, got {T}")

    b0, b1, b2 = 0.0, v0, 0.5 * acc0
    A = np.array([[3 * T**2, 4 * T**3], [6 * T, 12 * T**2]])
    b = np.array([v_f - v0 - acc0 * T, -acc0])
    return np.concatenate(([b0, b1, b2], np.linalg.solve(A, b)))


def _poly(coeffs: np.ndarray, u, order: int = 0):
    """Evaluate a polynomial or one of its derivatives at u."""
    c = np.asarray(coeffs, dtype=float)
    for _ in range(order):
        c = c[1:] * np.arange(1, len(c))
    u = np.asarray(u, dtype=float)
    return np.polyval(c[::-1], u) if len(c) else np.zeros_like(u)


# --------------------------------------------------------------------- #
# Path
# --------------------------------------------------------------------- #
@dataclass(frozen=True)
class PathCandidate:
    """A lateral profile d(s). Geometry only -- no time.

    Past s0 + L the profile is held at the target offset, so a path is defined
    over the whole road and a short transition simply finishes early.
    """

    target_lane: Lane
    s0: float
    L: float
    coeffs: np.ndarray = field(repr=False)

    @property
    def d_f(self) -> float:
        return self.target_lane.d_center

    @property
    def s_complete(self) -> float:
        """Arc length at which the lane change is finished."""
        return self.s0 + self.L

    def _u(self, s):
        return np.clip(np.asarray(s, dtype=float) - self.s0, 0.0, self.L)

    def d_of(self, s):
        return _poly(self.coeffs, self._u(s))

    def slope_of(self, s):
        """dd/ds -- zero once the transition is complete."""
        u = np.asarray(s, dtype=float) - self.s0
        return np.where((u > 0.0) & (u < self.L), _poly(self.coeffs, self._u(s), 1), 0.0)

    def curvature_rate_of(self, s):
        """d2d/ds2 -- zero once the transition is complete."""
        u = np.asarray(s, dtype=float) - self.s0
        return np.where((u > 0.0) & (u < self.L), _poly(self.coeffs, self._u(s), 2), 0.0)

    def curvature(self, s, road: MergeRoad):
        """Curvature actually driven, exact for piecewise-constant road curvature."""
        _, _, _, kappa_r = road.curve.pose_at(s)
        d = self.d_of(s)
        dd = self.slope_of(s)
        ddd = self.curvature_rate_of(s)

        sigma = 1.0 - kappa_r * d
        num = sigma**2 * kappa_r + sigma * ddd + 2.0 * kappa_r * dd**2
        den = (sigma**2 + dd**2) ** 1.5
        return num / den


def make_path(road: MergeRoad, lane: Lane, s0: float, d0: float, dd0: float,
              ddd0: float, L: float) -> PathCandidate:
    return PathCandidate(
        target_lane=lane,
        s0=float(s0),
        L=float(L),
        coeffs=lateral_quintic(d0, dd0, ddd0, lane.d_center, L),
    )


# --------------------------------------------------------------------- #
# Speed
# --------------------------------------------------------------------- #
@dataclass(frozen=True)
class SpeedProfile:
    """Arc length s(t) over a horizon T, and its derivatives."""

    s0: float
    v_target: float
    T: float
    coeffs: np.ndarray = field(repr=False)

    def s_of(self, t):
        return self.s0 + _poly(self.coeffs, np.clip(t, 0.0, self.T))

    def v_of(self, t):
        return _poly(self.coeffs, np.clip(t, 0.0, self.T), 1)

    def a_of(self, t):
        return _poly(self.coeffs, np.clip(t, 0.0, self.T), 2)

    def jerk_of(self, t):
        return _poly(self.coeffs, np.clip(t, 0.0, self.T), 3)


def make_speed(s0: float, v0: float, acc0: float, v_target: float, T: float) -> SpeedProfile:
    return SpeedProfile(
        s0=float(s0),
        v_target=float(v_target),
        T=float(T),
        coeffs=longitudinal_quartic(v0, acc0, v_target, T),
    )


# --------------------------------------------------------------------- #
# Composition
# --------------------------------------------------------------------- #
@dataclass(frozen=True)
class Candidate:
    """A path and a speed profile, sampled together into a trajectory."""

    path: PathCandidate
    speed: SpeedProfile

    def sample(self, road: MergeRoad, dt: float, T: float | None = None) -> "Sampled":
        T = self.speed.T if T is None else T
        t = np.arange(0.0, T + 0.5 * dt, dt)

        s = self.speed.s_of(t)
        v = self.speed.v_of(t)
        a_lon = self.speed.a_of(t)
        jerk = self.speed.jerk_of(t)

        d = self.path.d_of(s)
        kappa = self.path.curvature(s, road)
        a_lat = v**2 * kappa

        x, y = road.to_global(s, d)
        psi = road.lane_heading(s) + np.arctan2(self.path.slope_of(s), 1.0)

        # Rates. Lateral jerk drives the funnel width and curvature rate is what
        # the steering rack has to deliver, so both are produced here rather than
        # recomputed by every consumer. Finite difference on the sampled
        # trajectory -- the profiles are polynomials, so this is smooth and the
        # grid is ours to choose.
        if len(t) > 1:
            a_lat_rate = np.gradient(a_lat, t)
            kappa_rate = np.gradient(kappa, t)
        else:
            a_lat_rate = np.zeros_like(a_lat)
            kappa_rate = np.zeros_like(kappa)

        return Sampled(t=t, s=s, d=d, v=v, a_lon=a_lon, jerk=jerk, kappa=kappa,
                       kappa_rate=kappa_rate, a_lat=a_lat, a_lat_rate=a_lat_rate,
                       x=x, y=y, psi=psi, candidate=self)


@dataclass(frozen=True)
class Sampled:
    """A candidate evaluated on a time grid. Everything downstream reads this."""

    t: np.ndarray
    s: np.ndarray
    d: np.ndarray
    v: np.ndarray
    a_lon: np.ndarray
    jerk: np.ndarray
    kappa: np.ndarray
    kappa_rate: np.ndarray
    a_lat: np.ndarray
    a_lat_rate: np.ndarray
    x: np.ndarray
    y: np.ndarray
    psi: np.ndarray
    candidate: Candidate = field(repr=False)

    @property
    def peak_a_lat(self) -> float:
        return float(np.max(np.abs(self.a_lat)))

    @property
    def peak_a_lat_rate(self) -> float:
        return float(np.max(np.abs(self.a_lat_rate)))

    @property
    def peak_a_lon(self) -> float:
        return float(np.max(np.abs(self.a_lon)))


# --------------------------------------------------------------------- #
# Generation
# --------------------------------------------------------------------- #
@dataclass(frozen=True)
class CandidateGrid:
    """The candidate set. Its size is the planner's only compute knob.

    transition_times  lane-change DURATIONS to try                  [s]
    speed_offsets     target speeds relative to the reference speed [m/s]
    horizon           planning horizon T                            [s]
    include_stop      add a decelerate-to-zero candidate

    Durations, not distances. The binding constraint on a lane change is
    lateral acceleration, and for a quintic profile

        a_lat = v^2 * 5.7735 * dd / L^2      with L = v * T
              = 5.7735 * dd / T^2

    -- the speed cancels. A 3.5 m change therefore costs 3.23 m/s^2 at T = 2.5 s
    whether the car is doing 8 m/s or 24 m/s, and the minimum feasible duration
    under 0.5*mu*g is 2.27 s at every speed.

    Fixing DISTANCES instead put the grid in the wrong place at both ends: an
    earlier (40, 60, 80) m grid offered a 10-second lane change at 8 m/s, which
    would consume the whole remaining lane, while at 24 m/s the 40 m rung was
    1.67 s and could never pass the envelope -- a third of the candidate budget
    spent on trajectories guaranteed to be rejected.

    The three rungs are brisk / ordinary / relaxed, and they mean the same thing
    at every speed.
    """

    transition_times: tuple[float, ...] = (2.5, 3.5, 5.0)
    speed_offsets: tuple[float, ...] = (-4.0, -2.0, 0.0, 2.0)
    horizon: float = 4.0
    include_stop: bool = True

    # Speed floor used to turn a duration into a distance. Below this the ego is
    # outside the scenario's operating range anyway, and L -> 0 would produce a
    # degenerate quintic.
    v_floor: float = 5.0

    def lengths_at(self, v: float) -> tuple[float, ...]:
        """Transition distances this grid implies at speed v."""
        v_eff = max(float(v), self.v_floor)
        return tuple(v_eff * T for T in self.transition_times)

    @property
    def size_hint(self) -> int:
        """Nominal candidate count -- lanes are not known here, so per-lane."""
        return len(self.transition_times) * (len(self.speed_offsets) + int(self.include_stop))


def generate(
    road: MergeRoad,
    s0: float,
    d0: float,
    v0: float,
    acc0: float,
    dd0: float = 0.0,
    ddd0: float = 0.0,
    v_ref: float = 20.0,
    grid: CandidateGrid | None = None,
) -> list[Candidate]:
    """Every (path, speed) pair that is geometrically available from this state.

    Availability is a road question only -- a lane that has ended is not offered,
    and a lane change that would finish past the drop is not offered. Whether a
    candidate is DRIVABLE is the envelope filter's job, and whether it is SAFE is
    the gap check's job. Keeping the three separate is what makes arm A (no
    funnel) a meaningful control: it runs this same generator.
    """
    grid = grid or CandidateGrid()

    # ADJACENT LANES ONLY. A lane change is a one-lane primitive: to reach the
    # lane two over you would have to cross the one between, which is a second
    # manoeuvre with its own gap to find, not a single path. Offering a
    # dropping-lane-to-lane-2 quintic would be drawing a move no driver and no
    # production planner makes in one go -- and for this scenario it is pointless
    # anyway, since the ego's goal is just to be out of the lane that ends.
    here = min(road.lanes, key=lambda lane: abs(lane.d_center - d0))
    lanes = [
        lane for lane in road.lanes
        if abs(lane.index - here.index) <= 1 and bool(np.all(lane.exists_at(s0)))
    ]

    paths: list[PathCandidate] = []
    for lane in lanes:
        for L in grid.lengths_at(v0):
            # A lane change must complete while the lane we are leaving still
            # exists; otherwise the manoeuvre is a fiction.
            if road.dropping.contains(d0) and lane is not road.dropping:
                if s0 + L > road.drop_at:
                    continue
            paths.append(make_path(road, lane, s0, d0, dd0, ddd0, L))

    speeds: list[SpeedProfile] = []
    for dv in grid.speed_offsets:
        speeds.append(make_speed(s0, v0, acc0, max(0.0, v_ref + dv), grid.horizon))
    if grid.include_stop:
        speeds.append(make_speed(s0, v0, acc0, 0.0, grid.horizon))

    return [Candidate(path=p, speed=sp) for p in paths for sp in speeds]
