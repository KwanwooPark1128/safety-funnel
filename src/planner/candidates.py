"""Candidate trajectories: a path and a speed profile, generated independently.

    path    d(s)   quintic lateral offset vs arc length. No time in it.
    speed   s(t)   quartic arc length vs time. The end POSITION is free.

Composed curvature, with sigma = 1 - kappa_r*d:

    kappa = (sigma^2*kappa_r + sigma*d'' + 2*kappa_r*d'^2) / (sigma^2 + d'^2)^1.5

The grid is in DURATIONS, not distances: a_lat = 5.7735*w/T^2, so the speed
cancels. DESIGN_NOTES.md section 5.1.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..road.road import Lane, MergeRoad

# Below this remaining length a lane change is as good as finished; the rungs
# (which hold the target lane) take over. Numerical, not a design choice.
CARRY_MIN_LENGTH = 1.0  # m


# --------------------------------------------------------------------- #
# Closed-form coefficient solves
# --------------------------------------------------------------------- #
def lateral_quintic(d0: float, dd0: float, ddd0: float, d_f: float, L: float) -> np.ndarray:
    """Quintic d(u), u in [0, L], from [d0, d', d''] to [d_f, 0, 0]. Returns [a0..a5]."""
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
    """Quartic s(t)-s0 from [0, v0, acc0] to [free, v_f, 0]. Returns [b0..b4], b0 = 0."""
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
    """A lateral profile d(s), held at the target offset past s0 + L. No time in it."""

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

    # The start point belongs to the path: u >= 0, not u > 0. With u > 0 the
    # first sample reported zero slope and curvature, harmless for a lane change
    # from rest but not for one resumed mid-way, whose first sample then showed a
    # curvature step that is not there -- and the steering-rate check rejected
    # the very lane change it had accepted 0.1 s earlier (tests/test_candidates.py).
    def slope_of(self, s):
        """dd/ds -- zero once the transition is complete."""
        u = np.asarray(s, dtype=float) - self.s0
        return np.where((u >= 0.0) & (u < self.L), _poly(self.coeffs, self._u(s), 1), 0.0)

    def curvature_rate_of(self, s):
        """d2d/ds2 -- zero once the transition is complete."""
        u = np.asarray(s, dtype=float) - self.s0
        return np.where((u >= 0.0) & (u < self.L), _poly(self.coeffs, self._u(s), 2), 0.0)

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
        psi_rel = np.arctan2(self.path.slope_of(s), 1.0)
        psi = road.lane_heading(s) + psi_rel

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
                       x=x, y=y, psi=psi, psi_rel=psi_rel, candidate=self)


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
    # Body heading MINUS lane heading. The road-bounds check needs it to know
    # how far a slewed body reaches across the lane, and the tracker will too.
    psi_rel: np.ndarray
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
    """The candidate set; its size is the planner's only compute knob.

    transition_times  lane-change DURATIONS [s] -- brisk / ordinary / relaxed
    speed_offsets     target speeds relative to the reference speed [m/s]
    horizon           planning horizon T [s]
    v_floor           speed floor used to turn a duration into a distance
    """

    # Rungs on MEASURED distributions (config/exid_merge.yaml, 2,253 active
    # merges into lanes that end). 2.5 s is the physical floor plus margin
    # (T_min = 2.27 s, config/constants.md); 4.1 s is the brisk end of real
    # drivers (p5 of the quintic-equivalent duration) and 6.3 s the typical one
    # (p50). The p95, 8.9 s, is left out: it would not fit most acceleration
    # lanes, and no horizon the planner can afford would cover it.
    transition_times: tuple[float, ...] = (2.5, 4.1, 6.3)
    # p5 / p25 / p50 / p75 / p95 of (ego - target-lane leader) speed at the
    # crossing, exiD, rounded to 0.1 m/s. Relative to the reference speed, which
    # with traffic is the target lane's.
    speed_offsets: tuple[float, ...] = (-7.2, -2.7, -0.8, 0.9, 3.7)
    # The horizon must cover the manoeuvre (Lecture 2/3 p.30), and the longest
    # manoeuvre on the grid is the 6.3 s lane change real drivers take. 7 s holds
    # it with margin; tools/horizon_sweep.py measures what 4-8 s cost and change.
    horizon: float = 7.0
    include_stop: bool = True
    # Experimental extra endpoint; all ordinary feasibility checks still apply.
    deadline_completion_path: bool = False
    deadline_completion_buffer_m: float = 3.0
    # Optional known route terminal set; never contains hidden traffic truth.
    allowed_target_lane_indices: tuple[int, ...] | None = None
    carry_extension_lengths_m: tuple[float, ...] = (0.0,)
    prefer_minimum_carry_extension: bool = False
    carry_min_duration_s: float = 0.0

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
    carry: tuple[Lane, float] | None = None,
) -> list[Candidate]:
    """Every (path, speed) pair geometrically available from this state.

    `carry` = (target lane, remaining length) of a lane change already under
    way. Toward that lane the grid's rungs are REPLACED by the one path they
    cannot express: finish what was started, at the same end point.

    Why replaced, not added. Rung durations count from now. Offered afresh
    every cycle, a 2.5 s lane change begun 0.2 s ago competes with a new 2.5 s
    one from here -- which always looks gentler, so the planner takes it, and
    the lane change is restarted every 0.1 s and never finished. Measured: on
    exiD's shortest acceleration lanes (71 m, p5) that ran every start off the
    end of the lane. A manoeuvre's duration is fixed when it begins; afterwards
    it is finished on schedule or abandoned (the rungs to the other lanes stay).
    That is what makes replanning time-consistent (Bellman's principle: the
    tail of the plan being executed must still be on offer). A quintic is fixed
    by its six boundary conditions, so from a state stitched exactly off that
    plan this path IS the rest of it.
    """
    grid = grid or CandidateGrid()

    # Adjacent lanes only: two lanes over is two manoeuvres with two gaps.
    here = min(road.lanes, key=lambda lane: abs(lane.d_center - d0))
    lanes = [
        lane for lane in road.lanes
        if abs(lane.index - here.index) <= 1 and bool(np.all(lane.exists_at(s0)))
    ]

    if grid.allowed_target_lane_indices is not None:
        allowed = grid.allowed_target_lane_indices
        if (not isinstance(allowed, tuple) or not allowed
                or any(isinstance(i, bool) or not isinstance(i, int) for i in allowed)
                or len(set(allowed)) != len(allowed)
                or not set(allowed) <= {lane.index for lane in road.lanes}):
            raise ValueError("allowed_target_lane_indices must be unique known lane indices.")
        lanes = [lane for lane in lanes if lane.index in allowed]

    committed = carry[0] if carry is not None and carry[1] > CARRY_MIN_LENGTH else None

    paths: list[PathCandidate] = []
    for lane in lanes:
        if lane == committed:
            continue
        for L in grid.lengths_at(v0):
            # A lane change must complete while the lane we are leaving still
            # exists; otherwise the manoeuvre is a fiction.
            if road.dropping.contains(d0) and lane is not road.dropping:
                if s0 + L > road.drop_at:
                    continue
            paths.append(make_path(road, lane, s0, d0, dd0, ddd0, L))
    if grid.deadline_completion_path and road.dropping.contains(d0):
        available = road.drop_at - s0 - grid.deadline_completion_buffer_m
        if available > CARRY_MIN_LENGTH:
            for lane in lanes:
                if lane.is_dropping or lane == committed:
                    continue
                if any(s0 + L > road.drop_at for L in grid.lengths_at(v0)):
                    if not any(p.target_lane == lane and abs(p.L - available) < 1e-9 for p in paths):
                        paths.append(make_path(road, lane, s0, d0, dd0, ddd0, available))
    if committed is not None and committed in lanes:
        extensions = grid.carry_extension_lengths_m
        if (not extensions or any(not np.isfinite(x) or x < 0.0 for x in extensions)
                or len(set(extensions)) != len(extensions)):
            raise ValueError("carry extensions must be unique finite nonnegative values.")
        if not np.isfinite(grid.carry_min_duration_s) or grid.carry_min_duration_s < 0.0:
            raise ValueError("carry minimum duration must be finite and nonnegative.")
        base_length = max(carry[1], max(v0, grid.v_floor) * grid.carry_min_duration_s)
        for extension in extensions:
            paths.append(make_path(road, committed, s0, d0, dd0, ddd0, base_length + extension))

    speeds: list[SpeedProfile] = []
    for dv in grid.speed_offsets:
        speeds.append(make_speed(s0, v0, acc0, max(0.0, v_ref + dv), grid.horizon))
    if grid.include_stop:
        speeds.append(make_speed(s0, v0, acc0, 0.0, grid.horizon))

    return [Candidate(path=p, speed=sp) for p in paths for sp in speeds]
