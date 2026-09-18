"""Lane-drop merge road (design doc v5.0 Section 3.1).

Geometry for the one scenario this project studies: a gently curved multi-lane
carriageway plus a lane that ends. The ego starts in the dropping lane and has
to be out of it before `s_end`, which is the hard deadline that makes this
scenario a decision problem rather than a waiting game.

Lanes are constant lateral offsets of a single `ReferenceCurve`, so `s` means the
same thing in every lane and a lane change is a move in `d`. Lane indices run
right to left starting at 0, matching the sign convention (d positive is left):

    index 0   d = 0                 rightmost through lane
    index 1   d = +lane_width       ...
    dropping  d = -lane_width       right of lane 0, ends at s_end

The road is validated at construction: `check_offset_regular` refuses geometry on
which the outermost lane offset is not a well-defined chart, so nothing
downstream has to re-check it.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .curve import ReferenceCurve, Segment


@dataclass(frozen=True)
class Lane:
    """One lane: a constant offset from the reference curve.

    index      lane number, 0 = rightmost through lane, increasing to the left
    d_center   lateral offset of the lane centre                      [m]
    width      lane width                                             [m]
    s_end      arc length at which the lane stops existing, or None   [m]
    """

    index: int
    d_center: float
    width: float
    s_end: float | None = None

    @property
    def is_dropping(self) -> bool:
        return self.s_end is not None

    def exists_at(self, s) -> bool | np.ndarray:
        """Whether the lane is still there at arc length s."""
        if self.s_end is None:
            arr = np.asarray(s, dtype=float)
            return np.ones_like(arr, dtype=bool) if arr.ndim else True
        return np.asarray(s, dtype=float) < self.s_end

    def contains(self, d) -> bool | np.ndarray:
        """Whether a lateral offset falls inside this lane's boundaries."""
        return np.abs(np.asarray(d, dtype=float) - self.d_center) <= 0.5 * self.width


class MergeRoad:
    """A carriageway of `n_through` lanes plus one dropping lane on the right.

    n_through      number of lanes that continue past the merge      [-]
    lane_width     lane width, same for all lanes                    [m]
    drop_at        arc length where the dropping lane ends           [m]
    segments       reference-curve geometry. Defaults to straight, which is
                   what a lane drop is sited on. To add a bend, pass segments
                   explicitly and keep R >= 400 m: highway geometry at 20-24
                   m/s does not go tighter, and anything that does makes the
                   merge infeasible rather than difficult.
    """

    def __init__(
        self,
        n_through: int = 3,
        lane_width: float = 3.5,
        drop_at: float = 260.0,
        segments: list[Segment] | None = None,
        ds: float = 0.25,
    ) -> None:
        if n_through < 1:
            raise ValueError("need at least one through lane")
        if drop_at <= 0.0:
            raise ValueError("drop_at must be positive")

        if segments is None:
            # STRAIGHT by default. An earlier version put a 150 m arc through the
            # merge so the lateral-acceleration bound would "actually bite", and
            # that was wrong twice over:
            #
            #   1. R = 150 m is not a highway curve. At 22 m/s it costs 3.23
            #      m/s^2, about 0.33 g, where highway geometry for this speed
            #      wants R >= 400-500 m and roughly a tenth of that. A lane drop
            #      sited on such a bend is not a road anyone builds.
            #   2. The bound did not need the help. Lateral acceleration on this
            #      scenario comes from the LANE CHANGE, not from the road: on a
            #      straight, a third of the candidate set is already rejected for
            #      cornering too hard (tools/envelope_probe.py). The constraint
            #      was never decorative.
            #
            # Worse, the arc ended exactly where the lane did, so the whole merge
            # had to happen on the bend and some states had no feasible candidate
            # at all. Curvature stays available as a parameter -- pass segments
            # explicitly, keeping R >= 400 m to stay in the range real geometry
            # uses -- but it is opt-in, not the default.
            segments = [Segment(400.0)]

        self.curve = ReferenceCurve(segments, ds=ds)
        self.lane_width = float(lane_width)
        self.drop_at = float(drop_at)

        self.dropping = Lane(index=-1, d_center=-lane_width, width=lane_width, s_end=drop_at)
        self.through = tuple(
            Lane(index=i, d_center=i * lane_width, width=lane_width) for i in range(n_through)
        )
        self.lanes = (self.dropping, *self.through)

        if self.drop_at > self.curve.length:
            raise ValueError(
                f"drop_at = {self.drop_at} m is past the end of the road "
                f"({self.curve.length:.1f} m); the ego would never face the deadline"
            )

        # Build-time contract: every lane edge must sit in the regular region.
        self.check_regularity()

    # ------------------------------------------------------------------ #
    def check_regularity(self) -> None:
        edges = [lane.d_center for lane in self.lanes]
        d_max = max(abs(min(edges)) , abs(max(edges))) + 0.5 * self.lane_width
        self.curve.check_offset_regular(d_max)

    @property
    def d_left_edge(self) -> float:
        """Lateral offset of the left road boundary."""
        return self.through[-1].d_center + 0.5 * self.lane_width

    @property
    def d_right_edge_through(self) -> float:
        """Right boundary once the dropping lane is gone."""
        return self.through[0].d_center - 0.5 * self.lane_width

    def lane_at(self, d, s=None) -> Lane | None:
        """Which lane a lateral offset is in, or None if off the road."""
        for lane in self.lanes:
            if lane.contains(d):
                if s is not None and not bool(np.all(lane.exists_at(s))):
                    continue
                return lane
        return None

    def right_edge_at(self, s):
        """Right road boundary as a function of s -- it steps left at the drop."""
        s = np.asarray(s, dtype=float)
        inside = s < self.drop_at
        return np.where(
            inside,
            self.dropping.d_center - 0.5 * self.lane_width,
            self.d_right_edge_through,
        )

    def distance_to_drop(self, s):
        """Remaining arc length in the dropping lane. Negative once past it."""
        return self.drop_at - np.asarray(s, dtype=float)

    # ------------------------------------------------------------------ #
    def to_global(self, s, d):
        """(s, d) -> global (x, y)."""
        return self.curve.offset_point(s, d)

    def to_frenet(self, x, y):
        """Global (x, y) -> (s, d)."""
        return self.curve.project(x, y)

    def lane_heading(self, s):
        """Heading of the lane tangent at s. Same for every lane by construction."""
        _, _, psi, _ = self.curve.pose_at(s)
        return psi

    def driven_curvature(self, s, d):
        """Curvature a vehicle actually drives at offset d -- kappa / (1 - kappa*d)."""
        return self.curve.offset_curvature(s, d)

    def max_speed_at(self, s, d, a_lat_max: float):
        """Speed above which the lateral-acceleration bound is violated on this arc.

        v_max(s, d) = sqrt(a_lat_max / |kappa_d|), unbounded on a straight. This is
        the constraint the lecture calls a conservative planning rule, expressed
        as a speed ceiling so the speed-profile candidates can respect it directly
        instead of being generated and then rejected.
        """
        kappa = np.abs(np.asarray(self.driven_curvature(s, d), dtype=float))
        with np.errstate(divide="ignore"):
            return np.where(kappa > 1e-9, np.sqrt(a_lat_max / np.maximum(kappa, 1e-9)), np.inf)

    def __repr__(self) -> str:  # pragma: no cover - debugging aid
        kappa = self.curve.max_abs_kappa
        shape = "straight" if kappa == 0.0 else f"Rmin={1.0 / kappa:.0f} m"
        return (
            f"<MergeRoad {len(self.through)} through + 1 dropping, "
            f"L={self.curve.length:.0f} m, drop at {self.drop_at:.0f} m, {shape}>"
        )
