"""Lane-drop merge road: `n_through` lanes plus one that ends at `drop_at`.

    dropping   d = -lane_width    right of lane 0, ends at drop_at
    index 0    d = 0              rightmost through lane
    index 1    d = +lane_width    ...

`right_edge_at` steps left at the drop, which makes the deadline geometry rather
than a rule. Straight by default; a bend is opt-in via `segments` at R >= 400 m.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .curve import ReferenceCurve, Segment

# Long enough that no run reaches the end: the ego starts before the drop and
# can cover at most v_max_abs * t_max, 260 + 40 * 19.6 = 1044 m
# (tests/test_scene.py holds it to those values). The road was 400 m: past its
# end a position projects onto the last point, so the ego appeared to stand
# there and the car behind "hit" it (DESIGN.md section 10). sim/loop.py stops
# with an error should a run ever reach the end. The traffic is still drawn
# over 0.4 km around the ego (sim/scene.py, STRETCH).
LENGTH = 1044.0


@dataclass(frozen=True)
class Lane:
    """One lane: centre offset `d_center` [m], width [m], `s_end` [m] if it drops."""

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
    """A carriageway of `n_through` lanes plus one dropping lane on the right."""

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
            # Straight. A bend was tried and removed; DESIGN.md section 4.
            segments = [Segment(LENGTH)]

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
        """Speed ceiling from the lateral bound: sqrt(a_lat_max / |kappa_d|). Inf on a straight."""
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
