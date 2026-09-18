"""Reference curve -- the road's longitudinal coordinate (design doc v5.0 Section 3.2a).

Every lane on this road is an offset of ONE reference curve, so arc length `s` is
shared across lanes and a lane change is a move in `d` at constant `s`. That is
what lets us drop the Frenet frame machinery: there is no per-lane arc length to
reconcile, and no curvature-dependent coordinate singularity to guard at runtime
-- only a geometry-time check that the road we built is wide enough and gentle
enough for the offset to stay well defined.

Sign convention, fixed here and used everywhere downstream:

    psi     tangent heading, atan2(dy, dx), unwrapped (no 2*pi jumps)
    n(s)    left normal, (-sin psi, cos psi)
    d       signed lateral offset along n  ->  POSITIVE IS LEFT
    kappa   signed curvature, dpsi/ds      ->  POSITIVE TURNS LEFT

The offset point is p(s, d) = p_ref(s) + d * n(s), and the curvature seen by a
vehicle driving that offset curve is

    kappa_d = kappa / (1 - kappa * d)

which is the "offset curve collapses at the centre of curvature" failure the
lecture warns about (Lecture 2/3, the Frenet frame slide). We never let the road
get near it: `check_offset_regular` is called at construction and refuses a
geometry where 1 - kappa*d drops below a floor. For the merge road (R >= 150 m,
|d| <= 7 m) the worst case is 1 - 7/150 = 0.953, so the guard is slack by design
-- it exists to catch a bad road spec, not to be tuned.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# Offset-regularity floor. 1 - kappa*d below this means the lane offset is
# approaching the centre of curvature and (s, d) stops being a usable chart.
OFFSET_REGULARITY_FLOOR = 0.7


@dataclass(frozen=True)
class Segment:
    """One piece of road geometry.

    length   arc length of the piece                          [m]
    radius   None for a straight; otherwise the signed turn radius [m],
             positive for a left turn, negative for a right turn.
             |radius| is the centre-line radius, so kappa = 1 / radius.
    """

    length: float
    radius: float | None = None

    def __post_init__(self) -> None:
        if self.length <= 0.0:
            raise ValueError(f"segment length must be positive, got {self.length}")
        if self.radius is not None and self.radius == 0.0:
            raise ValueError("segment radius must be non-zero (use None for straight)")

    @property
    def kappa(self) -> float:
        return 0.0 if self.radius is None else 1.0 / self.radius


class ReferenceCurve:
    """A piecewise straight/arc curve, sampled on a uniform arc-length grid.

    The sample spacing `ds` is the only accuracy knob. Projection is exact onto
    the sampled polyline, so the error against the true curve is the chord
    sagitta ds^2 / (8 R): at ds = 0.25 m and R = 150 m that is 5e-5 m, three
    orders below anything we measure.
    """

    def __init__(
        self,
        segments: list[Segment],
        ds: float = 0.25,
        origin: tuple[float, float] = (0.0, 0.0),
        heading0: float = 0.0,
    ) -> None:
        if not segments:
            raise ValueError("a reference curve needs at least one segment")
        if ds <= 0.0:
            raise ValueError(f"ds must be positive, got {ds}")

        self.segments = tuple(segments)
        self.ds = float(ds)

        total = sum(seg.length for seg in segments)
        n = int(round(total / ds)) + 1
        self.s = np.linspace(0.0, total, n)

        # Curvature is piecewise constant: look up which segment each sample is
        # in. `searchsorted` on the segment boundaries does it in one shot.
        bounds = np.cumsum([seg.length for seg in segments])
        seg_of = np.searchsorted(bounds, self.s, side="left")
        seg_of = np.clip(seg_of, 0, len(segments) - 1)
        self.kappa = np.array([seg.kappa for seg in segments])[seg_of]

        # Heading by exact integration of piecewise-constant curvature, then the
        # position by trapezoidal integration of the unit tangent. Trapezoid on
        # (cos psi, sin psi) is second-order, matching the sampling error above.
        self.psi = heading0 + np.concatenate(([0.0], np.cumsum(np.diff(self.s) * self.kappa[:-1])))

        cos_p, sin_p = np.cos(self.psi), np.sin(self.psi)
        dx = 0.5 * (cos_p[:-1] + cos_p[1:]) * np.diff(self.s)
        dy = 0.5 * (sin_p[:-1] + sin_p[1:]) * np.diff(self.s)
        self.x = origin[0] + np.concatenate(([0.0], np.cumsum(dx)))
        self.y = origin[1] + np.concatenate(([0.0], np.cumsum(dy)))

    # ------------------------------------------------------------------ #
    @property
    def length(self) -> float:
        return float(self.s[-1])

    @property
    def max_abs_kappa(self) -> float:
        return float(np.max(np.abs(self.kappa)))

    def check_offset_regular(self, d_max: float) -> None:
        """Refuse a road on which lanes out to +/- d_max are not well defined.

        Called at road construction, not per planning cycle: the geometry is
        fixed, so this is a build-time contract rather than a runtime guard.
        """
        worst = 1.0 - self.max_abs_kappa * abs(d_max)
        if worst < OFFSET_REGULARITY_FLOOR:
            raise ValueError(
                f"offset curve is not regular out to d = {d_max:.2f} m: "
                f"1 - kappa*d = {worst:.3f} < {OFFSET_REGULARITY_FLOOR}. "
                f"Straighten the road (max |kappa| = {self.max_abs_kappa:.4f} 1/m, "
                f"R = {1.0 / self.max_abs_kappa:.1f} m) or narrow the lanes."
            )

    # ------------------------------------------------------------------ #
    def pose_at(self, s):
        """Reference pose at arc length s. Returns (x, y, psi, kappa), vectorised.

        s outside [0, length] is clamped: the merge road is long enough that this
        only happens when a vehicle has run off the end of the scenario, and the
        caller decides what that means.
        """
        s = np.clip(np.asarray(s, dtype=float), 0.0, self.length)
        x = np.interp(s, self.s, self.x)
        y = np.interp(s, self.s, self.y)
        psi = np.interp(s, self.s, self.psi)
        # Curvature is piecewise constant; interpolating it would smear the
        # straight/arc joint. Take the sample the point sits in instead.
        kappa = self.kappa[np.minimum((s / self.ds).astype(int), len(self.s) - 1)]
        return x, y, psi, kappa

    def offset_point(self, s, d):
        """Global (x, y) of the point at arc length s, lateral offset d."""
        x, y, psi, _ = self.pose_at(s)
        return x - np.sin(psi) * d, y + np.cos(psi) * d

    def offset_curvature(self, s, d):
        """Curvature actually driven on the offset curve: kappa / (1 - kappa*d)."""
        _, _, _, kappa = self.pose_at(s)
        return kappa / (1.0 - kappa * np.asarray(d, dtype=float))

    # ------------------------------------------------------------------ #
    def project(self, x, y):
        """Nearest point on the curve. Returns (s, d), vectorised over x, y.

        Exact projection onto the sampled polyline: the nearest vertex is found
        by brute force, then the point is projected onto the two adjacent
        segments and the closer foot wins. Brute force is fine here -- the merge
        road is ~1200 samples and we project a handful of vehicles per cycle.
        """
        x = np.atleast_1d(np.asarray(x, dtype=float))
        y = np.atleast_1d(np.asarray(y, dtype=float))

        i = np.argmin((self.x[None, :] - x[:, None]) ** 2 + (self.y[None, :] - y[:, None]) ** 2, axis=1)

        best_s = np.empty_like(x)
        best_d = np.empty_like(x)
        best_r2 = np.full_like(x, np.inf)

        # Both segments touching the nearest vertex: [i-1, i] and [i, i+1].
        for lo in (i - 1, i):
            a = np.clip(lo, 0, len(self.s) - 2)
            b = a + 1
            ax, ay = self.x[a], self.y[a]
            ex, ey = self.x[b] - ax, self.y[b] - ay
            seg_len2 = ex * ex + ey * ey
            t = np.clip(((x - ax) * ex + (y - ay) * ey) / seg_len2, 0.0, 1.0)

            fx, fy = ax + t * ex, ay + t * ey
            r2 = (x - fx) ** 2 + (y - fy) ** 2

            s_here = self.s[a] + t * (self.s[b] - self.s[a])
            psi_here = np.interp(s_here, self.s, self.psi)
            # Signed offset along the left normal (-sin psi, cos psi).
            d_here = -(x - fx) * np.sin(psi_here) + (y - fy) * np.cos(psi_here)
            # The foot is on the curve, so (x-fx, y-fy) is already normal to it;
            # the dot product recovers the sign and magnitude in one step.

            take = r2 < best_r2
            best_r2 = np.where(take, r2, best_r2)
            best_s = np.where(take, s_here, best_s)
            best_d = np.where(take, d_here, best_d)

        if best_s.size == 1:
            return float(best_s[0]), float(best_d[0])
        return best_s, best_d
