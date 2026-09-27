"""A plan as the tracker reads it.

    lateral       looked up by ARC LENGTH: where should the car be across the
                  lane at the s it has actually reached
    longitudinal  looked up by TIME: how far along and how fast should it be now

That split is the path-speed decomposition the planner is built on
(DESIGN_NOTES.md section 5.1), and it is what makes the two tracking errors
separable: lateral error is geometric, longitudinal error is lateness.

Time is absolute. `t0` is when the state the plan started from was OBSERVED,
not when the plan arrived, so a plan released late is read further along -- the
car is where the stale plan expected it to be a latency ago, and the tracker
has to catch up. That is the latency cost made physical.

Built from arrays rather than from the candidate's polynomials so that any
planner producing a `Sampled`-shaped trajectory -- arm D's NLP included -- is
tracked by exactly the same code.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..planner.candidates import Sampled


@dataclass(frozen=True)
class Reference:
    t0: float
    t: np.ndarray
    s: np.ndarray
    d: np.ndarray
    v: np.ndarray
    a_lon: np.ndarray
    psi: np.ndarray
    kappa: np.ndarray
    fallback: bool = False
    # Where the plan's lane change ends, so the next plan can finish it
    # (candidates.generate, `carry`). None when the plan does not change lane.
    target_lane: object = None
    s_complete: float | None = None
    # The analytic candidate, when there is one: the next plan is stitched off
    # it EXACTLY. Interpolating the sampled arrays instead perturbs the
    # curvature enough to push a lane change sitting at the steering-rate
    # limit over it on the next cycle (measured, sim/loop.py).
    candidate: object = None

    @classmethod
    def from_sampled(cls, sam: Sampled, t0: float, fallback: bool = False) -> "Reference":
        path = sam.candidate.path
        # A lane change starts outside the lane it ends in; anything else is
        # lane keeping and commits to nothing.
        changing = abs(float(sam.d[0]) - path.target_lane.d_center) > 0.5 * path.target_lane.width
        return cls(t0=float(t0), t=sam.t, s=sam.s, d=sam.d, v=sam.v, a_lon=sam.a_lon,
                   psi=sam.psi, kappa=sam.kappa, fallback=fallback,
                   target_lane=path.target_lane if changing else None,
                   s_complete=float(path.s_complete) if changing else None,
                   candidate=sam.candidate)

    # ------------------------------------------------------------------ #
    @property
    def t_end(self) -> float:
        return self.t0 + float(self.t[-1])

    def remaining(self, t_abs: float) -> float:
        """Horizon left in this plan at absolute time t_abs [s]."""
        return self.t_end - float(t_abs)

    def at_time(self, t_abs: float) -> tuple[float, float, float]:
        """(s, v, a) the plan asks for at absolute time t_abs. Held past the end."""
        tau = float(t_abs) - self.t0
        return (float(np.interp(tau, self.t, self.s)),
                float(np.interp(tau, self.t, self.v)),
                float(np.interp(tau, self.t, self.a_lon)))

    def at_s(self, s: float) -> tuple[float, float, float]:
        """(d, psi, kappa) of the path at arc length s. Held beyond either end."""
        # A plan that decelerates to a stop repeats s at the end; np.interp needs
        # a strictly increasing grid, so keep the first sample of any repeat.
        keep = np.r_[True, np.diff(self.s) > 1e-9]
        ss = self.s[keep]
        return (float(np.interp(s, ss, self.d[keep])),
                float(np.interp(s, ss, self.psi[keep])),
                float(np.interp(s, ss, self.kappa[keep])))
