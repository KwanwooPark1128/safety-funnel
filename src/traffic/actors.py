"""Observed traffic actors and their constant-velocity predictions."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray

from ..predict.rollout import rollout_constant_velocity


@dataclass(frozen=True)
class TrafficActor:
    """One actor's current lane-relative state, as available to the planner.

    ``s0_m`` is the geometric-centre lane coordinate and ``v0_mps`` is the
    observed speed at planning time. The actor body is assumed aligned with
    the lane, so half of ``length_m`` lies ahead and behind that centre. This
    prediction model intentionally holds lane membership fixed; traffic
    dynamics and lane changes belong to the separate traffic simulator.
    """

    actor_id: str
    lane_index: int
    s0_m: float
    v0_mps: float
    length_m: float

    def __post_init__(self) -> None:
        if not isinstance(self.actor_id, str) or not self.actor_id.strip():
            raise ValueError("actor_id must be a non-empty string.")
        if isinstance(self.lane_index, bool) or not isinstance(self.lane_index, (int, np.integer)):
            raise ValueError("lane_index must be an integer.")

        for name, value in (("s0_m", self.s0_m), ("v0_mps", self.v0_mps),
                            ("length_m", self.length_m)):
            try:
                numeric = float(value)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{name} must be numeric.") from exc
            if not np.isfinite(numeric):
                raise ValueError(f"{name} must be finite.")
            object.__setattr__(self, name, numeric)

        if self.v0_mps < 0.0:
            raise ValueError("v0_mps must be non-negative.")
        if self.length_m <= 0.0:
            raise ValueError("length_m must be positive.")

    def predict_s(self, times_s: ArrayLike) -> NDArray[np.float64]:
        """Predict lane-relative centre positions using constant velocity."""
        return rollout_constant_velocity(self.s0_m, self.v0_mps, times_s)
