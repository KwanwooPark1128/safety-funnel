"""Longitudinal tracking: feed-forward acceleration plus PI on speed error.

    a_cmd = a_plan(t) + kp * (v_plan(t) - v) + ki * integral(v_plan - v) dt

The feed-forward carries the plan; the PI only mops up what the plan did not
predict (the lateral-force drag term the point mass has no notion of, actuator
limits, a late plan). There is deliberately no position term: the plan's s(t)
is re-anchored at every replan, so position error only accumulates within one
plan, and how large it gets over a horizon is exactly the longitudinal margin
the project measures (DESIGN_NOTES.md section 6).

Anti-windup is conditional integration: the integrator holds while the output
is saturated in the direction the error pushes.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..model.params import REFERENCE_CAR, VehicleParams
from .reference import Reference


@dataclass(frozen=True)
class SpeedGains:
    # About a 1 s speed time constant with a slow integral. CHOSEN; the step
    # response is pinned in tests/test_tracker.py.
    kp: float = 1.0      # 1/s
    ki: float = 0.2      # 1/s^2


class SpeedController:
    def __init__(self, p: VehicleParams = REFERENCE_CAR, gains: SpeedGains = SpeedGains()):
        self.p = p
        self.g = gains
        self.integral = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def __call__(self, v: float, ref: Reference, t_abs: float, dt: float) -> tuple[float, float]:
        """(a_cmd, speed error). `dt` is the controller period."""
        _, v_ref, a_ref = ref.at_time(t_abs)
        err = v_ref - float(v)
        raw = a_ref + self.g.kp * err + self.g.ki * self.integral
        a_cmd = float(np.clip(raw, self.p.a_min, self.p.a_max))
        saturated_same_way = (a_cmd != raw) and (np.sign(err) == np.sign(raw - a_cmd))
        if not saturated_same_way:
            self.integral += err * dt
        return a_cmd, err
