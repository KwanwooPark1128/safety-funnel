"""Lateral tracking: the Stanley law, steering about the front axle.

    delta = psi_e + atan(k * e / (k_soft + v)) + delta_ff

    e         cross-track error of the FRONT AXLE, positive when the path is to
              its left (so positive steer, which turns left, closes it)
    psi_e     path heading minus body heading
    k_soft    keeps the gain finite at low speed
    delta_ff  atan(L * kappa_path): the steer a kinematic car needs to follow
              the path's curvature with no error at all

Thrun et al., "Stanley: The Robot that Won the DARPA Grand Challenge", J. Field
Robotics 23(9), 2006 -- cited in the Lecture 2/3 references. Chosen over LQR
because its behaviour is fixed by one gain and a sign convention, both testable,
whereas LQR's Q and R move the implied tracking rate by 3.7x
(tools/tracker_rate_sweep.py, DESIGN_NOTES.md section 3).

The feed-forward is kinematic on purpose. The plant understeers, so on a curve
this leaves a small lateral error for the feedback to take up -- that error is
part of what the margin measures, and a feed-forward tuned to the plant would
quietly hand the tracker knowledge the planners do not have.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..model.frames import cog_to_front_axle
from ..model.params import REFERENCE_CAR, VehicleParams
from ..road.road import MergeRoad
from .reference import Reference


@dataclass(frozen=True)
class StanleyGains:
    # Cross-track gain [-]. Selection rule, fixed before looking: the largest k on
    # the grid {0.5, 1, 1.5, 2, 2.25, 2.5, 3} whose recovery from a 1 m offset
    # overshoots by at most 5% at every speed from 8 to 24 m/s, through the plant
    # and its actuator. With the measured 0.2 s steering lag: k = 1.0 overshoots
    # 0.1%, 1.5 already 6.0% at 24 m/s. (With the old, uncited 80 ms lag the rule
    # picked 2.0 -- a slower actuator tolerates less gain, as it should.)
    # tests/test_tracker.py pins the property, not the number.
    k: float = 1.0
    k_soft: float = 1.0          # m/s
    feedforward: bool = True


@dataclass(frozen=True)
class LateralOutput:
    delta_cmd: float
    e_front: float        # cross-track error at the front axle [m]
    psi_e: float          # heading error [rad]


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def stanley(obs: np.ndarray, ref: Reference, road: MergeRoad,
            p: VehicleParams = REFERENCE_CAR,
            gains: StanleyGains = StanleyGains()) -> LateralOutput:
    """One lateral command from an observed CoG state (X, Y, psi, vx, vy, r)."""
    X, Y, psi, vx = float(obs[0]), float(obs[1]), float(obs[2]), float(obs[3])
    xf, yf = cog_to_front_axle(X, Y, psi, p)
    s_f, d_f = road.to_frenet(float(xf), float(yf))
    d_ref, psi_ref, kappa_ref = ref.at_s(s_f)

    e = d_ref - d_f
    psi_e = wrap(psi_ref - psi)
    delta = psi_e + math.atan2(gains.k * e, gains.k_soft + max(vx, 0.0))
    if gains.feedforward:
        delta += math.atan(p.L * kappa_ref)
    delta = float(np.clip(delta, -p.delta_max, p.delta_max))
    return LateralOutput(delta_cmd=delta, e_front=e, psi_e=psi_e)
