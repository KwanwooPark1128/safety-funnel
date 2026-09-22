"""Reference vehicle parameters. Single source of truth.

LECTURE = from the course reference car. ASSUMED = our own default. Full
provenance for every value: config/constants.md.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class VehicleParams:
    # --- LECTURE: Introduction to Autonomy Behaviors reference car ---
    m: float = 1500.0        # mass                            [kg]
    Iz: float = 2400.0       # yaw inertia                     [kg m^2]
    lf: float = 1.2          # CoG -> front axle               [m]
    lr: float = 1.5          # CoG -> rear axle                [m]
    L: float = 2.7           # wheelbase (lf + lr)             [m]

    # --- LECTURE (recovered): cornering stiffness, PER TYRE. ---
    # Not in the slides; recovered by tools/calibrate_lecture.py and validated on
    # held-out lecture data. Axle stiffness is 2*C throughout lateral.py.
    Cf: float = 40_000.0     # front, per tyre                 [N/rad]
    Cr: float = 50_000.0     # rear, per tyre                  [N/rad]

    # --- LECTURE: stated in the discretisation slides ---
    length: float = 4.5      # vehicle length                  [m]

    # --- ASSUMED: limits the slides do not pin down. Defend in the report. ---
    mu: float = 0.8          # nominal friction coefficient    [-]
    delta_max: float = 0.55  # max road-wheel steer angle      [rad] (~31.5 deg)
    a_max: float = 4.0       # max longitudinal accel          [m/s^2]
    a_min: float = -8.0      # max longitudinal decel          [m/s^2]
    tau_steer: float = 0.08  # steering first-order lag        [s]  (plant only)
    width: float = 1.8       # vehicle width                   [m]
    v_max_abs: float = 30.0  # absolute speed cap              [m/s]

    # A production rack turns 400-600 deg/s at the wheel; through ~16:1 that is
    # 0.44-0.65 rad/s at the road wheel. The plant models the 80 ms lag; the
    # planner is forbidden from demanding a rate the rack could not deliver.
    delta_rate_max: float = 0.5  # max road-wheel steer rate   [rad/s]

    # --- Numerical guards ---
    v_eps: float = 0.5       # speed floor inside 1/v terms    [m/s]

    @property
    def g(self) -> float:
        return 9.81

    @property
    def kappa_max(self) -> float:
        """Geometric curvature limit from the steering stop: kappa = tan(d)/L."""
        import math
        return math.tan(self.delta_max) / self.L

    @property
    def a_lat_max(self) -> float:
        """Lateral-acceleration planning bound, 0.5*mu*g [m/s^2]. Do not rewrite it elsewhere."""
        return 0.5 * self.mu * self.g

    @property
    def kappa_rate_max(self) -> float:
        """Curvature rate the rack can deliver [1/(m*s)], at delta = 0 (the conservative end)."""
        return self.delta_rate_max / self.L

    @property
    def v_crossover(self) -> float:
        """Speed where the curvature limit and the 0.5*mu*g bound swap [m/s]."""
        import math
        return math.sqrt(0.5 * self.mu * self.g / self.kappa_max)


REFERENCE_CAR = VehicleParams()
